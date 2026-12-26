/*
 * AirScan (eSCL) bridge: exposes the Minolta DiMAGE Scan Elite 5400 to macOS
 * Image Capture / Preview (and any other eSCL client) as a local network
 * scanner. Discovery uses Bonjour (_uscan._tcp); images are encoded with
 * ImageIO on macOS (or baseline TIFF on Linux for testing).
 *
 * Memory safety (Audit Fix #6): encoded documents are spooled to temporary
 * files and streamed in 64 KiB chunks; delivered, deleted, canceled, and
 * evicted jobs are unlinked immediately, and MAX_JOBS is capped at 4.
 *
 * USB coordination (Audit Fix #5): shared mode uses dse5400_open_usb_nb()
 * (advisory flock usb.lock) and optional --watch-button polling runs under
 * the same scanner_lock mutex, backing off silently if another process owns
 * the scanner.
 */
#include "dse5400_internal.h"
#include "escl.h"

#ifdef __APPLE__
#include <ApplicationServices/ApplicationServices.h>
#include <ImageIO/ImageIO.h>
#include <dns_sd.h>
#else
#include <sys/random.h>
#endif

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define NS "xmlns:scan=\"http://schemas.hp.com/imaging/escl/2011/05/03\" xmlns:pwg=\"http://www.pwg.org/schemas/2010/12/sm\""
#define MAX_JOBS 4
#define STREAM_CHUNK 65536u
#define FRAME_W_300 290 /* 5232 / 5400 * 300 */
#define FRAME_H_300 433 /* 7800 / 5400 * 300 */

typedef struct {
    char id[40];
    int used;
    int state;            /* 0 pending, 1 processing, 2 done, 3 failed, 4 canceled */
    int delivered;
    int thread_active;
    time_t created;
    dse5400_scan_params p;
    int gray, bits16;
    char format[32];
    char spool_path[128]; /* temporary file holding encoded document */
    size_t doc_len;
    int error;
} job_t;

typedef struct {
    dse5400 *s;
    pthread_mutex_t scanner_lock;
    pthread_mutex_t lock;
    pthread_cond_t cond;
    job_t jobs[MAX_JOBS];
    int port;
    char name[128];
    char uuid[40];
    char host[256];
    /* settings from web UI */
    dse5400_film film;
    int frame;            /* 0 = current */
    int autofocus;
    int invert;           /* negatives: 0 raw, 1 simple invert, 2 Minolta processing (default) */
    int focus;
    double ev;
    int samples;
    int af_mode;
    dse5400_gd_mode gd_mode;
    dse5400_ir_mode ir_mode;
    char status[256];
    int busy;
    int watch_button;
    const char *button_cmd;
    dse5400_escl_log_fn log;
    const void *icc;
    size_t icc_len;
    const void *icc_n;
    size_t icc_n_len;
    int shared;
    void (*on_open)(dse5400 *, void *);
    void *ud;
} server_t;

static server_t g;

static void logmsg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void job_unlink(job_t *j)
{
    if (j->spool_path[0]) {
        unlink(j->spool_path);
        j->spool_path[0] = 0;
    }
    j->doc_len = 0;
}

static int acquire_ex(int nonblock, int init_hw)
{
    if (g.s) return DSE5400_OK;
    if (!g.shared) return DSE5400_ERR_IO;
    char err[256];
    int r = nonblock ? dse5400_open_usb_nb(&g.s, err, sizeof err)
                     : dse5400_open_usb(&g.s, err, sizeof err);
    if (r != DSE5400_OK) {
        g.s = NULL;
        return r;
    }
    if (g.on_open) g.on_open(g.s, g.ud);
    if (init_hw) {
        r = dse5400_initialize(g.s, 0, NULL, NULL);
        if (r != DSE5400_OK) {
            dse5400_close(g.s);
            g.s = NULL;
        }
    }
    return r;
}

static int acquire(void) { return acquire_ex(1, 1); }

static void release(void)
{
    if (g.shared && g.s) {
        dse5400_close(g.s);
        g.s = NULL;
    }
}

static int scanner_code(void) { return g.s ? dse5400_last_error(g.s) : 0; }

static void logmsg(const char *fmt, ...)
{
    char b[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (g.log) g.log(b);
    else fprintf(stderr, "%s\n", b);
}

typedef struct { char *p; size_t n, cap; } sbuf;

static void sb_add(sbuf *b, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void sb_add(sbuf *b, const char *fmt, ...)
{
    va_list ap;
    for (;;) {
        va_start(ap, fmt);
        int k = vsnprintf(b->p ? b->p + b->n : NULL, b->p ? b->cap - b->n : 0, fmt, ap);
        va_end(ap);
        if (k < 0) return;
        if (b->p && b->n + (size_t)k < b->cap) { b->n += (size_t)k; return; }
        size_t cap = (b->cap + (size_t)k + 1) * 2;
        char *np = realloc(b->p, cap);
        if (!np) return;
        b->p = np;
        b->cap = cap;
    }
}

static void make_uuid(char *out)
{
    uint8_t r[16];
#ifdef __APPLE__
    arc4random_buf(r, sizeof r);
#else
    if (getrandom(r, sizeof r, 0) != (ssize_t)sizeof r) {
        uint64_t t = (uint64_t)time(NULL) ^ (uint64_t)(uintptr_t)&r;
        for (int i = 0; i < 16; i++) { t = t * 6364136223846793005ULL + 1; r[i] = (uint8_t)(t >> 56); }
    }
#endif
    r[6] = (r[6] & 0x0f) | 0x40;
    r[8] = (r[8] & 0x3f) | 0x80;
    sprintf(out, "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
            r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7],
            r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15]);
}

static int xml_get(const char *xml, const char *tag, char *out, size_t n)
{
    const char *p = xml;
    size_t tl = strlen(tag);
    while ((p = strstr(p, tag))) {
        const char *lt = p;
        while (lt > xml && lt[-1] != '<' && lt[-1] != ':' && lt[-1] != '/') lt--;
        if (lt > xml && (lt[-1] == '<' || lt[-1] == ':') && p[tl] == '>') {
            if (lt[-1] == ':') {
                const char *q = lt - 1;
                while (q > xml && q[-1] != '<' && q[-1] != '/') q--;
                if (q <= xml || q[-1] != '<') { p += tl; continue; }
            }
            const char *v = p + tl + 1, *e = strchr(v, '<');
            if (!e) return 0;
            size_t k = (size_t)(e - v);
            if (k >= n) k = n - 1;
            memcpy(out, v, k);
            out[k] = 0;
            return 1;
        }
        p += tl;
    }
    return 0;
}

/* Encode image directly to a temporary spool file, avoiding large in-memory
 * copies for 5400 dpi scans. */
static int encode_to_spool(const dse5400_image *im, const char *fmt, const void *icc, size_t icc_len,
                           int want16, char spool_out[128], size_t *len_out)
{
    spool_out[0] = 0;
    *len_out = 0;
    char tmpl[128];
    const char *td = getenv("TMPDIR");
    if (!td || !*td) td = "/tmp";
    snprintf(tmpl, sizeof tmpl, "%s/dse5400-escl-XXXXXX", td);
    int fd = mkstemp(tmpl);
    if (fd < 0) return -1;

#ifdef __APPLE__
    const int ch = im->channels;
    const int jpeg = !strcmp(fmt, "image/jpeg"), pdf = !strcmp(fmt, "application/pdf");
    CGColorSpaceRef cs = NULL;
    if (icc && ch == 3) {
        CFDataRef d = CFDataCreate(NULL, icc, (CFIndex)icc_len);
        cs = CGColorSpaceCreateWithICCData(d);
        CFRelease(d);
    }
    if (!cs) {
        icc = NULL;
        cs = ch == 3 ? CGColorSpaceCreateWithName(kCGColorSpaceSRGB)
                     : CGColorSpaceCreateWithName(kCGColorSpaceGenericGrayGamma2_2);
    }
    const int bits = im->bits;
    const size_t stride = (size_t)im->width * (size_t)ch * (size_t)(bits / 8);
    uint8_t *px = malloc(stride * (size_t)im->height);
    if (!px) { CGColorSpaceRelease(cs); close(fd); unlink(tmpl); return -1; }
    const size_t n = (size_t)im->width * (size_t)im->height * (size_t)ch;
    if (bits == 16)
        for (size_t i = 0; i < n; i++) put_be16(px + 2 * i, ((const uint16_t *)im->data)[i]);
    else
        memcpy(px, im->data, n);
    CGDataProviderRef dp = CGDataProviderCreateWithData(NULL, px, stride * (size_t)im->height, NULL);
    CGImageRef img = CGImageCreate((size_t)im->width, (size_t)im->height, (size_t)bits, (size_t)(bits * ch), stride,
                                   cs, kCGImageAlphaNone | (bits == 16 ? kCGBitmapByteOrder16Big : 0), dp, NULL,
                                   false, kCGRenderingIntentPerceptual);
    CGDataProviderRelease(dp);
    CGColorSpaceRelease(cs);
    if (!img) { free(px); close(fd); unlink(tmpl); return -1; }
    if (icc && (jpeg || pdf || bits == 8 || !want16)) {
        CGColorSpaceRef srgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        CGContextRef bc = CGBitmapContextCreate(NULL, (size_t)im->width, (size_t)im->height, 8, 0, srgb,
                                                kCGImageAlphaNoneSkipLast);
        CGColorSpaceRelease(srgb);
        if (bc) {
            CGContextSetRenderingIntent(bc, kCGRenderingIntentPerceptual);
            CGContextDrawImage(bc, CGRectMake(0, 0, im->width, im->height), img);
            CGImageRef conv = CGBitmapContextCreateImage(bc);
            CGContextRelease(bc);
            if (conv) { CGImageRelease(img); img = conv; }
        }
    }
    CFStringRef path_cf = CFStringCreateWithCString(NULL, tmpl, kCFStringEncodingUTF8);
    CFURLRef url = CFURLCreateWithFileSystemPath(NULL, path_cf, kCFURLPOSIXPathStyle, false);
    CFRelease(path_cf);
    close(fd);
    int ok = 0;
    if (pdf && url) {
        double w = im->width * 72.0 / (im->dpi ? im->dpi : 300);
        double h = im->height * 72.0 / (im->dpi ? im->dpi : 300);
        CGRect box = CGRectMake(0, 0, w, h);
        CGContextRef ctx = CGPDFContextCreateWithURL(url, &box, NULL);
        if (ctx) {
            CGPDFContextBeginPage(ctx, NULL);
            CGContextDrawImage(ctx, box, img);
            CGPDFContextEndPage(ctx);
            CGPDFContextClose(ctx);
            CGContextRelease(ctx);
            ok = 1;
        }
    } else if (url) {
        CFStringRef uti = jpeg ? CFSTR("public.jpeg") : !strcmp(fmt, "image/png") ? CFSTR("public.png") : CFSTR("public.tiff");
        CGImageDestinationRef d = CGImageDestinationCreateWithURL(url, uti, 1, NULL);
        if (d) {
            double dpi = im->dpi ? im->dpi : 300, q = 0.92;
            CFNumberRef ndpi = CFNumberCreate(NULL, kCFNumberDoubleType, &dpi);
            CFNumberRef nq = CFNumberCreate(NULL, kCFNumberDoubleType, &q);
            const void *k[] = { kCGImagePropertyDPIWidth, kCGImagePropertyDPIHeight, kCGImageDestinationLossyCompressionQuality };
            const void *v[] = { ndpi, ndpi, nq };
            CFDictionaryRef props = CFDictionaryCreate(NULL, k, v, 3, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
            CGImageDestinationAddImage(d, img, props);
            ok = CGImageDestinationFinalize(d);
            CFRelease(props);
            CFRelease(ndpi);
            CFRelease(nq);
            CFRelease(d);
        }
    }
    if (url) CFRelease(url);
    CGImageRelease(img);
    free(px);
    if (!ok) { unlink(tmpl); return -1; }
#else
    (void)fmt; (void)want16;
    close(fd);
    if (dse5400_write_tiff_icc(im, tmpl, icc, icc_len) != DSE5400_OK) {
        unlink(tmpl);
        return -1;
    }
#endif
    off_t sz = 0;
    int rfd = open(tmpl, O_RDONLY);
    if (rfd >= 0) {
        sz = lseek(rfd, 0, SEEK_END);
        close(rfd);
    }
    if (sz <= 0) { unlink(tmpl); return -1; }
    snprintf(spool_out, 128, "%s", tmpl);
    *len_out = (size_t)sz;
    return 0;
}

static void scan_progress(void *ud, const char *stage, double f)
{
    (void)ud;
    pthread_mutex_lock(&g.lock);
    if (f >= 0) snprintf(g.status, sizeof g.status, "%s %.0f%%", stage, f * 100);
    else snprintf(g.status, sizeof g.status, "%s", stage);
    pthread_mutex_unlock(&g.lock);
}

static void *job_thread(void *arg)
{
    job_t *j = arg;
    pthread_mutex_lock(&g.scanner_lock);
    pthread_mutex_lock(&g.lock);
    if (j->state == 4) {
        j->thread_active = 0;
        job_unlink(j);
        pthread_mutex_unlock(&g.lock);
        pthread_mutex_unlock(&g.scanner_lock);
        return NULL;
    }
    j->state = 1;
    g.busy = 1;
    pthread_mutex_unlock(&g.lock);

    dse5400_image im;
    memset(&im, 0, sizeof im);
    const int negative = j->p.film == DSE5400_FILM_NEGATIVE_COLOR || j->p.film == DSE5400_FILM_NEGATIVE_BW;
    const int minolta = negative && g.invert == 2;
    scan_progress(NULL, "opening scanner", -1);
    int r = acquire();
    if (r == DSE5400_OK)
        r = minolta && j->p.preview ? dse5400_preview_minolta(g.s, &j->p, &im, NULL, scan_progress, NULL)
            : minolta               ? dse5400_scan_minolta(g.s, &j->p, &im, NULL, scan_progress, NULL)
                                    : dse5400_scan(g.s, &j->p, &im, scan_progress, NULL);
    char spool[128] = "";
    size_t len = 0;
    int enc_ok = 0;
    if (r == DSE5400_OK) {
        if (j->gray && im.channels == 3) {
            size_t n = (size_t)im.width * (size_t)im.height;
            uint16_t *p = (uint16_t *)im.data;
            for (size_t i = 0; i < n; i++)
                p[i] = (uint16_t)((p[i * 3] * 2126u + p[i * 3 + 1] * 7152u + p[i * 3 + 2] * 722u) / 10000u);
            im.channels = 1;
            im.stride = (size_t)im.width * 2;
        }
        if (g.invert == 1 && negative && !minolta) dse5400_invert_negative(&im, 1);
        const int use_icc = g.icc && !negative && im.channels == 3 && j->p.film == DSE5400_FILM_POSITIVE_COLOR;
        const int use_icc_n = g.icc_n && minolta && im.channels == 3;
        if (!use_icc && !use_icc_n && !minolta) dse5400_to_display(&im);
        else if (minolta && !use_icc_n && !j->bits16) {
            size_t n = (size_t)im.width * (size_t)im.height * (size_t)im.channels;
            for (size_t i = 0; i < n; i++) im.data[i] = (uint8_t)(((uint16_t *)im.data)[i] >> 8);
            im.bits = 8;
            im.stride = (size_t)im.width * (size_t)im.channels;
        }
        enc_ok = encode_to_spool(&im, j->format, use_icc ? g.icc : use_icc_n ? g.icc_n : NULL,
                                 use_icc ? g.icc_len : g.icc_n_len, j->bits16, spool, &len) == 0;
        logmsg("scan job %s: %dx%d %d dpi (gd=%d ir=%d) -> %s, %zu bytes",
               j->id, im.width, im.height, im.dpi, im.gd_used, im.ir_cleaned, j->format, len);
        dse5400_image_free(&im);
    } else {
        logmsg("scan job %s failed: %s (scanner code 0x%02x)%s", j->id, dse5400_strerror(r), scanner_code(),
               g.s ? "" : " - scanner not connected or busy");
        if (r == DSE5400_ERR_IO && !g.shared) {
            logmsg("lost the USB connection to the scanner; exiting");
            _exit(75);
        }
    }
    release();
    pthread_mutex_lock(&g.lock);
    j->error = r;
    if (j->state != 4 && enc_ok) {
        snprintf(j->spool_path, sizeof j->spool_path, "%s", spool);
        j->doc_len = len;
        j->state = 2;
    } else {
        if (spool[0]) unlink(spool);
        if (j->state != 4) j->state = 3;
        job_unlink(j);
    }
    j->thread_active = 0;
    g.busy = 0;
    snprintf(g.status, sizeof g.status, "%s", enc_ok ? "idle" : dse5400_strerror(r));
    pthread_cond_broadcast(&g.cond);
    pthread_mutex_unlock(&g.lock);
    pthread_mutex_unlock(&g.scanner_lock);
    return NULL;
}

typedef struct {
    char method[8], path[256];
    char *body;
    size_t body_len;
    int keep_alive;
} request;

static int send_all(int fd, const void *p, size_t n)
{
    const uint8_t *b = p;
    int flags = 0;
#ifdef MSG_NOSIGNAL
    flags = MSG_NOSIGNAL;
#endif
    while (n) {
        ssize_t k = send(fd, b, n, flags);
        if (k < 0) { if (errno == EINTR) continue; return -1; }
        b += k;
        n -= (size_t)k;
    }
    return 0;
}

static void respond(int fd, const request *rq, int code, const char *reason, const char *ctype, const void *body,
                    size_t len, const char *extra)
{
    char h[1024];
    int k = snprintf(h, sizeof h,
                     "HTTP/1.1 %d %s\r\nServer: dse5400\r\nContent-Length: %zu\r\n%s%s%s%s\r\n",
                     code, reason, len, ctype ? "Content-Type: " : "", ctype ? ctype : "", ctype ? "\r\n" : "",
                     extra ? extra : "");
    send_all(fd, h, (size_t)k);
    if (len && strcmp(rq->method, "HEAD")) send_all(fd, body, len);
}

static void respond_file(int fd, const request *rq, const char *ctype, const char *path, size_t len)
{
    char h[1024];
    int k = snprintf(h, sizeof h,
                     "HTTP/1.1 200 OK\r\nServer: dse5400\r\nContent-Length: %zu\r\nContent-Type: %s\r\n\r\n",
                     len, ctype);
    if (send_all(fd, h, (size_t)k) != 0 || !strcmp(rq->method, "HEAD")) return;
    int rfd = open(path, O_RDONLY);
    if (rfd < 0) return;
    uint8_t *buf = malloc(STREAM_CHUNK);
    if (buf) {
        for (;;) {
            ssize_t n = read(rfd, buf, STREAM_CHUNK);
            if (n < 0) { if (errno == EINTR) continue; break; }
            if (n == 0) break;
            if (send_all(fd, buf, (size_t)n) != 0) break;
        }
        free(buf);
    }
    close(rfd);
}

static int read_request(int fd, request *rq, char *buf, size_t cap, size_t *have)
{
    memset(rq, 0, sizeof *rq);
    for (;;) {
        buf[*have] = 0;
        char *end = strstr(buf, "\r\n\r\n");
        if (end) {
            size_t hl = (size_t)(end - buf) + 4;
            if (sscanf(buf, "%7s %255s", rq->method, rq->path) != 2) return -1;
            size_t cl = 0;
            const char *c = strcasestr(buf, "\r\nContent-Length:");
            if (c && c < end) cl = strtoul(c + 17, NULL, 10);
            const char *conn = strcasestr(buf, "\r\nConnection:");
            rq->keep_alive = !(conn && conn < end && strncasecmp(conn + 13, " close", 6) == 0);
            const char *ex = strcasestr(buf, "\r\nExpect: 100-continue");
            if (ex && ex < end && *have < hl + cl) send_all(fd, "HTTP/1.1 100 Continue\r\n\r\n", 25);
            if (cl > cap - hl - 1) return -1;
            while (*have < hl + cl) {
                ssize_t k = recv(fd, buf + *have, cap - *have - 1, 0);
                if (k <= 0) return -1;
                *have += (size_t)k;
            }
            rq->body = malloc(cl + 1);
            if (!rq->body) return -1;
            memcpy(rq->body, buf + hl, cl);
            rq->body[cl] = 0;
            rq->body_len = cl;
            memmove(buf, buf + hl + cl, *have - hl - cl);
            *have -= hl + cl;
            return 0;
        }
        if (*have >= cap - 1) return -1;
        ssize_t k = recv(fd, buf + *have, cap - *have - 1, 0);
        if (k <= 0) return -1;
        *have += (size_t)k;
    }
}

static const int k_res[] = { 75, 100, 150, 168, 200, 300, 337, 600, 675, 1200, 1350, 2700, 5400 };

static void capabilities(sbuf *b)
{
    sb_add(b, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<scan:ScannerCapabilities " NS ">\n"
              "<pwg:Version>2.63</pwg:Version>\n<pwg:MakeAndModel>%s</pwg:MakeAndModel>\n"
              "<pwg:SerialNumber>FS-V4</pwg:SerialNumber>\n<scan:UUID>%s</scan:UUID>\n"
              "<scan:AdminURI>http://%s:%d/</scan:AdminURI>\n"
              "<scan:Platen><scan:PlatenInputCaps>\n"
              "<scan:MinWidth>16</scan:MinWidth><scan:MaxWidth>%d</scan:MaxWidth>\n"
              "<scan:MinHeight>16</scan:MinHeight><scan:MaxHeight>%d</scan:MaxHeight>\n"
              "<scan:MaxScanRegions>1</scan:MaxScanRegions>\n<scan:SettingProfiles><scan:SettingProfile>\n"
              "<scan:ColorModes><scan:ColorMode>RGB24</scan:ColorMode><scan:ColorMode>RGB48</scan:ColorMode>"
              "<scan:ColorMode>Grayscale8</scan:ColorMode><scan:ColorMode>Grayscale16</scan:ColorMode></scan:ColorModes>\n"
              "<scan:DocumentFormats>",
           g.name, g.uuid, g.host, g.port, FRAME_W_300, FRAME_H_300);
    static const char *fmts[] = { "image/jpeg", "image/png", "image/tiff", "application/pdf" };
    for (int i = 0; i < 4; i++) sb_add(b, "<pwg:DocumentFormat>%s</pwg:DocumentFormat>", fmts[i]);
    for (int i = 0; i < 4; i++) sb_add(b, "<scan:DocumentFormatExt>%s</scan:DocumentFormatExt>", fmts[i]);
    sb_add(b, "</scan:DocumentFormats>\n<scan:SupportedResolutions><scan:DiscreteResolutions>");
    for (size_t i = 0; i < sizeof k_res / sizeof *k_res; i++)
        sb_add(b, "<scan:DiscreteResolution><scan:XResolution>%d</scan:XResolution><scan:YResolution>%d</scan:YResolution></scan:DiscreteResolution>",
               k_res[i], k_res[i]);
    sb_add(b, "</scan:DiscreteResolutions></scan:SupportedResolutions>\n"
              "<scan:ColorSpaces><scan:ColorSpace>RGB</scan:ColorSpace></scan:ColorSpaces>\n"
              "</scan:SettingProfile></scan:SettingProfiles>\n"
              "<scan:SupportedIntents><scan:Intent>Photo</scan:Intent><scan:Intent>Preview</scan:Intent>"
              "<scan:Intent>Document</scan:Intent><scan:Intent>TextAndGraphic</scan:Intent></scan:SupportedIntents>\n"
              "<scan:MaxOpticalXResolution>5400</scan:MaxOpticalXResolution>"
              "<scan:MaxOpticalYResolution>5400</scan:MaxOpticalYResolution>\n"
              "<scan:RiskyLeftMargin>0</scan:RiskyLeftMargin><scan:RiskyRightMargin>0</scan:RiskyRightMargin>"
              "<scan:RiskyTopMargin>0</scan:RiskyTopMargin><scan:RiskyBottomMargin>0</scan:RiskyBottomMargin>\n"
              "</scan:PlatenInputCaps></scan:Platen>\n</scan:ScannerCapabilities>\n");
}

static const char *job_state_name(int st)
{
    switch (st) {
    case 0: return "Pending";
    case 1: return "Processing";
    case 2: return "Completed";
    case 4: return "Canceled";
    }
    return "Aborted";
}

static void status_xml(sbuf *b)
{
    sb_add(b, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<scan:ScannerStatus " NS ">\n"
              "<pwg:Version>2.63</pwg:Version>\n<pwg:State>%s</pwg:State>\n<scan:Jobs>\n",
           g.busy ? "Processing" : "Idle");
    time_t now = time(NULL);
    for (int i = 0; i < MAX_JOBS; i++) {
        job_t *j = &g.jobs[i];
        if (!j->used) continue;
        sb_add(b, "<scan:JobInfo><pwg:JobUri>/eSCL/ScanJobs/%s</pwg:JobUri><pwg:JobUuid>%s</pwg:JobUuid>"
                  "<scan:Age>%ld</scan:Age><pwg:ImagesCompleted>%d</pwg:ImagesCompleted>"
                  "<pwg:ImagesToTransfer>%d</pwg:ImagesToTransfer><pwg:JobState>%s</pwg:JobState>"
                  "<pwg:JobStateReasons><pwg:JobStateReason>%s</pwg:JobStateReason></pwg:JobStateReasons></scan:JobInfo>\n",
               j->id, j->id, (long)(now - j->created), j->state == 2 ? 1 : 0,
               (j->state == 2 && !j->delivered) ? 1 : 0, job_state_name(j->state),
               j->state == 2 ? "JobCompletedSuccessfully" : j->state == 1 ? "JobScanning" : j->state == 4 ? "JobCanceledByUser" : "None");
    }
    sb_add(b, "</scan:Jobs>\n</scan:ScannerStatus>\n");
}

static job_t *find_job(const char *id)
{
    for (int i = 0; i < MAX_JOBS; i++)
        if (g.jobs[i].used && !strcmp(g.jobs[i].id, id)) return &g.jobs[i];
    return NULL;
}

static job_t *new_job(void)
{
    job_t *oldest = NULL;
    for (int i = 0; i < MAX_JOBS; i++) {
        if (!g.jobs[i].used) return &g.jobs[i];
        if (g.jobs[i].state >= 2 && !g.jobs[i].thread_active &&
            (!oldest || g.jobs[i].created < oldest->created))
            oldest = &g.jobs[i];
    }
    if (oldest) {
        job_unlink(oldest);
        memset(oldest, 0, sizeof *oldest);
    }
    return oldest;
}

static void post_scan_job(int fd, const request *rq)
{
    char v[64];
    int dpi = 675;
    if (xml_get(rq->body, "XResolution", v, sizeof v)) dpi = atoi(v);
    char mode[32] = "RGB24";
    xml_get(rq->body, "ColorMode", mode, sizeof mode);
    char fmt[32] = "image/jpeg";
    if (!xml_get(rq->body, "DocumentFormatExt", fmt, sizeof fmt))
        xml_get(rq->body, "DocumentFormat", fmt, sizeof fmt);
    if (strcmp(fmt, "image/jpeg") && strcmp(fmt, "image/png") &&
        strcmp(fmt, "image/tiff") && strcmp(fmt, "application/pdf"))
        strcpy(fmt, "image/jpeg");
    char intent[32] = "";
    xml_get(rq->body, "Intent", intent, sizeof intent);
    long w = 0, h = 0, x = 0, y = 0;
    if (xml_get(rq->body, "Width", v, sizeof v)) w = atol(v);
    if (xml_get(rq->body, "Height", v, sizeof v)) h = atol(v);
    if (xml_get(rq->body, "XOffset", v, sizeof v)) x = atol(v);
    if (xml_get(rq->body, "YOffset", v, sizeof v)) y = atol(v);
    if (dpi < 50) dpi = 50;
    if (dpi > DSE5400_OPTICAL_DPI) dpi = DSE5400_OPTICAL_DPI;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > FRAME_W_300 - 4) x = FRAME_W_300 - 4;
    if (y > FRAME_H_300 - 4) y = FRAME_H_300 - 4;
    if (w < 0 || w > FRAME_W_300 - x) w = FRAME_W_300 - x;
    if (h < 0 || h > FRAME_H_300 - y) h = FRAME_H_300 - y;

    pthread_mutex_lock(&g.lock);
    job_t *j = new_job();
    if (!j) {
        pthread_mutex_unlock(&g.lock);
        respond(fd, rq, 503, "Service Unavailable", NULL, NULL, 0, NULL);
        return;
    }
    memset(j, 0, sizeof *j);
    j->used = 1;
    make_uuid(j->id);
    j->created = time(NULL);
    snprintf(j->format, sizeof j->format, "%s", fmt);
    j->gray = !strncmp(mode, "Grayscale", 9);
    j->bits16 = strstr(mode, "48") || strstr(mode, "16");
    dse5400_default_params(&j->p);
    j->p.film = g.film;
    j->p.frame = g.frame;
    j->p.focus = g.autofocus ? DSE5400_FOCUS_AUTO : g.focus;
    j->p.multi_sample = g.samples;
    j->p.af_mode = g.af_mode;
    j->p.gd_mode = g.gd_mode;
    j->p.ir_mode = g.ir_mode;
    j->p.bits = 16;
    j->p.preview = !strcmp(intent, "Preview") && dpi <= DSE5400_PREVIEW_DPI;
    j->p.dpi = dpi;
    if (w > 0 && h > 0 && !(x == 0 && y == 0 && w >= FRAME_W_300 && h >= FRAME_H_300)) {
        j->p.x = (int)(x * dpi / 300);
        j->p.y = (int)(y * dpi / 300);
        j->p.w = (int)(w * dpi / 300);
        j->p.h = (int)(h * dpi / 300);
        j->p.preview = 0;
    }
    if (g.ev != 0) {
        double std[3];
        dse5400_film_default_exposure(g.film, std);
        for (int c = 0; c < 3; c++) j->p.exposure[c] = std[c] * pow(2.0, g.ev);
    }
    char loc[512];
    snprintf(loc, sizeof loc, "Location: http://%s:%d/eSCL/ScanJobs/%s\r\n", g.host, g.port, j->id);
    logmsg("new scan job %s: %d dpi %s %s (gd=%d ir=%d)%s",
           j->id, dpi, mode, fmt, (int)g.gd_mode, (int)g.ir_mode, j->p.preview ? " [preview]" : "");
    pthread_t th;
    j->thread_active = 1;
    if (pthread_create(&th, NULL, job_thread, j) != 0) {
        j->thread_active = 0;
        j->state = 3;
    } else {
        pthread_detach(th);
    }
    pthread_mutex_unlock(&g.lock);
    respond(fd, rq, 201, "Created", NULL, NULL, 0, loc);
}

static void next_document(int fd, const request *rq, const char *id)
{
    pthread_mutex_lock(&g.lock);
    job_t *j = find_job(id);
    if (!j) { pthread_mutex_unlock(&g.lock); respond(fd, rq, 404, "Not Found", NULL, NULL, 0, NULL); return; }
    while (j->used && !strcmp(j->id, id) && j->state < 2) pthread_cond_wait(&g.cond, &g.lock);
    if (!j->used || strcmp(j->id, id) || j->state != 2 || j->delivered || !j->spool_path[0]) {
        pthread_mutex_unlock(&g.lock);
        respond(fd, rq, 404, "Not Found", NULL, NULL, 0, NULL);
        return;
    }
    j->delivered = 1;
    char spool[128], fmt[32];
    snprintf(spool, sizeof spool, "%s", j->spool_path);
    snprintf(fmt, sizeof fmt, "%s", j->format);
    size_t len = j->doc_len;
    j->spool_path[0] = 0; /* ownership transferred; unlinked right after streaming */
    j->doc_len = 0;
    pthread_mutex_unlock(&g.lock);

    respond_file(fd, rq, fmt, spool, len);
    unlink(spool);
}

static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') *o++ = ' ';
        else if (*s == '%' && s[1] && s[2]) { char h[3] = { s[1], s[2], 0 }; *o++ = (char)strtol(h, NULL, 16); s += 2; }
        else *o++ = *s;
    }
    *o = 0;
}

static const char *form_get(char *body, const char *key, char *out, size_t n)
{
    size_t kl = strlen(key);
    for (char *p = body; p && *p; p = strchr(p, '&') ? strchr(p, '&') + 1 : NULL) {
        if (!strncmp(p, key, kl) && p[kl] == '=') {
            const char *v = p + kl + 1;
            size_t k = strcspn(v, "&");
            if (k >= n) k = n - 1;
            memcpy(out, v, k);
            out[k] = 0;
            url_decode(out);
            return out;
        }
    }
    return NULL;
}

static void ui_page(sbuf *b, const char *msg)
{
    dse5400_holder_info h;
    memset(&h, 0, sizeof h);
    const char *conn = "";
    if (pthread_mutex_trylock(&g.scanner_lock) == 0) {
        if (g.shared && !dse5400_usb_present()) conn = " &middot; <b>scanner not connected</b>";
        else if (acquire() == DSE5400_OK) dse5400_get_holder(g.s, &h);
        else conn = " &middot; <b>scanner busy (in use by another program?)</b>";
        release();
        pthread_mutex_unlock(&g.scanner_lock);
    }
    static const char *hn[] = { "no holder", "35 mm strip (FH-M10)", "35 mm slide (FH-S10)", "unknown" };
    static const char *fn[] = { "Colour positive (slide)", "Colour negative", "B&amp;W positive", "B&amp;W negative" };
    int hi = (int)h.holder;
    if (hi < 0 || hi > 3) hi = 3;
    sb_add(b, "<!doctype html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width'>"
              "<title>%s</title><style>body{font:15px -apple-system,sans-serif;max-width:580px;margin:24px auto;padding:0 16px;"
              "color:#222;background:#fafafa}@media(prefers-color-scheme:dark){body{color:#ddd;background:#1e1e1e}"
              "fieldset{border-color:#444}}fieldset{border:1px solid #ccc;border-radius:8px;margin:12px 0;padding:12px}"
              "label{display:block;margin:6px 0}button{font:inherit;padding:6px 14px;margin:4px 4px 0 0}"
              ".msg{padding:8px;border-radius:6px;background:#2a7a2a22}</style></head><body>"
              "<h2>%s</h2><p>Status: <b>%s</b> &middot; Holder: <b>%s</b>%s</p>",
           g.name, g.name, g.status, hn[hi], conn);
    if (msg && *msg) sb_add(b, "<p class=msg>%s</p>", msg);
    sb_add(b, "<form method=post action=/settings><fieldset><legend>Settings for the next scan</legend><label>Film "
              "<select name=film>");
    for (int i = 0; i < 4; i++) sb_add(b, "<option value=%d%s>%s</option>", i, (int)g.film == i ? " selected" : "", fn[i]);
    sb_add(b, "</select></label><label>Frame <select name=frame><option value=0%s>current</option>", g.frame ? "" : " selected");
    int nf = h.frames ? h.frames : 6;
    for (int i = 1; i <= nf; i++) sb_add(b, "<option%s>%d</option>", g.frame == i ? " selected" : "", i);
    sb_add(b, "</select></label>"
              "<label><input type=checkbox name=af value=1%s> Autofocus before each scan</label>"
              "<label>Autofocus <select name=afmode><option value=0%s>fast</option>"
              "<option value=1%s>classic (original sequence)</option></select></label>"
              "<label>Manual focus position <input name=focus size=5 value=%d> (-170..170)</label>"
              "<label>Exposure correction (EV) <input name=ev size=5 value=%.2f></label>"
              "<label>Grain Dissolver <select name=gd>"
              "<option value=0%s>auto (ON with colour IR)</option>"
              "<option value=1%s>off</option>"
              "<option value=2%s>on</option></select></label>"
              "<label>IR dust &amp; scratch cleaning <select name=ir>"
              "<option value=0%s>off</option>"
              "<option value=1%s>normal</option>"
              "<option value=2%s>strong</option></select></label>"
              "<label>Multi-sampling <select name=samples>",
           g.autofocus ? " checked" : "", g.af_mode == DSE5400_AF_CLASSIC ? "" : " selected",
           g.af_mode == DSE5400_AF_CLASSIC ? " selected" : "", g.focus, g.ev,
           g.gd_mode == DSE5400_GD_AUTO ? " selected" : "",
           g.gd_mode == DSE5400_GD_OFF ? " selected" : "",
           g.gd_mode == DSE5400_GD_ON ? " selected" : "",
           g.ir_mode == DSE5400_IR_OFF ? " selected" : "",
           g.ir_mode == DSE5400_IR_NORMAL ? " selected" : "",
           g.ir_mode == DSE5400_IR_STRONG ? " selected" : "");
    static const int ms[] = { 1, 2, 4, 8 };
    for (int i = 0; i < 4; i++) sb_add(b, "<option%s>%d</option>", g.samples == ms[i] ? " selected" : "", ms[i]);
    sb_add(b, "</select></label><label>Negatives <select name=invert><option value=0%s>raw (invert later)</option>"
              "<option value=1%s>simple invert</option><option value=2%s>Minolta processing (MLTF5400n.icc)</option></select></label>"
              "<button>Save</button></fieldset></form>"
              "<form method=post action=/action><fieldset><legend>Scanner</legend>"
              "<button name=do value=eject>Eject holder</button><button name=do value=home>Return carriage</button>"
              "<button name=do value=autofocus>Autofocus now</button><button name=do value=calibrate>Recalibrate</button>"
              "</fieldset></form><p>Scan from <b>Image Capture</b> or <b>Preview &rarr; File &rarr; Import from Scanner</b>. "
              "Optical resolution up to <b>5400 dpi</b> (35 mm).</p>"
              "<p>Raw DNG, RGBI export, and HDR scans are available from the <code>dse5400</code> CLI.</p></body></html>",
           g.invert == 0 ? " selected" : "", g.invert == 1 ? " selected" : "", g.invert == 2 ? " selected" : "");
}

static void handle_ui(int fd, const request *rq)
{
    char msg[256] = "";
    if (!strcmp(rq->method, "POST") && !strcmp(rq->path, "/settings") && rq->body) {
        char v[64];
        pthread_mutex_lock(&g.lock);
        if (form_get(rq->body, "film", v, sizeof v)) g.film = (dse5400_film)atoi(v);
        if (form_get(rq->body, "frame", v, sizeof v)) g.frame = atoi(v);
        g.autofocus = form_get(rq->body, "af", v, sizeof v) != NULL;
        if (form_get(rq->body, "invert", v, sizeof v)) g.invert = atoi(v);
        if (form_get(rq->body, "focus", v, sizeof v)) g.focus = atoi(v);
        if (form_get(rq->body, "ev", v, sizeof v)) g.ev = atof(v);
        if (form_get(rq->body, "samples", v, sizeof v)) g.samples = atoi(v);
        if (form_get(rq->body, "afmode", v, sizeof v)) g.af_mode = atoi(v) ? DSE5400_AF_CLASSIC : DSE5400_AF_FAST;
        if (form_get(rq->body, "gd", v, sizeof v)) {
            int gd = atoi(v);
            g.gd_mode = gd == 1 ? DSE5400_GD_OFF : gd == 2 ? DSE5400_GD_ON : DSE5400_GD_AUTO;
        }
        if (form_get(rq->body, "ir", v, sizeof v)) {
            int ir = atoi(v);
            g.ir_mode = ir == 1 ? DSE5400_IR_NORMAL : ir == 2 ? DSE5400_IR_STRONG : DSE5400_IR_OFF;
        }
        pthread_mutex_unlock(&g.lock);
        snprintf(msg, sizeof msg, "Settings saved.");
    } else if (!strcmp(rq->method, "POST") && !strcmp(rq->path, "/action") && rq->body) {
        char v[32] = "";
        form_get(rq->body, "do", v, sizeof v);
        pthread_mutex_lock(&g.scanner_lock);
        int r = acquire();
        if (r) ;
        else if (!strcmp(v, "eject")) r = dse5400_eject(g.s);
        else if (!strcmp(v, "home")) r = dse5400_home(g.s);
        else if (!strcmp(v, "calibrate")) {
            uint8_t st = 3;
            g.s->base_state = 3;
            avl_check_scanner_state(g.s, 1, &st);
            r = dse5400_initialize(g.s, 0, NULL, NULL);
        } else if (!strcmp(v, "autofocus")) {
            dse5400_scan_params p;
            dse5400_default_params(&p);
            p.film = g.film;
            p.frame = g.frame;
            p.af_mode = g.af_mode;
            p.gd_mode = g.gd_mode;
            p.ir_mode = g.ir_mode;
            int best = 0;
            if (g.frame) r = dse5400_select_frame(g.s, g.frame);
            if (!r) r = dse5400_autofocus(g.s, &p, &best, NULL, NULL);
            if (!r) { g.focus = best; snprintf(msg, sizeof msg, "Best focus position: %d", best); }
        }
        int code = scanner_code();
        release();
        pthread_mutex_unlock(&g.scanner_lock);
        if (r) snprintf(msg, sizeof msg, "Failed: %s (scanner code 0x%02x)", dse5400_strerror(r), code);
        else if (!*msg) snprintf(msg, sizeof msg, "Done.");
    }
    sbuf b = { 0 };
    ui_page(&b, msg);
    respond(fd, rq, 200, "OK", "text/html; charset=utf-8", b.p, b.n, NULL);
    free(b.p);
}

static void *conn_thread(void *arg)
{
    int fd = (int)(intptr_t)arg;
    size_t cap = 1 << 16, have = 0;
    char *buf = malloc(cap);
    if (!buf) { close(fd); return NULL; }
    request rq;
    while (read_request(fd, &rq, buf, cap, &have) == 0) {
        sbuf b = { 0 };
        if (!strcmp(rq.method, "GET") && !strcmp(rq.path, "/eSCL/ScannerCapabilities")) {
            capabilities(&b);
            respond(fd, &rq, 200, "OK", "text/xml", b.p, b.n, NULL);
        } else if (!strcmp(rq.method, "GET") && !strcmp(rq.path, "/eSCL/ScannerStatus")) {
            pthread_mutex_lock(&g.lock);
            status_xml(&b);
            pthread_mutex_unlock(&g.lock);
            respond(fd, &rq, 200, "OK", "text/xml", b.p, b.n, NULL);
        } else if (!strcmp(rq.method, "POST") && !strcmp(rq.path, "/eSCL/ScanJobs")) {
            post_scan_job(fd, &rq);
        } else if (!strncmp(rq.path, "/eSCL/ScanJobs/", 15)) {
            char id[64] = "";
            const char *p = rq.path + 15;
            size_t k = strcspn(p, "/");
            if (k < sizeof id) { memcpy(id, p, k); id[k] = 0; }
            const char *rest = p + k;
            if (!strcmp(rq.method, "GET") && !strcmp(rest, "/NextDocument")) {
                next_document(fd, &rq, id);
            } else if (!strcmp(rq.method, "DELETE") && !*rest) {
                pthread_mutex_lock(&g.lock);
                job_t *j = find_job(id);
                if (j) {
                    if (j->state < 2) j->state = 4;
                    else if (!j->thread_active) job_unlink(j);
                }
                pthread_cond_broadcast(&g.cond);
                pthread_mutex_unlock(&g.lock);
                respond(fd, &rq, j ? 200 : 404, j ? "OK" : "Not Found", NULL, NULL, 0, NULL);
            } else if (!strcmp(rq.method, "GET") && !strcmp(rest, "/ScanImageInfo")) {
                sb_add(&b, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<scan:ScanImageInfo " NS ">"
                           "<pwg:JobUri>/eSCL/ScanJobs/%s</pwg:JobUri></scan:ScanImageInfo>\n", id);
                respond(fd, &rq, 200, "OK", "text/xml", b.p, b.n, NULL);
            } else {
                respond(fd, &rq, 404, "Not Found", NULL, NULL, 0, NULL);
            }
        } else if (!strcmp(rq.path, "/") || !strcmp(rq.path, "/settings") || !strcmp(rq.path, "/action")) {
            handle_ui(fd, &rq);
        } else {
            respond(fd, &rq, 404, "Not Found", NULL, NULL, 0, NULL);
        }
        free(b.p);
        free(rq.body);
        if (!rq.keep_alive) break;
    }
    free(buf);
    close(fd);
    return NULL;
}

static void poll_button_once(void)
{
    if (!g.watch_button) return;
    if (pthread_mutex_trylock(&g.scanner_lock) != 0) return;
    int pressed = 0;
    int r = acquire_ex(1, 0); /* non-blocking flock; skip warm-up/calib just to poll button */
    if (r == DSE5400_OK) {
        if (dse5400_read_button(g.s, &pressed) == DSE5400_OK && pressed) {
            logmsg("Quick Scan button pressed");
        }
        release();
    }
    pthread_mutex_unlock(&g.scanner_lock);
    if (pressed && g.button_cmd && *g.button_cmd) {
        int rc = system(g.button_cmd);
        logmsg("button command exited with status %d", rc);
    }
}

#ifdef __APPLE__
static void DNSSD_API reg_reply(DNSServiceRef ref, DNSServiceFlags flags, DNSServiceErrorType err, const char *name,
                                const char *type, const char *domain, void *ctx)
{
    (void)ref; (void)flags; (void)ctx;
    if (err) logmsg("Bonjour registration failed (%d)", err);
    else logmsg("advertised as \"%s\" (%s%s) - ready in Image Capture and Preview", name, type, domain);
}

static DNSServiceRef bonjour_register(int local_only, const char *admin, const char *uuidtxt)
{
    TXTRecordRef txt;
    TXTRecordCreate(&txt, 0, NULL);
#define TXT(k, v) TXTRecordSetValue(&txt, k, (uint8_t)strlen(v), v)
    TXT("txtvers", "1");
    TXT("vers", "2.63");
    TXT("rs", "eSCL");
    TXT("ty", g.name);
    TXT("pdl", "image/jpeg,image/png,image/tiff,application/pdf");
    TXT("cs", "color,grayscale");
    TXT("is", "platen");
    TXT("duplex", "F");
    TXT("uuid", uuidtxt);
    TXT("adminurl", admin);
    TXT("note", "film scanner (dse5400)");
#undef TXT
    DNSServiceRef sd = NULL;
    DNSServiceErrorType e = DNSServiceRegister(&sd, 0, local_only ? kDNSServiceInterfaceIndexLocalOnly : 0,
                                               g.name, "_uscan._tcp", NULL, NULL, htons((uint16_t)g.port),
                                               TXTRecordGetLength(&txt), TXTRecordGetBytesPtr(&txt), reg_reply, NULL);
    TXTRecordDeallocate(&txt);
    if (e) {
        logmsg("Bonjour registration failed (%d); clients must be pointed at %s", e, admin);
        return NULL;
    }
    return sd;
}
#endif

int dse5400_escl_serve(dse5400 *s, const dse5400_escl_options *o)
{
    memset(&g, 0, sizeof g);
    g.s = s;
    g.shared = s == NULL;
    g.on_open = o->on_open;
    g.ud = o->ud;
    g.port = o->port ? o->port : 8090;
    g.watch_button = o->watch_button;
    g.button_cmd = o->button_cmd;
    g.log = o->log;
    g.icc = o->icc;
    g.icc_len = o->icc_len;
    g.icc_n = o->icc_n;
    g.icc_n_len = o->icc_n_len;
    snprintf(g.name, sizeof g.name, "%s", o->name ? o->name : DSE5400_MODEL_NAME);
    gethostname(g.host, sizeof g.host);
    if (!strchr(g.host, '.')) strncat(g.host, ".local", sizeof g.host - strlen(g.host) - 1);
    if (o->localhost_only) snprintf(g.host, sizeof g.host, "localhost");
    make_uuid(g.uuid);
    g.film = o->film;
    g.autofocus = 1;
    g.invert = 2; /* negatives default to Minolta processing (MLTF5400n.icc) */
    g.samples = 1;
    g.gd_mode = DSE5400_GD_AUTO;
    g.ir_mode = DSE5400_IR_OFF;
    snprintf(g.status, sizeof g.status, "idle");
    pthread_mutex_init(&g.lock, NULL);
    pthread_mutex_init(&g.scanner_lock, NULL);
    pthread_cond_init(&g.cond, NULL);
    signal(SIGPIPE, SIG_IGN);

    int ls = socket(AF_INET6, SOCK_STREAM, 0);
    if (ls < 0) ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1, zero = 0;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    setsockopt(ls, IPPROTO_IPV6, IPV6_V6ONLY, &zero, sizeof zero);
    struct sockaddr_in6 a = { .sin6_family = AF_INET6, .sin6_port = htons((uint16_t)g.port) };
    a.sin6_addr = o->localhost_only ? in6addr_loopback : in6addr_any;
    if (bind(ls, (struct sockaddr *)&a, sizeof a) < 0 || listen(ls, 16) < 0) {
        logmsg("cannot listen on port %d: %s", g.port, strerror(errno));
        close(ls);
        return -1;
    }

    char admin[300], uuidtxt[48];
    snprintf(admin, sizeof admin, "http://%s:%d/", g.host, g.port);
    snprintf(uuidtxt, sizeof uuidtxt, "%s", g.uuid);
    logmsg("eSCL server listening on port %d (settings page: %s)", g.port, admin);
    if (g.shared) logmsg("shared mode: advisory usb.lock coordinates scanner access");
    if (g.watch_button) logmsg("Quick Scan button watcher enabled under scanner_lock");

#ifdef __APPLE__
    DNSServiceRef sd = NULL;
    int present = -1;
#endif
    time_t last_btn = 0;
    for (;;) {
        if (o->should_stop && o->should_stop(o->stop_ud)) break;
#ifdef __APPLE__
        int now = g.shared ? dse5400_usb_present() : 1;
        if (now != present) {
            present = now;
            if (present && !sd) sd = bonjour_register(o->localhost_only, admin, uuidtxt);
            else if (!present && sd) {
                DNSServiceRefDeallocate(sd);
                sd = NULL;
                logmsg("scanner disconnected: no longer advertised");
            }
        }
#endif
        fd_set rf;
        FD_ZERO(&rf);
        FD_SET(ls, &rf);
        int maxfd = ls;
#ifdef __APPLE__
        int dfd = sd ? DNSServiceRefSockFD(sd) : -1;
        if (dfd >= 0) { FD_SET(dfd, &rf); if (dfd > maxfd) maxfd = dfd; }
#endif
        struct timeval tv = { g.watch_button ? 1 : 3, 0 };
        if (select(maxfd + 1, &rf, NULL, NULL, &tv) < 0) {
            if (o->should_stop && o->should_stop(o->stop_ud)) break;
            if (errno == EINTR) continue;
            break;
        }
#ifdef __APPLE__
        if (dfd >= 0 && FD_ISSET(dfd, &rf)) DNSServiceProcessResult(sd);
#endif
        if (FD_ISSET(ls, &rf)) {
            int c = accept(ls, NULL, NULL);
            if (c < 0) continue;
#ifdef SO_NOSIGPIPE
            setsockopt(c, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
            pthread_t th;
            pthread_create(&th, NULL, conn_thread, (void *)(intptr_t)c);
            pthread_detach(th);
        }
        if (g.watch_button && time(NULL) != last_btn) {
            last_btn = time(NULL);
            poll_button_once();
        }
    }
#ifdef __APPLE__
    if (sd) DNSServiceRefDeallocate(sd);
#endif
    for (int i = 0; i < MAX_JOBS; i++) job_unlink(&g.jobs[i]);
    close(ls);
    return 0;
}
