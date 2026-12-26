/*
 * Output helpers: dependency-free streaming multi-strip baseline TIFF writer
 * and reader (8/16 bit, 1-ch gray, 3-ch RGB, 4-ch RGBI with ExtraSamples=0/2,
 * ICC profile embedding, resolution tags) and simple negative inversion.
 */
#include "dse5400_internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

static void w16(FILE *f, uint16_t v) { fputc(v & 0xff, f); fputc(v >> 8, f); }
static void w32(FILE *f, uint32_t v) { w16(f, (uint16_t)v); w16(f, (uint16_t)(v >> 16)); }

static void entry(FILE *f, uint16_t tag, uint16_t type, uint32_t count, uint32_t value)
{
    w16(f, tag);
    w16(f, type);
    w32(f, count);
    if (type == 3 && count == 1) { w16(f, (uint16_t)value); w16(f, 0); }
    else w32(f, value);
}

/* Write chunky 1/3/4-channel TIFF using <= 256 KiB strips so 40.8 MP RGBI
 * images never require a duplicate full-frame conversion buffer. */
static int write_tiff_internal(const dse5400_image *img, const uint16_t *ir_plane,
                               const char *path, const void *icc, size_t icc_len)
{
    if (!img || !img->data || !path || img->width <= 0 || img->height <= 0)
        return DSE5400_ERR_PARAM;
    if (img->bits != 8 && img->bits != 16)
        return DSE5400_ERR_PARAM;
    const int has_separate_ir = (ir_plane != NULL && img->channels == 3 && img->bits == 16);
    const int spp = has_separate_ir ? 4 : img->channels;
    if (spp != 1 && spp != 3 && spp != 4)
        return DSE5400_ERR_PARAM;
    if (!icc) icc_len = 0;

    FILE *f = fopen(path, "wb");
    if (!f) return DSE5400_ERR_IO;

    const size_t bps_bytes = (size_t)img->bits / 8;
    const size_t row_bytes = (size_t)img->width * (size_t)spp * bps_bytes;
    const size_t total_bytes = row_bytes * (size_t)img->height;
    /* Guard 32-bit classic TIFF offset limit (4 GiB) */
    if (total_bytes > 0xf0000000u) { fclose(f); return DSE5400_ERR_PARAM; }

    uint32_t rows_per_strip = (uint32_t)(262144u / (row_bytes ? row_bytes : 1));
    if (rows_per_strip < 1) rows_per_strip = 1;
    if (rows_per_strip > (uint32_t)img->height) rows_per_strip = (uint32_t)img->height;
    const uint32_t nstrips = ((uint32_t)img->height + rows_per_strip - 1u) / rows_per_strip;

    static const char sw[] = "dse5400 (DiMAGE Scan Elite 5400 driver)";
    const int has_extra = (spp == 4);
    const uint16_t nent = (uint16_t)(14 + (has_extra ? 1 : 0) + (icc_len ? 1 : 0));
    const uint32_t ifd = 8;
    const uint32_t extra = ifd + 2 + (uint32_t)nent * 12 + 4;
    const uint32_t bps_off = extra;                          /* up to 4 x SHORT (8 B) */
    const uint32_t xres_off = bps_off + 8;
    const uint32_t yres_off = xres_off + 8;
    const uint32_t sw_off = yres_off + 8;
    const uint32_t so_off = (sw_off + (uint32_t)sizeof sw + 3u) & ~3u;
    const uint32_t sb_off = so_off + (nstrips > 1 ? nstrips * 4u : 0u);
    const uint32_t icc_off = (sb_off + (nstrips > 1 ? nstrips * 4u : 0u) + 3u) & ~3u;
    const uint32_t data_off = (icc_off + (uint32_t)icc_len + 15u) & ~15u;

    /* TIFF IFD tags MUST be in ascending numeric order */
    fputs("II", f);
    w16(f, 42);
    w32(f, ifd);
    w16(f, nent);
    entry(f, 256, 4, 1, (uint32_t)img->width);
    entry(f, 257, 4, 1, (uint32_t)img->height);
    if (spp >= 3) entry(f, 258, 3, (uint32_t)spp, bps_off);
    else entry(f, 258, 3, 1, (uint32_t)img->bits);
    entry(f, 259, 3, 1, 1);                                  /* uncompressed */
    entry(f, 262, 3, 1, spp >= 3 ? 2 : 1);                   /* RGB / BlackIsZero */
    if (nstrips == 1) entry(f, 273, 4, 1, data_off);
    else entry(f, 273, 4, nstrips, so_off);
    entry(f, 274, 3, 1, 1);
    entry(f, 277, 3, 1, (uint32_t)spp);
    entry(f, 278, 4, 1, rows_per_strip);
    if (nstrips == 1) entry(f, 279, 4, 1, (uint32_t)total_bytes);
    else entry(f, 279, 4, nstrips, sb_off);
    entry(f, 282, 5, 1, xres_off);
    entry(f, 283, 5, 1, yres_off);
    entry(f, 296, 3, 1, 2);                                  /* inch */
    entry(f, 305, 2, (uint32_t)sizeof sw, sw_off);
    if (has_extra) entry(f, 338, 3, 1, 0);                   /* ExtraSamples = Unspecified (IR) */
    if (icc_len) entry(f, 34675, 7, (uint32_t)icc_len, icc_off);
    w32(f, 0);                                               /* next IFD = 0 */

    for (int i = 0; i < 4; i++) w16(f, (uint16_t)img->bits);
    uint32_t dpi = img->dpi > 0 ? (uint32_t)img->dpi : 1u;
    w32(f, dpi); w32(f, 1);
    w32(f, dpi); w32(f, 1);
    fwrite(sw, 1, sizeof sw, f);

    if (nstrips > 1) {
        while ((uint32_t)ftell(f) < so_off) fputc(0, f);
        uint32_t cur_off = data_off;
        for (uint32_t s = 0; s < nstrips; s++) {
            uint32_t r0 = s * rows_per_strip;
            uint32_t rc = (uint32_t)img->height - r0;
            if (rc > rows_per_strip) rc = rows_per_strip;
            uint32_t sb = (uint32_t)((size_t)rc * row_bytes);
            w32(f, cur_off);
            cur_off += sb;
        }
        for (uint32_t s = 0; s < nstrips; s++) {
            uint32_t r0 = s * rows_per_strip;
            uint32_t rc = (uint32_t)img->height - r0;
            if (rc > rows_per_strip) rc = rows_per_strip;
            uint32_t sb = (uint32_t)((size_t)rc * row_bytes);
            w32(f, sb);
        }
    }
    if (icc_len) {
        while ((uint32_t)ftell(f) < icc_off) fputc(0, f);
        fwrite(icc, 1, icc_len, f);
    }
    while ((uint32_t)ftell(f) < data_off) fputc(0, f);

    uint8_t *rowbuf = malloc(row_bytes);
    if (!rowbuf) { fclose(f); return DSE5400_ERR_NOMEM; }

    for (int y = 0; y < img->height; y++) {
        if (has_separate_ir) {
            const uint16_t *rgb_row = (const uint16_t *)(img->data + (size_t)y * img->stride);
            const uint16_t *ir_row = ir_plane + (size_t)y * (size_t)img->width;
            for (int x = 0; x < img->width; x++) {
                size_t o = (size_t)x * 8;
                put_le16(rowbuf + o + 0, rgb_row[x * 3 + 0]);
                put_le16(rowbuf + o + 2, rgb_row[x * 3 + 1]);
                put_le16(rowbuf + o + 4, rgb_row[x * 3 + 2]);
                put_le16(rowbuf + o + 6, ir_row[x]);
            }
            fwrite(rowbuf, 1, row_bytes, f);
        } else if (img->bits == 16) {
            const uint16_t *src = (const uint16_t *)(img->data + (size_t)y * img->stride);
            size_t nsamp = (size_t)img->width * (size_t)spp;
            for (size_t i = 0; i < nsamp; i++) put_le16(rowbuf + i * 2, src[i]);
            fwrite(rowbuf, 1, row_bytes, f);
        } else {
            fwrite(img->data + (size_t)y * img->stride, 1, row_bytes, f);
        }
    }
    free(rowbuf);
    int ok = !ferror(f) && fflush(f) == 0;
    fclose(f);
    return ok ? DSE5400_OK : DSE5400_ERR_IO;
}

int dse5400_write_tiff(const dse5400_image *img, const char *path)
{
    return write_tiff_internal(img, NULL, path, NULL, 0);
}

int dse5400_write_tiff_icc(const dse5400_image *img, const char *path, const void *icc, size_t icc_len)
{
    return write_tiff_internal(img, NULL, path, icc, icc_len);
}

int dse5400_write_tiff_rgbi(const dse5400_image *rgb, const uint16_t *ir, const char *path,
                            const void *icc, size_t icc_len)
{
    if (!rgb || !ir || rgb->channels != 3 || rgb->bits != 16)
        return DSE5400_ERR_PARAM;
    return write_tiff_internal(rgb, ir, path, icc, icc_len);
}

void dse5400_to_display(dse5400_image *im)
{
    if (im->bits != 16) return;
    const size_t n = (size_t)im->width * im->height * im->channels;
    uint16_t *p = (uint16_t *)im->data;
    uint32_t *hist = calloc(65536, sizeof *hist);
    uint8_t *lut = malloc(65536);
    if (!hist || !lut) { free(hist); free(lut); return; }
    for (size_t i = 0; i < n; i++) hist[p[i]]++;
    size_t tail = n / 1000, acc = 0;
    int lo = 0, hi = 65535;
    while (lo < 65535 && acc + hist[lo] <= tail) acc += hist[lo++];
    acc = 0;
    while (hi > lo && acc + hist[hi] <= tail) acc += hist[hi--];
    if (hi - lo < 256) { lo = 0; hi = 65535; }
    for (int v = 0; v < 65536; v++) {
        double x = (double)(v - lo) / (hi - lo);
        x = x < 0 ? 0 : x > 1 ? 1 : x;
        lut[v] = (uint8_t)(pow(x, 1 / 2.2) * 255 + 0.5);
    }
    for (size_t i = 0; i < n; i++) im->data[i] = lut[p[i]];
    free(hist);
    free(lut);
    im->bits = 8;
    im->stride = (size_t)im->width * im->channels;
}

static int inv_bin(const dse5400_image *img, size_t k)
{
    if (img->bits == 32) {
        float v = ((const float *)img->data)[k] * 65535.0f;
        return v > 0 ? v < 65535 ? (int)(v + 0.5f) : 65535 : 0;
    }
    return img->bits == 16 ? ((const uint16_t *)img->data)[k] : img->data[k];
}

void dse5400_invert_negative(dse5400_image *img, int auto_levels)
{
    if (img->bits != 8 && img->bits != 16 && img->bits != 32) return;
    const int ch = img->channels, fl = img->bits == 32, w = img->width, h = img->height;
    const size_t n = (size_t)w * h;
    const int max = img->bits == 8 ? 255 : 65535;
    const double R = 2.0, lfloor = pow(10, -R);
    uint32_t *hist = malloc(((size_t)max + 1) * sizeof *hist);
    uint16_t *lut = malloc(((size_t)max + 1) * sizeof *lut);
    double *rows = calloc((size_t)h, sizeof *rows), *cols = calloc((size_t)w, sizeof *cols);
    if (!hist || !lut || !rows || !cols) { free(hist); free(lut); free(rows); free(cols); return; }

    double base_sum = 0;
    for (int c = 0; c < ch; c++) {
        memset(hist, 0, ((size_t)max + 1) * sizeof *hist);
        for (size_t i = 0; i < n; i++) hist[inv_bin(img, i * ch + c)]++;
        size_t acc = 0, tail = auto_levels ? n / 200 : 0;
        int hi = max;
        while (hi > 0 && acc + hist[hi] <= tail) acc += hist[hi--];
        base_sum += hi;
    }
    const double opaque = base_sum / 100;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            for (int c = 0; c < ch; c++) rows[y] += inv_bin(img, ((size_t)y * w + x) * ch + c);
    int x0 = 0, x1 = w, y0 = 0, y1 = h;
    while (y0 < y1 && rows[y0] / w < opaque) y0++;
    while (y1 > y0 && rows[y1 - 1] / w < opaque) y1--;
    for (int y = y0; y < y1; y++)
        for (int x = 0; x < w; x++)
            for (int c = 0; c < ch; c++) cols[x] += inv_bin(img, ((size_t)y * w + x) * ch + c);
    while (x0 < x1 && cols[x0] / (y1 - y0) < opaque) x0++;
    while (x1 > x0 && cols[x1 - 1] / (y1 - y0) < opaque) x1--;
    if (x1 - x0 < w / 4 || y1 - y0 < h / 4) { x0 = 0; x1 = w; y0 = 0; y1 = h; }
    const size_t nb = (size_t)(x1 - x0) * (y1 - y0);

    float *fd = (float *)img->data;
    for (int c = 0; c < ch; c++) {
        memset(hist, 0, ((size_t)max + 1) * sizeof *hist);
        for (int y = y0; y < y1; y++)
            for (int x = x0; x < x1; x++) hist[inv_bin(img, ((size_t)y * w + x) * ch + c)]++;
        const size_t tail = auto_levels ? nb / 200 : 0;
        size_t acc = 0;
        int lo = 0, hi = max;
        while (lo < max && acc + hist[lo] <= tail) acc += hist[lo++];
        acc = 0;
        while (hi > lo && acc + hist[hi] <= tail) acc += hist[hi--];
        const double base = hi > 0 ? hi : 1, dense = lo > 0 ? lo : 0.5;
        double dmax = log10(base / dense);
        if (dmax < 0.05) dmax = 0.05;
        if (fl) {
            for (size_t i = 0; i < n; i++) {
                size_t k = i * ch + c;
                double v = fd[k] * 65535.0;
                double d = log10(base / (v > 0.5 ? v : 0.5)) / dmax;
                d = d < 0 ? 0 : d > 1 ? 1 : d;
                fd[k] = (float)((pow(10, R * (d - 1)) - lfloor) / (1 - lfloor));
            }
            continue;
        }
        for (int v = 0; v <= max; v++) {
            double d = log10(base / (v > 0 ? v : 0.5)) / dmax;
            d = d < 0 ? 0 : d > 1 ? 1 : d;
            double l = (pow(10, R * (d - 1)) - lfloor) / (1 - lfloor);
            lut[v] = (uint16_t)(l * max + 0.5);
        }
        for (size_t i = 0; i < n; i++) {
            size_t k = i * ch + c;
            if (img->bits == 16) ((uint16_t *)img->data)[k] = lut[((uint16_t *)img->data)[k]];
            else img->data[k] = (uint8_t)lut[img->data[k]];
        }
    }
    free(hist);
    free(lut);
    free(rows);
    free(cols);
    img->inverted = 1;
}

static uint16_t rd_u16(const uint8_t *p, int be) { return be ? be16(p) : le16(p); }
static uint32_t rd_u32(const uint8_t *p, int be)
{
    return be ? be32(p) : ((uint32_t)le16(p) | (uint32_t)le16(p + 2) << 16);
}

static int f_read_at(FILE *f, uint64_t off, void *buf, size_t len)
{
    if (fseeko(f, (off_t)off, SEEK_SET) != 0) return -1;
    return fread(buf, 1, len, f) == len ? 0 : -1;
}

/* Streaming multi-strip TIFF reader: one IFD, uncompressed, chunky, 8/16 bit,
 * 1/3/4 samples, any strip layout, either byte order. Reads strips directly
 * from FILE* without buffering the whole TIFF in memory. */
static int read_tiff_internal(const char *path, dse5400_image *img, int split_ir, uint16_t **ir_out)
{
    memset(img, 0, sizeof *img);
    if (ir_out) *ir_out = NULL;
    FILE *f = fopen(path, "rb");
    if (!f) return DSE5400_ERR_IO;
    if (fseeko(f, 0, SEEK_END) != 0) { fclose(f); return DSE5400_ERR_IO; }
    off_t fsz = ftello(f);
    if (fsz < 16) { fclose(f); return DSE5400_ERR_PARAM; }
    uint64_t file_size = (uint64_t)fsz;

    uint8_t hdr[8];
    if (f_read_at(f, 0, hdr, 8) != 0) { fclose(f); return DSE5400_ERR_IO; }
    if ((hdr[0] != 'I' && hdr[0] != 'M') || (hdr[0] != hdr[1])) {
        fclose(f); return DSE5400_ERR_PARAM;
    }
    int be = hdr[0] == 'M';
    if (rd_u16(hdr + 2, be) != 42) { fclose(f); return DSE5400_ERR_PARAM; }
    uint32_t ifd_off = rd_u32(hdr + 4, be);
    if ((uint64_t)ifd_off + 2 > file_size) { fclose(f); return DSE5400_ERR_PARAM; }

    uint8_t cnt_buf[2];
    if (f_read_at(f, ifd_off, cnt_buf, 2) != 0) { fclose(f); return DSE5400_ERR_IO; }
    uint32_t n = rd_u16(cnt_buf, be);
    if ((uint64_t)ifd_off + 2 + (uint64_t)n * 12 > file_size) { fclose(f); return DSE5400_ERR_PARAM; }

    uint8_t *ents = malloc((size_t)n * 12);
    if (!ents) { fclose(f); return DSE5400_ERR_NOMEM; }
    if (f_read_at(f, ifd_off + 2, ents, (size_t)n * 12) != 0) {
        free(ents); fclose(f); return DSE5400_ERR_IO;
    }

    int r = DSE5400_ERR_PARAM;
    uint32_t w = 0, h = 0, bps = 8, spp = 1, comp = 1, planar = 1, xres_off = 0;
    uint32_t so_cnt = 0, so_type = 4, so_val = 0, sb_cnt = 0, sb_type = 4, sb_val = 0;
    for (uint32_t i = 0; i < n; i++) {
        const uint8_t *e = ents + i * 12;
        uint32_t tag = rd_u16(e, be);
        uint32_t type = rd_u16(e + 2, be);
        uint32_t cnt = rd_u32(e + 4, be);
        uint32_t val = (type == 3 && cnt == 1) ? rd_u16(e + 8, be) : rd_u32(e + 8, be);
        switch (tag) {
        case 256: w = val; break;
        case 257: h = val; break;
        case 258:
            if (cnt == 1) bps = val;
            else {
                uint8_t b2[2];
                if (f_read_at(f, rd_u32(e + 8, be), b2, 2) == 0) bps = rd_u16(b2, be);
            }
            break;
        case 259: comp = val; break;
        case 277: spp = val; break;
        case 284: planar = val; break;
        case 282: xres_off = rd_u32(e + 8, be); break;
        case 273: so_cnt = cnt; so_type = type; so_val = val; break;
        case 279: sb_cnt = cnt; sb_type = type; sb_val = val; break;
        }
    }
    free(ents);

    if (!w || !h || comp != 1 || planar != 1 || (bps != 8 && bps != 16) ||
        (spp != 1 && spp != 3 && spp != 4) || !so_cnt || (sb_cnt && sb_cnt != so_cnt)) {
        fclose(f);
        return DSE5400_ERR_PARAM;
    }

    uint32_t *strip_off = malloc((size_t)so_cnt * sizeof(uint32_t));
    uint32_t *strip_len = malloc((size_t)so_cnt * sizeof(uint32_t));
    if (!strip_off || !strip_len) {
        free(strip_off); free(strip_len); fclose(f); return DSE5400_ERR_NOMEM;
    }
    if (so_cnt == 1) {
        strip_off[0] = so_val;
    } else {
        size_t sz = (size_t)so_cnt * (so_type == 3 ? 2u : 4u);
        uint8_t *tmp = malloc(sz);
        if (!tmp || f_read_at(f, so_val, tmp, sz) != 0) {
            free(tmp); free(strip_off); free(strip_len); fclose(f); return DSE5400_ERR_IO;
        }
        for (uint32_t s = 0; s < so_cnt; s++)
            strip_off[s] = so_type == 3 ? rd_u16(tmp + s * 2, be) : rd_u32(tmp + s * 4, be);
        free(tmp);
    }
    if (sb_cnt == 1) {
        strip_len[0] = sb_val;
    } else if (sb_cnt > 1) {
        size_t sz = (size_t)sb_cnt * (sb_type == 3 ? 2u : 4u);
        uint8_t *tmp = malloc(sz);
        if (!tmp || f_read_at(f, sb_val, tmp, sz) != 0) {
            free(tmp); free(strip_off); free(strip_len); fclose(f); return DSE5400_ERR_IO;
        }
        for (uint32_t s = 0; s < sb_cnt; s++)
            strip_len[s] = sb_type == 3 ? rd_u16(tmp + s * 2, be) : rd_u32(tmp + s * 4, be);
        free(tmp);
    } else {
        strip_len[0] = (uint32_t)((size_t)w * h * spp * (bps / 8));
    }

    const size_t bps_bytes = bps / 8;
    const size_t file_bytes = (size_t)w * h * spp * bps_bytes;
    int do_split = (split_ir && spp == 4 && bps == 16 && ir_out != NULL);
    const size_t out_spp = do_split ? 3 : spp;
    const size_t out_bytes = (size_t)w * h * out_spp * bps_bytes;

    uint8_t *px = malloc(out_bytes);
    uint16_t *ir = do_split ? malloc((size_t)w * h * sizeof(uint16_t)) : NULL;
    if (!px || (do_split && !ir)) {
        free(px); free(ir); free(strip_off); free(strip_len); fclose(f);
        return DSE5400_ERR_NOMEM;
    }

    if (do_split) {
        uint8_t *tmp = NULL;
        size_t tmp_cap = 0, pix_done = 0, npix = (size_t)w * h;
        size_t rem_byte = 0;
        uint8_t partial[8];
        for (uint32_t s = 0; s < so_cnt && pix_done < npix; s++) {
            if ((uint64_t)strip_off[s] + strip_len[s] > file_size) { r = DSE5400_ERR_PARAM; goto fail; }
            size_t len = strip_len[s];
            if (len > tmp_cap) {
                uint8_t *nt = realloc(tmp, len);
                if (!nt) { r = DSE5400_ERR_NOMEM; free(tmp); goto fail; }
                tmp = nt; tmp_cap = len;
            }
            if (f_read_at(f, strip_off[s], tmp, len) != 0) { r = DSE5400_ERR_IO; free(tmp); goto fail; }
            size_t pos = 0;
            uint16_t *rgb16 = (uint16_t *)px;
            if (rem_byte > 0) {
                while (rem_byte < 8 && pos < len) partial[rem_byte++] = tmp[pos++];
                if (rem_byte == 8 && pix_done < npix) {
                    rgb16[pix_done * 3 + 0] = rd_u16(partial + 0, be);
                    rgb16[pix_done * 3 + 1] = rd_u16(partial + 2, be);
                    rgb16[pix_done * 3 + 2] = rd_u16(partial + 4, be);
                    ir[pix_done] = rd_u16(partial + 6, be);
                    pix_done++; rem_byte = 0;
                }
            }
            while (pos + 8 <= len && pix_done < npix) {
                rgb16[pix_done * 3 + 0] = rd_u16(tmp + pos + 0, be);
                rgb16[pix_done * 3 + 1] = rd_u16(tmp + pos + 2, be);
                rgb16[pix_done * 3 + 2] = rd_u16(tmp + pos + 4, be);
                ir[pix_done] = rd_u16(tmp + pos + 6, be);
                pix_done++; pos += 8;
            }
            while (pos < len) partial[rem_byte++] = tmp[pos++];
        }
        free(tmp);
        if (pix_done != npix) { r = DSE5400_ERR_PARAM; goto fail; }
    } else {
        size_t done = 0;
        for (uint32_t s = 0; s < so_cnt && done < file_bytes; s++) {
            uint32_t len = strip_len[s];
            if ((uint64_t)strip_off[s] + len > file_size) { r = DSE5400_ERR_PARAM; goto fail; }
            if (len > file_bytes - done) len = (uint32_t)(file_bytes - done);
            if (f_read_at(f, strip_off[s], px + done, len) != 0) { r = DSE5400_ERR_IO; goto fail; }
            done += len;
        }
        if (done != file_bytes) { r = DSE5400_ERR_PARAM; goto fail; }
        if (bps == 16 && be) {
            for (size_t i = 0; i < out_bytes; i += 2) {
                uint8_t t = px[i]; px[i] = px[i + 1]; px[i + 1] = t;
            }
        }
    }

    int dpi = 0;
    if (xres_off && (uint64_t)xres_off + 8 <= file_size) {
        uint8_t rb[8];
        if (f_read_at(f, xres_off, rb, 8) == 0) {
            uint32_t den = rd_u32(rb + 4, be);
            if (den) dpi = (int)(rd_u32(rb, be) / den);
        }
    }

    free(strip_off);
    free(strip_len);
    fclose(f);

    img->width = (int)w;
    img->height = (int)h;
    img->channels = (int)out_spp;
    img->bits = (int)bps;
    img->stride = (size_t)w * out_spp * bps_bytes;
    img->data = px;
    img->dpi = dpi;
    for (int c = 0; c < 3; c++) img->digital_gain[c] = 1.0;
    if (do_split) *ir_out = ir;
    return DSE5400_OK;

fail:
    free(px);
    free(ir);
    free(strip_off);
    free(strip_len);
    fclose(f);
    return r;
}

int dse5400_read_tiff(const char *path, dse5400_image *img)
{
    return read_tiff_internal(path, img, 0, NULL);
}

int dse5400_read_tiff_rgbi(const char *path, dse5400_image *rgb, uint16_t **ir_out)
{
    return read_tiff_internal(path, rgb, 1, ir_out);
}

/* The settings and calibration folder, ~/Library/Application Support/dse5400
 * (DSE5400_SUPPORT_DIR overrides it: tests), created if needed. */
int dse5400_support_path(const char *name, char *out, size_t n)
{
    const char *env = getenv("DSE5400_SUPPORT_DIR"), *home = getenv("HOME");
    char d[1024];
    if (env && *env) snprintf(d, sizeof d, "%s", env);
    else {
#ifdef __APPLE__
        snprintf(d, sizeof d, "%s/Library/Application Support/dse5400", home ? home : ".");
#else
        const char *xdg = getenv("XDG_CONFIG_HOME");
        if (xdg && *xdg) snprintf(d, sizeof d, "%s/dse5400", xdg);
        else snprintf(d, sizeof d, "%s/.config/dse5400", home ? home : ".");
#endif
    }
    for (char *q = d + 1; *q; q++)
        if (*q == '/') { *q = 0; mkdir(d, 0755); *q = '/'; }
    mkdir(d, 0755);
    int k = snprintf(out, n, "%s/%s", d, name);
    return k > 0 && (size_t)k < n ? 0 : -1;
}
