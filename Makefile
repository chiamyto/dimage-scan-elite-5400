UNAME_S := $(shell uname -s)
PREFIX  ?= /usr/local
CFLAGS  ?= -O2 -g
CFLAGS  += -ffp-contract=off -std=c11 -Wall -Wextra -Wno-unused-parameter -Iinclude -Isrc

ifeq ($(UNAME_S),Darwin)
CC      ?= clang
ARCHS   ?= -arch arm64 -arch x86_64
CFLAGS  += $(ARCHS) -mmacosx-version-min=14.0
LDLIBS  += -framework IOKit -framework CoreFoundation -framework CoreGraphics -framework ApplicationServices -framework ImageIO -framework Accelerate -pthread -lm
USB_SRC  = src/usb_macos.c
ARCHIVE  = libtool -static -o $@ $^ 2>/dev/null
else
CC      ?= gcc
CFLAGS  += -D_GNU_SOURCE
LDLIBS  += -pthread -lm
USB_SRC  = src/usb_stub.c
ARCHIVE  = ar rcs $@ $^
endif

# version: 0.1.<commits>, plus short commit id for --version
GIT_COUNT := $(shell git rev-list --count HEAD 2>/dev/null || echo 0)
GIT_SHA   := $(shell git rev-parse --short HEAD 2>/dev/null || echo unknown)
GIT_DIRTY := $(shell test -n "$$(git status --porcelain --untracked-files=no 2>/dev/null)" && echo +dirty)
VERSION   ?= 0.1.$(GIT_COUNT)

LIB_SRC = src/avision.c src/avlib.c src/calib.c src/scanner.c src/image.c \
          $(USB_SRC) src/usb_lock.c src/sim.c src/escl.c src/minolta.c \
          src/minolta_ae.c src/minolta_lut.c src/dng.c src/merge.c \
          src/superres.c src/research.c src/deblur.c src/mtf.c src/imgops.c \
          src/enhance.c src/profiles.c src/fft_portable.c src/ir_clean.c
LIB_OBJ = $(LIB_SRC:src/%.c=build/%.o)
HEADERS = include/dse5400.h src/dse5400_internal.h src/transport.h \
          src/usb_lock.h src/fft_portable.h src/ir_clean.h src/escl.h \
          src/minolta_ae.h src/minolta_lut.h src/superres.h src/imgops.h

all: build/libdse5400.a build/dse5400

build:
	mkdir -p build

build/%.o: src/%.c $(HEADERS) | build
	$(CC) $(CFLAGS) -c $< -o $@

build/libdse5400.a: $(LIB_OBJ)
	rm -f $@
	$(ARCHIVE)

# regenerated only when the version text changes
build/version.h: FORCE | build
	@echo '#define DSE5400_VERSION "$(VERSION)"' > $@.tmp
	@echo '#define DSE5400_COMMIT "$(GIT_SHA)$(GIT_DIRTY)"' >> $@.tmp
	@cmp -s $@.tmp $@ && rm $@.tmp || mv $@.tmp $@

build/dse5400: tools/dse5400.c build/libdse5400.a build/version.h
	$(CC) $(CFLAGS) -Ibuild $< build/libdse5400.a $(LDLIBS) -o $@

build/ir_clean_test: tests/ir_clean_test.c build/libdse5400.a
	$(CC) $(CFLAGS) $< build/libdse5400.a $(LDLIBS) -o $@

build/deblur_test: tests/deblur_test.c build/libdse5400.a
	$(CC) $(CFLAGS) $< build/libdse5400.a $(LDLIBS) -o $@

build/enhance_test: tests/enhance_test.c build/libdse5400.a
	$(CC) $(CFLAGS) $< build/libdse5400.a $(LDLIBS) -o $@

build/minolta_cache: tests/minolta_cache.c build/libdse5400.a
	$(CC) $(CFLAGS) $< build/libdse5400.a $(LDLIBS) -o $@

version:
	@echo $(VERSION) $(GIT_SHA)$(GIT_DIRTY)

FORCE:

ir-test: build/ir_clean_test
	./build/ir_clean_test

unit-test: build/ir_clean_test build/deblur_test build/enhance_test build/minolta_cache
	./build/ir_clean_test
	./build/deblur_test
	./build/enhance_test

test: build/dse5400 unit-test
	./tests/run_sim_tests.sh

# Needs: pip install unicorn; ORIGINAL_BASE=<MFSBaseLib> ORIGINAL_MFS=<MFSLib> DSE5400_FIRMWARE=<DS_Elite5400.BIN>
difftest:
	CC="$(CC)" ./tests/run_diff.sh

# Installs the binary, library, header and unmodified Konica Minolta colour profiles.
# FIRMWARE=path/to/DS_Elite5400.BIN optionally installs the firmware image used
# only by the opt-in --firmware-update flag (OFF by default).
install: all
	install -d $(PREFIX)/bin $(PREFIX)/lib $(PREFIX)/include $(PREFIX)/share/dse5400
	install -m 755 build/dse5400 $(PREFIX)/bin/
	install -m 644 build/libdse5400.a $(PREFIX)/lib/
	install -m 644 include/dse5400.h $(PREFIX)/include/
	install -m 644 profiles/MLTF5400.icc profiles/MLTF5400p.icc profiles/MLTF5400n.icc profiles/NOTICE $(PREFIX)/share/dse5400/
	install -m 755 packaging/uninstall.sh $(PREFIX)/share/dse5400/
	if [ -n "$(FIRMWARE)" ]; then install -m 644 "$(FIRMWARE)" $(PREFIX)/share/dse5400/DS_Elite5400.BIN; fi

# Image Capture service for the current user only (macOS)
AGENT = $(HOME)/Library/LaunchAgents/org.dse5400.airscan.plist
install-agent: install
	sed "s|@BIN@|$(PREFIX)/bin/dse5400|" packaging/org.dse5400.airscan.plist > $(AGENT)
	launchctl bootout gui/$$(id -u)/org.dse5400.airscan 2>/dev/null || true
	launchctl bootstrap gui/$$(id -u) $(AGENT)

uninstall-agent:
	launchctl bootout gui/$$(id -u)/org.dse5400.airscan 2>/dev/null || true
	rm -f $(AGENT)

# ---- macOS installer package (.pkg & .dmg) ----------------------------------
PKGROOT = build/pkgroot
PKG     = build/dse5400-$(VERSION).pkg
DMG     = build/dse5400-$(VERSION).dmg

pkg: all
	rm -rf $(PKGROOT) build/pkgres build/dse5400-component.pkg $(PKG)
	$(MAKE) install PREFIX=$(CURDIR)/$(PKGROOT)/usr/local
	@if [ -n "$(SIGN_APP)" ]; then \
	    codesign --force --options runtime --timestamp --sign "$(SIGN_APP)" $(PKGROOT)/usr/local/bin/dse5400; \
	else echo "note: SIGN_APP not set, binary is unsigned/ad-hoc"; fi
	install -d $(PKGROOT)/Library/LaunchAgents
	sed "s|@BIN@|/usr/local/bin/dse5400|" packaging/org.dse5400.airscan.plist > $(PKGROOT)/Library/LaunchAgents/org.dse5400.airscan.plist
	cp README.md $(PKGROOT)/usr/local/share/dse5400/README.md
	cp LICENSE $(PKGROOT)/usr/local/share/dse5400/LICENSE
	xattr -cr $(PKGROOT)
	COPYFILE_DISABLE=1 pkgbuild --root $(PKGROOT) --identifier org.dse5400.driver --version $(VERSION) \
	    --scripts packaging/scripts --install-location / build/dse5400-component.pkg
	mkdir -p build/pkgres
	cp packaging/resources/*.html build/pkgres/
	cp LICENSE build/pkgres/LICENSE.txt
	sed "s|@VERSION@|$(VERSION)|" packaging/distribution.xml > build/distribution.xml
	productbuild --distribution build/distribution.xml --resources build/pkgres --package-path build \
	    $(if $(SIGN_INSTALLER),--sign "$(SIGN_INSTALLER)" --timestamp) $(PKG)
	@if [ -n "$(NOTARY_PROFILE)" ]; then \
	    xcrun notarytool submit $(PKG) --keychain-profile "$(NOTARY_PROFILE)" --wait && xcrun stapler staple $(PKG); \
	else echo "note: NOTARY_PROFILE not set, package not notarised"; fi
	@echo "built $(PKG)"

dmg: pkg
	rm -rf build/dmgroot $(DMG)
	mkdir -p build/dmgroot
	cp $(PKG) build/dmgroot/
	cp README.md LICENSE build/dmgroot/
	hdiutil create -volname "dse5400 $(VERSION)" -srcfolder build/dmgroot -ov -format UDZO $(DMG)
	@echo "built $(DMG)"

clean:
	rm -rf build

.PHONY: all pkg dmg ir-test unit-test test version FORCE difftest install install-agent uninstall-agent clean
