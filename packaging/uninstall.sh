#!/bin/sh
# Removes dse5400: sudo /usr/local/share/dse5400/uninstall.sh
[ "$(id -u)" = 0 ] || exec sudo "$0" "$@"
USER_ID=$(stat -f %u /dev/console 2>/dev/null)
[ -n "$USER_ID" ] && launchctl bootout "gui/$USER_ID/org.dse5400.airscan" 2>/dev/null
rm -f /Library/LaunchAgents/org.dse5400.airscan.plist /usr/local/bin/dse5400 \
      /usr/local/lib/libdse5400.a /usr/local/include/dse5400.h
rm -rf /usr/local/share/dse5400
pkgutil --forget org.dse5400.driver >/dev/null 2>&1
echo "dse5400 removed (settings and calibration cache remain in ~/Library/Application Support/dse5400)"
