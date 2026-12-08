#!/bin/sh
# make.sh VERSION OUT.tar.gz - пакет player для xreal-installer (раскладка от /usrdata).
set -eu
HERE=$(cd "$(dirname "$0")/.." && pwd); S=$(mktemp -d); P=$S/root
mkdir -p "$P/pkg" "$P/opt/packages/player"
echo player > "$P/pkg/ID"; echo "$1" > "$P/pkg/VERSION"
install -m 755 "$HERE/dist/xreal_miniplay" "$P/opt/packages/player/xreal_miniplay"
install -m 644 "$HERE/xpkg/app.conf" "$P/opt/packages/player/app.conf"
( cd "$P" && tar czf "$2" --owner=0 --group=0 pkg opt ); rm -rf "$S"
