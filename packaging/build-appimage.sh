#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
arch="$(uname -m)"
if [[ "$arch" != "x86_64" ]]; then
    echo "This packaging script currently supports x86_64 only (found $arch)." >&2
    exit 1
fi

cd "$root_dir"
cargo build --release

tools_dir="${MECHANICA_APPIMAGE_TOOLS:-$root_dir/target/appimage-tools}"
linuxdeploy="${LINUXDEPLOY:-$tools_dir/linuxdeploy-x86_64.AppImage}"
appimagetool="${APPIMAGETOOL:-$tools_dir/appimagetool-x86_64.AppImage}"

download_tool() {
    local path="$1"
    local url="$2"
    if [[ ! -x "$path" ]]; then
        mkdir -p "$(dirname "$path")"
        curl -fL --retry 3 "$url" -o "$path"
        chmod +x "$path"
    fi
}

download_tool "$linuxdeploy" \
    "https://github.com/linuxdeploy/linuxdeploy/releases/download/continuous/linuxdeploy-x86_64.AppImage"
download_tool "$appimagetool" \
    "https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-x86_64.AppImage"

appdir="$root_dir/target/appimage/Mechanica.AppDir"
output="$root_dir/target/release/Mechanica-x86_64.AppImage"
rm -rf "$appdir"
mkdir -p "$appdir"

"$linuxdeploy" \
    --appdir "$appdir" \
    --executable "$root_dir/target/release/mechanica" \
    --desktop-file "$root_dir/packaging/Mechanica.desktop" \
    --icon-file "$root_dir/packaging/icons/hicolor/256x256/apps/mechanica.png"

mkdir -p "$appdir/usr/share/icons"
cp -a "$root_dir/packaging/icons/hicolor" "$appdir/usr/share/icons/"
install -Dm644 "$root_dir/LICENSE" "$appdir/usr/share/licenses/mechanica/LICENSE"
install -Dm644 \
    "$root_dir/THIRD_PARTY_NOTICES.html" \
    "$appdir/usr/share/licenses/mechanica/THIRD_PARTY_NOTICES.html"
install -Dm644 \
    "$root_dir/packaging/io.github.htofi.mechanica.appdata.xml" \
    "$appdir/usr/share/metainfo/io.github.htofi.mechanica.appdata.xml"

ARCH="$arch" "$appimagetool" "$appdir" "$output"
sha256sum "$output"
