#!/bin/bash
# Builds "Spartan Echo.app" (Mac with Apple Silicon) from radar_display/ using Processing 4.
#
# Processing 4.5.8's own export can't include Java on this Mac, so this script exports the
# sketch without Java, then adds the Java that comes with Processing, the app icon and the
# app name, and signs the app so this Mac will run it.
#
# Usage:
#   ./build_mac_app.sh              -> export/Spartan Echo.app
#   ./build_mac_app.sh ~/Desktop    -> ~/Desktop/Spartan Echo.app
set -euo pipefail

PROCESSING=/Applications/Processing.app
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$HERE/export}"
APP="$OUT/Spartan Echo.app"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

echo "1/4 Exporting the sketch..."
"$PROCESSING/Contents/MacOS/Processing" cli --sketch="$HERE/radar_display" --output="$TMP" \
    --variant=macos-aarch64 --no-java --force --export > /dev/null
mkdir -p "$OUT"
rm -rf "$APP"
mv "$TMP/radar_display.app" "$APP"

echo "2/4 Adding Java..."
JDK="$APP/Contents/PlugIns/jdk-17.jdk"
mkdir -p "$JDK/Contents"
cp -R "$PROCESSING/Contents/app/resources/jdk" "$JDK/Contents/Home"
cat > "$JDK/Contents/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>net.adoptium.17.jdk</string>
<key>CFBundleName</key><string>Temurin 17</string>
<key>CFBundlePackageType</key><string>BNDL</string>
<key>CFBundleInfoDictionaryVersion</key><string>6.0</string>
</dict></plist>
PLIST

echo "3/4 Setting the name and icon..."
INFO="$APP/Contents/Info.plist"
PB=/usr/libexec/PlistBuddy
$PB -c "Delete :JVMRuntime" "$INFO" 2>/dev/null || true
$PB -c "Add :JVMRuntime string jdk-17.jdk" "$INFO"
$PB -c "Set :CFBundleName 'Spartan Echo'" "$INFO"
$PB -c "Set :CFBundleDisplayName 'Spartan Echo'" "$INFO"
$PB -c "Set :CFBundleIdentifier edu.sjsu.spartanecho" "$INFO"
# Replace the "About" name and add the Dock name in the Java options
i=0
while opt=$($PB -c "Print :JVMOptions:$i" "$INFO" 2>/dev/null); do
  if [[ "$opt" == *apple.menu.about.name=* ]]; then
    $PB -c "Set :JVMOptions:$i '-Dcom.apple.mrj.application.apple.menu.about.name=Spartan Echo'" "$INFO"
  fi
  i=$((i + 1))
done
$PB -c "Add :JVMOptions:$i string '-Xdock:name=Spartan Echo'" "$INFO"
mkdir -p "$APP/Contents/Resources"
cp "$HERE/assets/spartan-echo.icns" "$APP/Contents/Resources/application.icns"

echo "4/4 Signing..."
codesign --force --sign - "$JDK" 2> /dev/null
codesign --force --sign - "$APP" 2> /dev/null
codesign --verify --deep --strict "$APP"
touch "$APP"  # So Finder shows the new icon

echo "Done: $APP"
