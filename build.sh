#!/bin/bash
# Builds RallyControl into ~/Applications and starts it.
set -e
cd "$(dirname "$0")"
APP="$HOME/Applications/RallyControl.app"
pkill -x RallyControl 2>/dev/null || true
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS"
clang -fobjc-arc -O2 -Wall -mmacosx-version-min=12.0 \
  -o "$APP/Contents/MacOS/RallyControl" RallyControl.m -framework Cocoa -framework IOKit \
  -framework AVFoundation -framework CoreMedia -framework CoreVideo
cat > "$APP/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>CFBundleName</key><string>RallyControl</string>
  <key>CFBundleIdentifier</key><string>com.improv.rallycontrol</string>
  <key>CFBundleExecutable</key><string>RallyControl</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>1.0</string>
  <key>LSMinimumSystemVersion</key><string>12.0</string>
  <key>LSUIElement</key><true/>
  <key>NSCameraUsageDescription</key><string>Measures how sharp the middle of the picture is, for Focus on me.</string>
</dict></plist>
PLIST
codesign --force -s - "$APP"
open "$APP"
echo "Built and started $APP - look for the camera icon in the top bar."
