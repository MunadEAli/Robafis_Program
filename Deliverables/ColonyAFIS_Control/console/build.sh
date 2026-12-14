#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
dest="ColonyAFIS.app/Contents"
mkdir -p "$dest/MacOS"
cat > "$dest/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<plist version="1.0"><dict>
<key>CFBundleExecutable</key><string>ColonyAFIS</string>
<key>CFBundleIdentifier</key><string>fr.robafis.colony.console</string>
<key>CFBundleName</key><string>ColonyAFIS</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>NSBluetoothAlwaysUsageDescription</key><string>Connect to the Makeblock MegaPi to read sensors and run confirmed line trials.</string>
<key>NSHighResolutionCapable</key><true/>
</dict></plist>
PLIST
swiftc -module-cache-path "${TMPDIR:-/tmp}/colony-console-cache" console/main.swift console/BenchLink.swift console/Bluetooth.swift -o "$dest/MacOS/ColonyAFIS"
codesign --force --sign - ColonyAFIS.app
