#!/usr/bin/env bash
set -euo pipefail

# Turnkey Android64 Geode v6.1.0 build script for Google Colab (NDK r26d)
export ANDROID_NDK_ROOT="${ANDROID_NDK_ROOT:-/content/android-ndk-r26d}"
export GEODE_SDK="${GEODE_SDK:-/content/geode}"

echo "[BeamBot] Building for android64 with GEODE_SDK=$GEODE_SDK"
geode build -p android64 --config Release

echo "[BeamBot] Done! Output package:"
ls -lh build/*.geode
