#!/usr/bin/env bash
# Regenerates ../src/Native/Generated/EspTracking.g.cs from esplego_c.h with
# ClangSharpPInvokeGenerator (a local dotnet tool pinned in
# .config/dotnet-tools.json). CI runs this and fails on any diff.
# ClangSharp 23.x ships its own libclang for linux-x64, osx-arm64, win-x64,
# so no container is needed. Needs a .NET SDK >= 10 on the PATH (or
# DOTNET=/path/to/dotnet).
set -euo pipefail
cd "$(dirname "$0")"
DOTNET="${DOTNET:-dotnet}"
mkdir -p ../src/Native/Generated
"$DOTNET" tool restore >/dev/null
# stdint.h comes from the system: the SDK on macOS, /usr/include on Linux
EXTRA=()
if [ "$(uname)" = Darwin ]; then
  EXTRA=(--additional "-isysroot$(xcrun --show-sdk-path)")
else
  EXTRA=(--additional "-isystem/usr/include" --additional "-isystem/usr/include/$(gcc -dumpmachine 2>/dev/null || echo x86_64-linux-gnu)")
fi
"$DOTNET" tool run ClangSharpPInvokeGenerator -- @clangsharp.rsp "${EXTRA[@]}"
