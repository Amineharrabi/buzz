#!/bin/bash
# Show which OpenGL renderer the container gets through each path. Run with: python buzz.py bench probe
ls /usr/lib/wsl/lib 2>/dev/null | tr '\n' ' '; echo
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
Xvfb :77 -screen 0 640x480x24 2>/dev/null &
sleep 1
echo "== GLX through a virtual screen"
DISPLAY=:77 glxinfo -B 2>&1 | grep -E 'renderer|Accelerated|core profile version|rror'
echo "== EGL, no screen"
eglinfo -B 2>&1 | grep -iE 'platform|renderer|rror|warn' | head -24
echo "== EGL, driver forced"
MESA_LOADER_DRIVER_OVERRIDE=d3d12 eglinfo -B 2>&1 | grep -iE 'platform|renderer|rror|warn' | head -24
kill %1
