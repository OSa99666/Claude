#!/usr/bin/env bash
# Creates ONE desktop/app-menu launcher that starts all seven simulations together against the real PLC (run-all.sh).
#   ./install_desktop_launcher.sh            -> ~/.local/share/applications + ~/Desktop (if it exists)
# Extra arguments are passed on to run-all.sh, e.g.  ./install_desktop_launcher.sh --tile   (arrange the 7 windows in a grid)
set -eu
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
NAME="PLC Demo Simulations (all 7)"
ENTRY="[Desktop Entry]
Type=Application
Name=$NAME
Comment=All seven simulations on the common OPC UA server (real PLC)
Exec=bash -c 'cd \"$HERE\" && ./run-all.sh $*; echo; read -p \"Press Enter to close\"'
Terminal=true
Categories=Development;Education;"
mkdir -p "$HOME/.local/share/applications"
printf '%s\n' "$ENTRY" > "$HOME/.local/share/applications/plc-demo-all.desktop"
if [ -d "$HOME/Desktop" ]; then
    printf '%s\n' "$ENTRY" > "$HOME/Desktop/plc-demo-all.desktop"
    chmod +x "$HOME/Desktop/plc-demo-all.desktop"
    command -v gio >/dev/null && gio set "$HOME/Desktop/plc-demo-all.desktop" metadata::trusted true 2>/dev/null || true
fi
echo "launcher installed ($NAME)"
