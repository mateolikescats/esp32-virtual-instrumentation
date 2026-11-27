#!/bin/bash
# Corre un netlist en LTspice (wine) y deja .log y .raw en esta carpeta
LT="$HOME/.wine/drive_c/Program Files/ADI/LTspice/LTspice.exe"
for f in "$@"; do timeout 120 wine "$LT" -b -ascii "$f" >/dev/null 2>&1; done
