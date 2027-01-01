#!/bin/bash
# Build everything; stages run in parallel and can be run singly: STAGE=parts freecadcmd build_cad.py
S=${LOGDIR:-/tmp}; cd "$(dirname "$0")"
for st in "$@"; do STAGE=$st /opt/fc/env/bin/freecadcmd build_cad.py > $S/cad_$st.log 2>&1 & done; wait
