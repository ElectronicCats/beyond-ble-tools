#!/bin/sh
# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
#
# One-shot FM TX demo: HackRF listens live (speakers + heard.wav), then the
# CatSniffer (fm_tx) transmits the clip stored in its flash.
#   usage: tools/tx_demo.sh [kHz]        (default 433920)
# Load a clip first:  cd fm_tx && python3 fmclip.py voice.wav
set -e
KHZ=${1:-433920}
HERE=$(cd "$(dirname "$0")" && pwd)
python3 "$HERE/hackrf_fmrx.py" --freq "$KHZ" --seconds 16 --wav heard.wav &
LISTENER=$!
sleep 3                                   # HackRF + ffplay startup
python3 "$HERE/jcmd.py" "$HERE/../fm_tx" "play $KHZ 20 9413" --listen 11 | grep -E "play:|fmtx:" || true
wait $LISTENER
echo "saved heard.wav"
