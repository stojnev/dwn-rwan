#!/bin/bash
# Creates the Python environment for the Mac tools.
set -e
cd "$(dirname "$0")"
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip >/dev/null
pip install -r tools/requirements.txt
mkdir -p captures
echo "Done. Each new Terminal:  cd ~/rpm-meter && source .venv/bin/activate"
