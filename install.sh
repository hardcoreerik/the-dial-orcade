#!/bin/sh
# THE DIAL ORCADE installer launcher for macOS and Linux.
# Usage: ./install.sh [--port /dev/ttyACM0] [--dry-run] [--skip-games]
set -e
cd "$(dirname "$0")"
if command -v python3 >/dev/null 2>&1; then
  exec python3 install.py "$@"
elif command -v python >/dev/null 2>&1; then
  exec python install.py "$@"
else
  echo "Python 3 not found. Install it, then run this again."
  echo "  macOS:  brew install python3   (or python.org)"
  echo "  Debian: sudo apt install python3 python3-pip"
  exit 1
fi
