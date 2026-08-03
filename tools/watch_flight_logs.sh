#!/usr/bin/env bash

set -o pipefail

echo "=================================================="
echo "             PX4 VLA LIVE FLIGHT LOG"
echo "=================================================="
echo "Press Ctrl+C to stop."
echo

sudo journalctl \
  -fu px4-vla-bridge.service \
  -o short-iso
