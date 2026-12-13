#!/usr/bin/env bash
# Publish this Mac as smabo-ros.local (mDNS) while smabo-ros runs in Docker Desktop.
# Docker Desktop's containers cannot reach the LAN with multicast, so the Mac does it.
# The PC is then reached as smabo-ros.local (optional: the PC's address works too). Ctrl+C to stop.
#
#   tools/announce_mdns.sh              # the address of en0 (else en1)
#   tools/announce_mdns.sh 192.168.1.10 # a given address
set -euo pipefail
ip="${1:-$(ipconfig getifaddr en0 || ipconfig getifaddr en1 || true)}"
[ -n "$ip" ] || { echo "no LAN address (give one: $0 192.168.1.10)" >&2; exit 1; }
echo "smabo-ros.local -> $ip (rosbridge :9090). Ctrl+C to stop."
exec dns-sd -P smabo-ros _smabo-ros._tcp local 9090 smabo-ros.local "$ip"
