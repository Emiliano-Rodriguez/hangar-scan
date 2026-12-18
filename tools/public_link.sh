#!/usr/bin/env bash
# Turn a public HTTPS link to the running Hangar Scan app on or off.
#
#   tools/public_link.sh on       start the tunnel and print the public URL
#   tools/public_link.sh off      stop it (the app keeps running locally)
#   tools/public_link.sh status   say whether it is on, and the URL
#
# Default: a Cloudflare quick tunnel (no account; random *.trycloudflare.com URL,
# a new one every time it is turned on). For a URL that stays the same across
# on/off, create a named tunnel in the Cloudflare dashboard, point it at
# http://localhost:8150, and export CLOUDFLARE_TUNNEL_TOKEN=... before "on".
set -euo pipefail

NAME=hangar-scan-tunnel
PORT=${HANGAR_SCAN_PORT:-8150}
IMAGE=cloudflare/cloudflared:latest

url() { docker logs "$NAME" 2>&1 | grep -Eo 'https://[a-z0-9-]+\.trycloudflare\.com' | tail -1 || true; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" = true ]; }

case "${1:-status}" in
  on)
    if running; then echo "already on: $(url)"; exit 0; fi
    curl -fsS "http://localhost:$PORT/api/health" >/dev/null \
      || { echo "app is not answering on :$PORT; start it first (see README)"; exit 1; }
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    if [ -n "${CLOUDFLARE_TUNNEL_TOKEN:-}" ]; then
      docker run -d --name "$NAME" --network host --restart unless-stopped "$IMAGE" \
        tunnel --no-autoupdate run --token "$CLOUDFLARE_TUNNEL_TOKEN" >/dev/null
      echo "on (named tunnel: the URL is the hostname set in the Cloudflare dashboard)"
    else
      docker run -d --name "$NAME" --network host --restart unless-stopped "$IMAGE" \
        tunnel --no-autoupdate --url "http://localhost:$PORT" >/dev/null
      for _ in $(seq 30); do u=$(url); [ -n "$u" ] && break; sleep 1; done
      [ -n "${u:-}" ] && echo "on: $u" || { echo "started, but no URL yet: docker logs $NAME"; exit 1; }
    fi ;;
  off)
    docker rm -f "$NAME" >/dev/null 2>&1 && echo off || echo "already off" ;;
  status)
    if running; then echo "on: $(url)"; else echo off; fi ;;
  *) echo "usage: $0 on|off|status"; exit 2 ;;
esac
