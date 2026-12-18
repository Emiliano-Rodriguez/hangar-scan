#!/usr/bin/env bash
# Turn the public HTTPS link to the running Hangar Scan app on or off.
#
#   tools/public_link.sh on       start the tunnel and print the public URL
#   tools/public_link.sh off      stop it (the app keeps running locally)
#   tools/public_link.sh status   say whether it is on
#
# Named tunnel (fixed URL): if ~/.cloudflared/config.yml exists (made with
# `cloudflared tunnel login/create/route dns`), its tunnel is used and the URL is
# PUBLIC_URL below. Without it, a Cloudflare quick tunnel is used instead: no
# account, but a new random *.trycloudflare.com URL every time it is turned on.
set -euo pipefail

PORT=${HANGAR_SCAN_PORT:-8150}
CFDIR=${CLOUDFLARED_DIR:-$HOME/.cloudflared}
PUBLIC_URL=${HANGAR_SCAN_PUBLIC_URL:-https://hangarscanner.emiliano-rodriguez.com}
IMAGE=cloudflare/cloudflared:latest
if [ -f "$CFDIR/config.yml" ]; then MODE=named; NAME=lunix-demos-tunnel; else MODE=quick; NAME=hangar-scan-tunnel; fi

quick_url() { docker logs "$NAME" 2>&1 | grep -Eo 'https://[a-z0-9-]+\.trycloudflare\.com' | tail -1 || true; }
url() { [ $MODE = named ] && echo "$PUBLIC_URL" || quick_url; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" = true ]; }

case "${1:-status}" in
  on)
    if running; then echo "already on: $(url)"; exit 0; fi
    curl -fsS "http://localhost:$PORT/api/health" >/dev/null \
      || { echo "app is not answering on :$PORT; start it first (see README)"; exit 1; }
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    if [ $MODE = named ]; then
      docker run -d --name "$NAME" --network host --restart unless-stopped \
        --user "$(id -u):$(id -g)" -e HOME=/cf -v "$CFDIR:/cf/.cloudflared:ro" "$IMAGE" \
        tunnel --no-autoupdate --config /cf/.cloudflared/config.yml run >/dev/null
      for _ in $(seq 30); do docker logs "$NAME" 2>&1 | grep -q "Registered tunnel connection" && break; sleep 1; done
      echo "on: $PUBLIC_URL"
    else
      docker run -d --name "$NAME" --network host --restart unless-stopped "$IMAGE" \
        tunnel --no-autoupdate --url "http://localhost:$PORT" >/dev/null
      for _ in $(seq 30); do u=$(quick_url); [ -n "$u" ] && break; sleep 1; done
      [ -n "${u:-}" ] && echo "on: $u" || { echo "started, but no URL yet: docker logs $NAME"; exit 1; }
    fi ;;
  off)
    docker rm -f "$NAME" >/dev/null 2>&1 && echo off || echo "already off" ;;
  status)
    if running; then echo "on: $(url)"; else echo off; fi ;;
  *) echo "usage: $0 on|off|status"; exit 2 ;;
esac
