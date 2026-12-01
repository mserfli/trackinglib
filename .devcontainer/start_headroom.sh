#!/usr/bin/env bash

set -e

if curl -fsS --max-time 2 \
    http://127.0.0.1:8787/health >/dev/null 2>&1; then
    echo "Headroom proxy is already running."
    exit 0
fi

echo "Starting Headroom proxy..."

nohup /root/.local/bin/headroom proxy --port 8787 \
    > /tmp/headroom-proxy.log 2>&1 < /dev/null &

for i in {1..30}; do
    if curl -fsS --max-time 2 \
        http://127.0.0.1:8787/health >/dev/null 2>&1; then
        echo "Headroom proxy is ready."
        exit 0
    fi
    sleep 1
done

echo "Headroom proxy failed to start."
cat /tmp/headroom-proxy.log
exit 1
