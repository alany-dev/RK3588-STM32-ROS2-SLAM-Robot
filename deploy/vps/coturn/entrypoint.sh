#!/bin/sh
set -eu

TEMPLATE=/etc/coturn/turnserver.conf.template
OUT=/tmp/turnserver.conf
CERT="${TURN_CERT:-/var/lib/coturn/certs/turn.crt}"
KEY="${TURN_KEY:-/var/lib/coturn/certs/turn.key}"

if [ ! -f "$CERT" ] || [ ! -f "$KEY" ]; then
  if [ "${TURN_ALLOW_SELF_SIGNED:-0}" = "1" ]; then
    mkdir -p "$(dirname "$CERT")" "$(dirname "$KEY")"
    openssl req -x509 -newkey rsa:2048 -nodes -days 365 \
      -subj "/CN=${TURN_REALM:-robot.local}" \
      -keyout "$KEY" -out "$CERT" >/dev/null 2>&1
    chmod 600 "$KEY"
  else
    echo "TURN certificate missing: $CERT / $KEY" >&2
    exit 1
  fi
fi

sed \
  -e "s|__TURN_UDP_PORT__|${TURN_UDP_PORT:-3478}|g" \
  -e "s|__TURN_TLS_PORT__|${TURN_TLS_PORT:-5349}|g" \
  -e "s|__TURN_EXTERNAL_IP__|${TURN_EXTERNAL_IP:-127.0.0.1}|g" \
  -e "s|__TURN_REALM__|${TURN_REALM:-robot.local}|g" \
  -e "s|__TURN_STATIC_AUTH_SECRET__|${TURN_STATIC_AUTH_SECRET:?TURN_STATIC_AUTH_SECRET is required}|g" \
  -e "s|__TURN_MIN_PORT__|${TURN_MIN_PORT:-10000}|g" \
  -e "s|__TURN_MAX_PORT__|${TURN_MAX_PORT:-20000}|g" \
  -e "s|__TURN_CERT__|${CERT}|g" \
  -e "s|__TURN_KEY__|${KEY}|g" \
  "$TEMPLATE" > "$OUT"

exec turnserver -c "$OUT" --log-file=stdout --no-cli
