#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
if [ -f .env ]; then
  echo ".env already exists; refusing to overwrite" >&2
  exit 1
fi
if ! command -v openssl >/dev/null 2>&1; then
  echo "openssl is required" >&2
  exit 1
fi

jwt_secret="$(openssl rand -hex 32)"
turn_secret="$(openssl rand -hex 32)"
av_secret="$(openssl rand -hex 24)"
data_secret="$(openssl rand -hex 24)"

cat > .env <<EOF
SIGNALING_ROBOT_ID=robot
SIGNALING_JWT_SECRET=${jwt_secret}
TURN_STATIC_AUTH_SECRET=${turn_secret}
TURN_HOST=localhost
TURN_REALM=robot.local
TURN_UDP_PORT=3478
TURN_TLS_PORT=5349
TURN_EXTERNAL_IP=127.0.0.1
TURN_MIN_PORT=10000
TURN_MAX_PORT=20000
TURN_CERT=/var/lib/coturn/certs/turn.crt
TURN_KEY=/var/lib/coturn/certs/turn.key
TURN_ALLOW_SELF_SIGNED=1
SIGNALING_ALLOWED_ORIGINS=https://localhost:8443,http://localhost:5173
SIGNALING_DEVICES=[{"device_id":"robot-av","endpoint":"av","secret":"${av_secret}"},{"device_id":"robot-data","endpoint":"data","secret":"${data_secret}"}]
SIGNALING_ADMIN_PAIRING_CODE_FILE=/var/lib/signaling/admin-pairing-code
SIGNALING_WEB_ROOT=/srv/web
EOF
chmod 600 .env
echo "wrote deploy/vps/.env (mode 600)"
