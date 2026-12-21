#!/usr/bin/env bash
set -euo pipefail

BASE_URL="${BASE_URL:-https://localhost:8443}"
curl -ksS "$BASE_URL/healthz"
echo
curl -ksS -o /dev/null -w 'index status: %{http_code}\n' "$BASE_URL/"
curl -ksS -o /dev/null -w 'style status: %{http_code}\n' "$BASE_URL/style.css"
