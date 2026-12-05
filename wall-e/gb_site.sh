# Site-local paths and network settings for Wall-E (source this file).
# Live values come from config.local.env / /etc/wally/local.env / $WALLY_CONFIG.
# Public defaults are placeholders. When this is sourced on the robot as the
# service user, WALLY_HOST_HOME defaults to $HOME so host paths keep working
# even before a config file is installed.

# Resolve the directory of this script when possible.
if [ -n "${BASH_SOURCE[0]:-}" ]; then
  _GB_SITE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd)"
else
  _GB_SITE_DIR="$(cd "$(dirname "$0")" 2>/dev/null && pwd)"
fi

_gb_site_load() {
  _gb_f="$1"
  if [ -f "$_gb_f" ]; then
    # shellcheck disable=SC1090
    set -a
    . "$_gb_f"
    set +a
  fi
}

[ -n "${WALLY_CONFIG:-}" ] && _gb_site_load "$WALLY_CONFIG"
_gb_site_load "${_GB_SITE_DIR}/config.local.env"
_gb_site_load "${_GB_SITE_DIR}/.env.local"
_gb_site_load "${WALLY_HOST_HOME:-${HOME:-}}/grokbot/config.local.env"
_gb_site_load /etc/wally/local.env

: "${WALLY_HOST_HOME:=${HOME:-/home/wally}}"
: "${WALLY_CONT_HOME:=/home/user}"
: "${WALLY_CONT_USER:=user}"
: "${WALLY_GROKBOT:=${WALLY_HOST_HOME}/grokbot}"
: "${WALLY_SHARED_HOST:=${WALLY_HOST_HOME}/docker/tmp}"
: "${WALLY_SHARED_CONTAINER:=${WALLY_CONT_HOME}/shared}"
: "${STREAM_BIND:=localhost}"
: "${INTERCOM_ALLOW:=localhost}"
: "${INTERCOM_BIND:=}"
: "${WEB_HOST:=localhost}"
: "${STOCK_MJPEG_URL:=http://localhost:8080/stream?topic=/ascamera/camera_publisher/rgb0/image}"
: "${ROSBRIDGE_URL:=ws://localhost:9090}"

export WALLY_HOST_HOME WALLY_CONT_HOME WALLY_CONT_USER WALLY_GROKBOT \
  WALLY_SHARED_HOST WALLY_SHARED_CONTAINER STREAM_BIND INTERCOM_ALLOW \
  INTERCOM_BIND WEB_HOST STOCK_MJPEG_URL ROSBRIDGE_URL
unset _GB_SITE_DIR _gb_f
