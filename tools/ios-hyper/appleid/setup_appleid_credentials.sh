#!/usr/bin/env bash
# setup_appleid_credentials.sh
# Run on YOUR build machine (Linux / WSL) to configure personal Apple ID credentials
# into ios-hyper.conf (ignored by Git) so your build includes your own credentials.
#
# Usage:
#   bash tools/ios-hyper/appleid/setup_appleid_credentials.sh \
#     --enrollment /path/to/enrollment.snapshot \
#     [--apns-p12 /path/to/apns_identity.p12]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
CONF_FILE="$REPO_ROOT/ios-hyper.conf"
ENROLLMENT=""
APNS_P12=""

while [ $# -gt 0 ]; do
  case "$1" in
    --enrollment) ENROLLMENT="${2:-}"; shift 2 ;;
    --apns-p12) APNS_P12="${2:-}"; shift 2 ;;
    -h|--help)
      echo "Usage: $0 --enrollment <enrollment.snapshot> [--apns-p12 <apns_identity.p12>]"
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

if [ -z "$ENROLLMENT" ] && [ -z "$APNS_P12" ]; then
  echo "ERROR: provide at least --enrollment or --apns-p12." >&2
  exit 2
fi

CRED_DIR="$HOME/.config/hakios/appleid"
mkdir -p "$CRED_DIR"
chmod 700 "$CRED_DIR"

set_conf_kv() {
  local key="$1" val="$2"
  touch "$CONF_FILE"
  if grep -qE "^${key}=" "$CONF_FILE"; then
    sed -i.bak "s|^${key}=.*|${key}=${val}|" "$CONF_FILE"
    rm -f "${CONF_FILE}.bak"
  else
    printf '%s=%s\n' "$key" "$val" >> "$CONF_FILE"
  fi
}

if [ -n "$ENROLLMENT" ]; then
  [ -f "$ENROLLMENT" ] || { echo "ERROR: file not found: $ENROLLMENT" >&2; exit 1; }
  SZ=$(wc -c < "$ENROLLMENT")
  [ "$SZ" -gt 64 ] || { echo "ERROR: $ENROLLMENT looks too small ($SZ bytes)" >&2; exit 1; }
  cp -f "$ENROLLMENT" "$CRED_DIR/enrollment.snapshot"
  chmod 600 "$CRED_DIR/enrollment.snapshot"
  set_conf_kv "ENROLLMENT_SNAPSHOT" "$CRED_DIR/enrollment.snapshot"
  echo "OK: configured ENROLLMENT_SNAPSHOT=$CRED_DIR/enrollment.snapshot ($SZ bytes)"
fi

if [ -n "$APNS_P12" ]; then
  [ -f "$APNS_P12" ] || { echo "ERROR: file not found: $APNS_P12" >&2; exit 1; }
  if command -v openssl >/dev/null 2>&1; then
    openssl pkcs12 -in "$APNS_P12" -nokeys -passin pass: >/dev/null 2>&1 || {
      echo "WARNING: could not verify $APNS_P12 with empty passphrase (may have a custom passphrase)." >&2
    }
  fi
  cp -f "$APNS_P12" "$CRED_DIR/apns_identity.p12"
  chmod 600 "$CRED_DIR/apns_identity.p12"
  set_conf_kv "APNS_P12" "$CRED_DIR/apns_identity.p12"
  echo "OK: configured APNS_P12=$CRED_DIR/apns_identity.p12 ($(wc -c < "$CRED_DIR/apns_identity.p12") bytes)"
fi

echo ""
echo "Updated $CONF_FILE (personal config, never committed to Git)."
echo "Next steps to apply into your iOS boot image:"
echo "  cd $REPO_ROOT"
echo "  ONLY=small ./ios-hyper-build.sh && ONLY=boot ./ios-hyper-build.sh"
echo "Then flash build/ios-hyper/out/boot_b-avb.img to boot_b."
