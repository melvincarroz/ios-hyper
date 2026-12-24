#!/usr/bin/env bash
# export_appleid_creds_mac.sh
# Run on YOUR OWN Mac (Apple-silicon or Hackintosh) to export personal Apple ID / App Store credentials:
#   1. enrollment.snapshot  (FairPlay decryption enrollment for App Store downloads)
#   2. apns_identity.p12    (Standalone APNs push identity for system Apple ID sign-in)
#
# Usage:
#   bash export_appleid_creds_mac.sh [--out-dir "$HOME/.config/hakios/appleid"] [--skip-apns] [--skip-enrollment]
set -euo pipefail

OUT_DIR="${HOME}/.config/hakios/appleid"
SKIP_APNS=0
SKIP_ENROLLMENT=0
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"

while [ $# -gt 0 ]; do
  case "$1" in
    --out-dir) OUT_DIR="${2:-}"; shift 2 ;;
    --skip-apns) SKIP_APNS=1; shift ;;
    --skip-enrollment) SKIP_ENROLLMENT=1; shift ;;
    -h|--help)
      echo "Usage: $0 [--out-dir DIR] [--skip-apns] [--skip-enrollment]"
      exit 0
      ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

if [ "$(uname -s)" != "Darwin" ]; then
  echo "ERROR: This script must run on macOS (your own Mac or Hackintosh)." >&2
  exit 1
fi

mkdir -p "$OUT_DIR"
chmod 700 "$OUT_DIR"

echo "=== 1. Checking macOS prerequisites ==="
for tool in clang openssl git go; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "WARNING: '$tool' not found on PATH (may be needed if building unfairplay)." >&2
  fi
done
if command -v csrutil >/dev/null 2>&1; then
  echo "SIP status: $(csrutil status 2>&1 || true)"
fi

if [ "$SKIP_ENROLLMENT" -eq 0 ]; then
  echo ""
  echo "=== 2. Exporting enrollment.snapshot (for App Store downloads) ==="
  UFP_BIN=""
  if command -v unfairplay >/dev/null 2>&1; then
    UFP_BIN="$(command -v unfairplay)"
  elif [ -x "/tmp/unfairplay-build/unfairplay" ]; then
    UFP_BIN="/tmp/unfairplay-build/unfairplay"
  else
    echo "Building unfairplay from https://github.com/DrWhax/unfairplay ..."
    rm -rf /tmp/unfairplay-build
    git clone --depth 1 https://github.com/DrWhax/unfairplay /tmp/unfairplay-build
    (cd /tmp/unfairplay-build && go build -o unfairplay .)
    UFP_BIN="/tmp/unfairplay-build/unfairplay"
  fi
  echo "Running: sudo $UFP_BIN export-enrollment --output $OUT_DIR/enrollment.snapshot"
  echo "(Note: you must be signed into App Store / Apple ID on this Mac first.)"
  sudo "$UFP_BIN" export-enrollment --output "$OUT_DIR/enrollment.snapshot"
  sudo chown "$(id -u):$(id -g)" "$OUT_DIR/enrollment.snapshot"
  chmod 600 "$OUT_DIR/enrollment.snapshot"
  echo "OK: saved $OUT_DIR/enrollment.snapshot ($(wc -c < "$OUT_DIR/enrollment.snapshot") bytes)"
fi

if [ "$SKIP_APNS" -eq 0 ]; then
  echo ""
  echo "=== 3. Minting standalone apns_identity.p12 (for system Apple ID & APNs) ==="
  MINT_SCRIPT=""
  for cand in \
    "$REPO_ROOT/../hackintosh-kit/apns/mint_macos_apns_identity.sh" \
    "$REPO_ROOT/hackintosh-kit/apns/mint_macos_apns_identity.sh"; do
    if [ -x "$cand" ] || [ -f "$cand" ]; then
      MINT_SCRIPT="$cand"
      break
    fi
  done
  if [ -z "$MINT_SCRIPT" ]; then
    echo "ERROR: mint_macos_apns_identity.sh not found beside repository." >&2
    echo "If you already exported apns_identity.p12, copy it to $OUT_DIR/apns_identity.p12 (chmod 600)." >&2
    exit 1
  fi
  bash "$MINT_SCRIPT" --out-dir "$OUT_DIR"
  chmod 600 "$OUT_DIR/apns_identity.p12"
  echo "OK: saved $OUT_DIR/apns_identity.p12 ($(wc -c < "$OUT_DIR/apns_identity.p12") bytes)"
fi

echo ""
echo "=== DONE ==="
echo "Your personal credentials are stored safely in: $OUT_DIR"
ls -la "$OUT_DIR"
echo ""
echo "SECURITY WARNING: NEVER share or commit enrollment.snapshot or apns_identity.p12!"
echo "Copy them to your build machine and run: tools/ios-hyper/appleid/setup_appleid_credentials.sh"
