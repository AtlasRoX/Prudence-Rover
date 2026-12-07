#!/usr/bin/env bash
# Sign AI model files for the supervisor: ECDSA P-256 over SHA-256, written
# next to each file as FILE.sig (DER). The supervisor checks it with qcrypto
# against qnx/keys/model_sign_pub.pem, which is compiled into it.
#
# Usage: scripts/model_sign.sh PRIVATE_KEY FILE.pmdl...
#
# The private key never goes in the repository. Make a new pair with:
#   openssl ecparam -name prime256v1 -genkey -noout -out ~/.prudence/model_sign.key
#   openssl ec -in ~/.prudence/model_sign.key -pubout -out qnx/keys/model_sign_pub.pem
# (then rebuild the supervisor).
set -euo pipefail
[ $# -ge 2 ] || { echo "usage: $0 PRIVATE_KEY FILE.pmdl..." >&2; exit 2; }
key=$1; shift
[ -r "$key" ] || { echo "$0: cannot read the signing key $key" >&2; exit 1; }
for f in "$@"; do
    openssl dgst -sha256 -sign "$key" -out "$f.sig" "$f"
    echo "signed $f -> $f.sig"
done
