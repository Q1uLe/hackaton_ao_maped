#!/usr/bin/env bash
# Upload the bag of the accepted attempt (and result files) to the local Nextcloud over WebDAV.
# The bag directory is packed into one .tar first (a PUT of unknown size is refused by many servers).
#
#   export NEXTCLOUD_USER=<login>   NEXTCLOUD_PASS=<password or app password>   # or you are asked
#   scripts/upload_bag.sh /data/bags/scored_1 [/data/results/unique_ids.txt ...]
#
# Public upload folder instead of a login (share link https://cloud.../s/<TOKEN>, "File drop" or editable):
#   NEXTCLOUD_SHARE_TOKEN=<TOKEN> scripts/upload_bag.sh /data/bags/scored_1
#
# Environment: NEXTCLOUD_URL (default https://cloud.lab.home.arpa), NEXTCLOUD_DIR (remote folder, default
# "go1-maped"; created if missing), NEXTCLOUD_INSECURE=1 to accept a self-signed certificate.
# Credentials are never written to disk or printed.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

[ $# -ge 1 ] || { sed -n '2,13p' "${BASH_SOURCE[0]}"; exit 1; }
BAG="${1%/}"; shift
[ -d "$BAG" ] || die "$BAG is not a directory (expected a rosbag2 directory with metadata.yaml)"
[ -f "$BAG/metadata.yaml" ] || die "$BAG/metadata.yaml missing: the bag was not closed properly (see README, troubleshooting)"

URL="${NEXTCLOUD_URL:-https://cloud.lab.home.arpa}"
DIR="${NEXTCLOUD_DIR:-go1-maped}"
curl_opts=(--fail --show-error --silent)
[ "${NEXTCLOUD_INSECURE:-0}" = "1" ] && curl_opts+=(--insecure)

if [ -n "${NEXTCLOUD_SHARE_TOKEN:-}" ]; then
    base="$URL/public.php/webdav"
    auth=(-u "${NEXTCLOUD_SHARE_TOKEN}:" -H "X-Requested-With: XMLHttpRequest")
    mkcol=0
else
    USERNAME="${NEXTCLOUD_USER:-}"
    [ -n "$USERNAME" ] || read -r -p "Nextcloud user: " USERNAME
    PASS="${NEXTCLOUD_PASS:-}"
    [ -n "$PASS" ] || { read -r -s -p "Nextcloud password: " PASS; echo; }
    base="$URL/remote.php/dav/files/$USERNAME/$DIR"
    auth=(-u "$USERNAME:$PASS")
    mkcol=1
fi

tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
name="$(basename "$BAG")"
info "packing $BAG"
tar -C "$(dirname "$BAG")" -cf "$tmp/$name.tar" "$name"
( cd "$tmp" && sha256sum "$name.tar" > "$name.tar.sha256" )
ls -lh "$tmp/$name.tar" | awk '{print "  archive size:", $5}'

[ "$mkcol" = 1 ] && curl "${curl_opts[@]}" "${auth[@]}" -X MKCOL "$base/" 2>/dev/null || true

put() {  # put <file>
    info "uploading $(basename "$1")"
    curl "${curl_opts[@]}" "${auth[@]}" -T "$1" "$base/$(basename "$1")"
}
put "$tmp/$name.tar"
put "$tmp/$name.tar.sha256"
for extra in "$@"; do [ -f "$extra" ] && put "$extra" || echo "skip (not a file): $extra"; done
info "done: $base/$name.tar  (sha256: $(cut -d' ' -f1 "$tmp/$name.tar.sha256"))"
