#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
pad="$(mktemp --suffix=.sdf)"
trap 'rm -f "$pad"' EXIT
python3 "$root/simulation/pad.py" "$@" > "$pad"
reply="$(gz service -s /world/default/create --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 5000 --req "sdf_filename: \"$pad\"")"
echo "$reply"
grep -q 'data: true' <<< "$reply"
