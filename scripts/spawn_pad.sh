#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
# EntityFactory queues work. A filename must remain readable after the reply.
# Pass the complete SDF in the protobuf string instead.
pad="$(python3 "$root/simulation/pad.py" "$@" | python3 -c 'import json,sys; print(json.dumps(sys.stdin.read()))')"
reply="$(gz service -s /world/default/create --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 5000 --req "sdf: $pad")"
echo "$reply"
grep -q 'data: true' <<< "$reply"
for attempt in {1..10}; do
    models="$(gz model --list 2>&1 || true)"
    if grep -qw padlock_tag <<< "$models"; then
        echo "$models"
        exit 0
    fi
    sleep 0.3
done
echo "Gazebo accepted the request but padlock_tag is missing: $models" >&2
exit 1
