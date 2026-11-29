#!/bin/bash
# smoke test: structural invariants must hold on every seed, and both
# endpoints must be locatable under the heavy-driver regime.
set -e
cd "$(dirname "$0")"
make >/dev/null
for s in 1 7 42 100 20261130; do
    out=$(./cullcost "$s")
    echo "$out" | grep -q 'check_cull_nested=1'
    echo "$out" | grep -q 'check_texel_grows=1'
    echo "$out" | grep -q 'check_switch_saving_zero_until_group_gone=1'
    echo "$out" | grep -q '^LEFT_ENDPOINT level=5 '
    heavy=$(CULLCOST_DC_NS=1000 CULLCOST_Q_NS=1 CULLCOST_TRI_NS=1 \
            CULLCOST_TRIS_PER_OBJ=8 ./cullcost "$s")
    echo "$heavy" | grep -q '^RIGHT_ENDPOINT '
    echo "$heavy" | grep -q 'steps with measured net loss = [2-9]'
    echo "seed $s ok"
done
echo "smoke_ok=1"
