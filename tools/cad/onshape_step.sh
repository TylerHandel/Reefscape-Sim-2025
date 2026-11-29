#!/usr/bin/env bash
# Export an Onshape assembly as STEP through the translations API (async): onshape_step.sh <did> <wid> <eid> <out.step>
set -euo pipefail
DID=$1; WID=$2; EID=$3; OUT=$4
AUTH="$ONSHAPE_ACCESS_KEY:$ONSHAPE_SECRET_KEY"
API=https://cad.onshape.com/api/v6
R=$(curl -sS -u "$AUTH" -H 'Content-Type: application/json' -H 'Accept: application/json;charset=UTF-8; qs=0.09' \
  -X POST "$API/assemblies/d/$DID/w/$WID/e/$EID/translations" \
  -d '{"formatName":"STEP","storeInDocument":false,"includeExportIds":false,"stepVersionString":"AP242","flattenAssemblies":false,"yAxisIsUp":false}')
TID=$(printf '%s' "$R" | python3 -I -c 'import json,sys; print(json.load(sys.stdin)["id"])')
echo "translation $TID"
for i in $(seq 1 120); do
  sleep 25
  S=$(curl -sS -u "$AUTH" -H 'Accept: application/json;charset=UTF-8; qs=0.09' "$API/translations/$TID")
  ST=$(printf '%s' "$S" | python3 -I -c 'import json,sys; d=json.load(sys.stdin); print(d["requestState"])')
  [ "$ST" = DONE ] && break
  [ "$ST" = FAILED ] && { echo failed; exit 1; }
done
XID=$(printf '%s' "$S" | python3 -I -c 'import json,sys; print(json.load(sys.stdin)["resultExternalDataIds"][0])')
curl -sS -L -u "$AUTH" -o "$OUT" "$API/documents/d/$DID/externaldata/$XID"
echo "wrote $OUT ($(du -h "$OUT" | cut -f1))"
