#!/bin/bash
# 2910 regression: prints one line per scene
cd "$(dirname "$0")/.."
ROBOT=${ROBOT:-2910}
fails=""
for a in 0 30 60 90 120 150 180 -45 -90 -135; do r=$(ROBOT=$ROBOT ANGLE=$a SCENE=intake SECONDS=4 cargo run --release -q -p sim --example scene 2>&1 | grep -E "^t " | tail -1 | grep -c "holding (true"); [ "$r" = 1 ] || fails="$fails $a"; done
echo "intake fails:$fails"
for l in 1 2 3 4; do echo -n "L$l: "; ROBOT=$ROBOT NOALGAE=1 SCENE=score$l SECONDS=8 cargo run --release -q -p sim --example scene 2>&1 | grep -E "final|^error" | cut -c1-60; done
for sc in station algaehigh groundalgae net processor; do echo -n "$sc: "; ROBOT=$ROBOT SCENE=$sc SECONDS=9 cargo run --release -q -p sim --example scene 2>&1 | grep -E "^t |final|^error" | tail -2 | sed 's/.*holding/holding/' | cut -c1-80 | tr '\n' ' '; echo; done
