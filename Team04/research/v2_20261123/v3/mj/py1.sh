#!/bin/bash
# One extra short python at a time while other jobs run (user rule: <= 22 python with this session; V2_LOG 40).
# Usage: bash research/v2_20261123/v3/mj/py1.sh CMD ARGS...   (waits for the lock, then for a free slot)
exec 9>"$(dirname "$0")/.py1.lock"
flock 9
while [ "$(pgrep -c -u "$USER" python)" -gt 21 ]; do sleep 15; done
"$@"
