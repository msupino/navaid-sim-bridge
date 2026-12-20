#!/usr/bin/env bash
# Builds plugin.c against a stand-in X-Plane (stub SDK headers here, host.c)
# and checks the HTTP pose + instructor control end to end. No SDK needed.
set -euo pipefail
cd "$(dirname "$0")"
B=$(mktemp -d)
python3 ../../tools/gen_c_schema.py --schema ../../schema.json --output "$B/schema.h" >/dev/null
gcc -std=c11 -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -I. -I"$B" -o "$B/host" host.c -lpthread -lm
"$B/host" "$B"
