#!/usr/bin/env bash
set -euo pipefail
docker build --network=host -t bunker-aubo:melodic -f "$(dirname "$0")/Dockerfile" "$(dirname "$0")/.."
