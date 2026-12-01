#!/usr/bin/env bash
# Dedicated phone-screen profile. Keep the production standard-armor defaults.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec "$root/start_daheng_vision.sh" --detector traditional "$@" --profile phone --armor-size small
