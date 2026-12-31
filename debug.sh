#!/usr/bin/env bash
set -e
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
source "$here/../../devel/setup.bash"
exec "$here/../../devel/lib/epygo_debug/epygo_debug" "$@"
