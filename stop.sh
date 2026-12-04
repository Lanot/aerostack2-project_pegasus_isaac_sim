#!/usr/bin/env bash
# Copyright {YEAR} {COMPANY}
# {LICENSE}
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/stop.bash" "$@"
