#!/usr/bin/env bash
# Match the runtime fingerprint's canonical installed binary package/version list.
set -euo pipefail
export LC_ALL=C
dpkg-query -W -f='${db:Status-Status}\t${binary:Package}=${Version}\n' \
    | awk -F '\t' '$1 == "installed" {print $2}' \
    | sort
