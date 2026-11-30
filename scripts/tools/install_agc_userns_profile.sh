#!/usr/bin/env bash
# Explicit administrator opt-in; does not change global AppArmor restrictions.
set -euo pipefail
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
if [[ $EUID != 0 || $# != 1 || ! $1 =~ ^[a-z_][a-z0-9_-]*$ ]] || ! getent group "$1" >/dev/null; then
  printf '%s\n' 'Usage (as root): install_agc_userns_profile.sh <trusted-existing-group>' >&2
  exit 2
fi
command -v apparmor_parser >/dev/null
[[ -x /usr/bin/unshare && -d /etc/apparmor.d ]]
helper=/usr/local/libexec/agc/unshare
profile=/etc/apparmor.d/agc-unshare
install -d -o root -g root -m 0755 /usr/local/libexec/agc
# Grant user namespace creation only to members of the selected group, not all users.
umask 022
cat > "$profile" <<'PROFILE'
abi <abi/4.0>,
include <tunables/global>
profile agc-unshare /usr/local/libexec/agc/unshare flags=(unconfined) {
  userns,
}
PROFILE
apparmor_parser -r "$profile"
install -o root -g "$1" -m 0750 /usr/bin/unshare "$helper"
printf 'Loaded %s for members of %s; verify with worker_isolation.py --probe.\n' "$profile" "$1"
