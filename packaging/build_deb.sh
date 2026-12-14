#!/bin/sh
# Usage: packaging/build_deb.sh <daemon binary> <arm64|amd64> [output dir]
set -eu
here=$(dirname "$0"); bin=$1; arch=$2; out=${3:-.}
root=$(mktemp -d); trap 'rm -rf "$root"' EXIT
chmod 755 "$root"
install -Dm755 "$bin" "$root/usr/bin/ntn_hitl"
install -Dm644 "$here/ntn-hitl.service" "$root/lib/systemd/system/ntn-hitl.service"
mkdir -p "$root/etc" "$root/DEBIAN"
echo 'NTN_ARGS=--fc /dev/ttyACM0 --cells 2 --log-dir /var/lib/ntn-hitl' > "$root/etc/ntn-hitl.env"
echo /etc/ntn-hitl.env > "$root/DEBIAN/conffiles"
printf 'Package: ntn-hitl\nVersion: 0.4.0\nArchitecture: %s\nMaintainer: Raghavendra Pratap Singh\nDescription: PRIME NTN HITL edge daemon (proprietary)\n' "$arch" > "$root/DEBIAN/control"
dpkg-deb --root-owner-group --build "$root" "$out/ntn-hitl_0.4.0_$arch.deb"
