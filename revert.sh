#!/bin/bash
set -euo pipefail

name=sm8750-themojoman-personal
release=7.3.6-$name
modules="/lib/modules/$release"
efi="/boot/$release.efi"
fallback=/boot/7.3.6-b10.efi

if (( EUID != 0 )); then
    echo "Run sudo $0" >&2
    exit 1
fi
if [[ $(uname -r) == "$release" ]]; then
    echo "Reboot into 7.3.6-b10.efi before reverting $name." >&2
    exit 1
fi
exec 9< /boot
flock -x 9
if [[ ! -e "$modules" && ! -e "$efi" ]]; then
    echo "$name is already absent."
    exit 0
fi
if [[ ! -f "$modules/.$name-installed" || -L "$modules" ]]; then
    echo "Missing installation marker in $modules" >&2
    exit 1
fi
if [[ ! -s "$fallback" ]]; then
    echo "Missing fallback $fallback" >&2
    exit 1
fi
rm -f -- "$efi"
rm -rf -- "$modules"
echo "Removed $name. Boot entry: $fallback"
