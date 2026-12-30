#!/bin/bash
set -euo pipefail

name=sm8750-themojoman-personal
release=7.3.6-$name
bundle=$(dirname "$(realpath "$0")")
if [[ -d "$bundle/$name" ]]; then
    bundle="$bundle/$name"
fi
modules="/lib/modules/$release"
efi="/boot/$release.efi"
fallback=/boot/7.3.6-b10.efi

if (( EUID != 0 )); then
    echo "Run sudo $0" >&2
    exit 1
fi
if [[ ! -s "$fallback" ]]; then
    echo "Missing fallback $fallback" >&2
    exit 1
fi
exec 9< /boot
flock -x 9
if [[ -e "$efi" || -L "$efi" || -e "$modules" || -L "$modules" ]]; then
    echo "Already present: $efi or $modules" >&2
    exit 1
fi

cd "$bundle"
sha256sum --check SHA256SUMS
stage=$(mktemp -d "/lib/modules/.$name.XXXXXX")
image=
cleanup() {
    if [[ -n "$image" ]]; then
        rm -f -- "$image"
    fi
    rm -rf -- "$stage"
}
trap cleanup EXIT
tar -xzf modules.tar.gz --no-same-owner -C "$stage"
gpu="$stage/$release/kernel/drivers/clk/qcom/gpucc-sm8750.ko"
if [[ ! -f "$gpu" || $(modinfo -F vermagic "$gpu") != "$release "* ]]; then
    echo "Missing or incompatible SM8750 GPU clock module" >&2
    exit 1
fi
image=$(mktemp "/boot/.$name.XXXXXX")
install -m 644 "$release.efi" "$image"
touch "$stage/$release/.$name-installed"
mv -T "$stage/$release" "$modules"
if ! depmod -a "$release" || ! mv -T "$image" "$efi"; then
    rm -rf -- "$modules"
    exit 1
fi
echo "Installed $release. Select $release.efi in rEFInd after reboot."
echo "Fallback: $fallback"
