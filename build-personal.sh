#!/bin/bash
# Build the rEFInd image and matching modules from the local Erhai tree.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
name=sm8750-themojoman-personal
export ARCH=arm64 LOCALVERSION=
if [[ $(uname -m) != aarch64 ]]; then
    export CROSS_COMPILE=${CROSS_COMPILE:-aarch64-linux-gnu-}
fi
if [[ -e "$name" ]]; then
    echo "Move the existing $name bundle before rebuilding." >&2
    exit 1
fi
if [[ ! -f .config ]]; then
    make erhai_defconfig
    scripts/kconfig/merge_config.sh .config kernel-build-files/extra.config
fi
scripts/config --set-str LOCALVERSION "-$name" --disable LOCALVERSION_AUTO
make olddefconfig
make -j"${JOBS:-$(nproc)}" Image.gz qcom/erhai.dtb modules
release=$(make -s kernelrelease)
[[ "$release" == "7.3.6-$name" ]] || { echo "Unexpected release $release" >&2; exit 1; }

work=$(mktemp -d "$PWD/.$name.XXXXXX")
trap 'rm -rf -- "$work"' EXIT
mkdir "$work/$name"
make -j"${JOBS:-$(nproc)}" modules_install INSTALL_MOD_PATH="$work" INSTALL_MOD_STRIP=1
modules="$work/lib/modules/$release"
rm -f "$modules/build" "$modules/source"
if [[ -n ${LOOPBACK_SRC:-} ]]; then
    mkdir "$work/loopback"
    cp "$LOOPBACK_SRC"/{Kbuild,v4l2loopback.c,v4l2loopback.h,v4l2loopback_formats.h} "$work/loopback/"
    make M="$work/loopback" modules
    install -Dm644 "$work/loopback/v4l2loopback.ko" "$modules/extra/v4l2loopback.ko"
    "${CROSS_COMPILE:-}strip" --strip-debug "$modules/extra/v4l2loopback.ko"
fi
depmod -b "$work" "$release"
tar -czf "$work/$name/modules.tar.gz" -C "$work/lib/modules" "$release"
TMPDIR="$work" ukify build --efi-arch aa64 --uname "$release" \
    --linux arch/arm64/boot/Image.gz --devicetree arch/arm64/boot/dts/qcom/erhai.dtb \
    --cmdline "root=PARTLABEL=linux rootwait rw rootfstype=ext4 fw_devlink=off console=tty0 loglevel=4 clk_ignore_unused pd_ignore_unused panic=30 usbcore.autosuspend=-1 log_buf_len=8M" \
    --output "$work/$name/$release.efi"
install -m755 install.sh revert.sh "$work/$name/"
cd "$work/$name"
sha256sum "$release.efi" modules.tar.gz > SHA256SUMS
cd ../..
mv -T "$work/$name" "$name"
echo "Ready: $PWD/$name/install.sh"
