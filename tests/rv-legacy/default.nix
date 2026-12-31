# SPDX-License-Identifier: MIT
{
  pkgs ? import (builtins.getFlake "nixpkgs") { system = "x86_64-linux"; },
  deviceId ? "0x4150",
  machine ? "pc",
  vramMb ? null,
  timeoutSeconds ? 180,
}:
let
  inherit (pkgs) lib;
  chipsets = map (l: builtins.match "CHIPSET\\((0x[0-9A-Fa-f]+), *[A-Z0-9_]+, *([A-Z0-9]+)\\)" l) (
    lib.splitString "\n" (builtins.readFile ../../hw/display/rv350/r300-pci-ids.h)
  );
  matches = lib.filter (c: c != null && lib.toLower (builtins.elemAt c 0) == lib.toLower deviceId) chipsets;
  family = builtins.elemAt (builtins.head matches) 1;
  pciId = "0x1002:0x" + lib.toUpper (lib.removePrefix "0x" (lib.toLower deviceId));
  vramArg = lib.optionalString (vramMb != null) ",vram-mb=${toString vramMb}";
  src = builtins.path {
    path = ../..;
    name = "qemu-rv-legacy-src";
    filter = p: t: !(builtins.elem (baseNameOf p) [ ".git" ".worktrees" ]);
  };
  upstream = pkgs.fetchurl {
    url = "https://download.qemu.org/qemu-10.2.0.tar.xz";
    hash = "sha256-njCtG4ufe0RjABWC0aspfznPzOpdCFQMDKbWZyeFiDo=";
  };
  subprojects = pkgs.runCommand "qemu-subprojects" { } ''
    mkdir unpacked
    tar -C unpacked -xf ${upstream} --strip-components=1 qemu-10.2.0/subprojects
    cp -r unpacked/subprojects $out
  '';
  qemu = (pkgs.qemu_kvm.override { hostCpuTargets = [ "x86_64-softmmu" ]; }).overrideAttrs (old: {
    pname = "qemu-rv-legacy";
    version = "10.2.0";
    inherit src;
    patches = [ ];
    postPatch = (old.postPatch or "") + ''
      chmod -R u+w subprojects
      cp -rn ${subprojects}/. subprojects/
    '';
    doCheck = false;
    doInstallCheck = false;
  });
  kernel = pkgs.linux;
  modDir = "${kernel.modules}/lib/modules/${kernel.modDirVersion}";
  busybox = pkgs.pkgsStatic.busybox;
  cs = pkgs.pkgsStatic.stdenv.mkDerivation {
    name = "rv-legacy-cs";
    src = ./cs.c;
    dontUnpack = true;
    buildPhase = ''
      $CC -O2 -Wall -Wextra -Werror -I${pkgs.linuxHeaders}/include -o rvcs $src
    '';
    installPhase = ''
      install -Dm755 rvcs $out/bin/rvcs
    '';
  };
  initrd = pkgs.runCommand "rv-legacy-radeon-initrd.cpio.gz" {
    nativeBuildInputs = [ pkgs.kmod pkgs.xz pkgs.zstd pkgs.cpio ];
  } ''
    mkdir -p root/bin root/dev root/proc root/sys root/lib/modules root/lib/firmware/radeon
    cp ${busybox}/bin/busybox root/bin/busybox
    cp ${cs}/bin/rvcs root/bin/rvcs
    for applet in sh mount insmod dmesg poweroff cat; do ln -s busybox root/bin/$applet; done
    mkdir -p tree/lib/modules
    ln -s ${modDir} tree/lib/modules/${kernel.modDirVersion}
    i=0
    modprobe -d tree -S ${kernel.modDirVersion} --show-depends radeon | while read -r kind path rest; do
      [ "$kind" = insmod ] || continue
      i=$((i + 1))
      name=$(printf '%03d-%s' "$i" "$(basename "$path" | sed 's/\.ko.*//')")
      case "$path" in
        *.ko.xz) xz -dc "$path" > root/lib/modules/$name.ko ;;
        *.ko.zst) zstd -dc "$path" > root/lib/modules/$name.ko ;;
        *.ko) cp "$path" root/lib/modules/$name.ko ;;
      esac
    done
    cp ${pkgs.linux-firmware}/lib/firmware/radeon/R300_cp.bin* ${pkgs.linux-firmware}/lib/firmware/radeon/R520_cp.bin* root/lib/firmware/radeon/
    cp ${./init.sh} root/init
    chmod +x root/init
    (cd root && find . | sort | cpio -o -H newc --reproducible) | gzip -9n > $out
  '';
in
pkgs.runCommand "rv-legacy-radeon-${deviceId}" {
  requiredSystemFeatures = [ "kvm" ];
  nativeBuildInputs = [ qemu pkgs.coreutils pkgs.gnugrep ];
} ''
  mkdir $out
  status=0
  fail() {
    echo "rv-legacy radeon FAILED: $1" >&2
    cat $out/console.log $out/qemu.log >&2
    exit 1
  }
  timeout ${toString timeoutSeconds} qemu-system-x86_64 -machine ${machine} -accel kvm -cpu host -smp 2 -m 1024 \
    -nodefaults -display none -no-reboot \
    -kernel ${kernel}/bzImage -initrd ${initrd} \
    -append "console=ttyS0 rdinit=/init panic=-1 loglevel=7 drm.debug=0 rvcs=${family}" \
    -device rv-legacy,addr=05.0,device-id=${deviceId}${vramArg} \
    -d guest_errors -D $out/qemu.log \
    -serial file:$out/console.log || status=$?
  echo $status > $out/qemu-exit
  [ "$status" = 0 ] || fail "qemu exited with $status"
  grep -qF '[drm] initializing kernel modesetting (${family} ${pciId} ' $out/console.log ||
    fail "radeon did not detect ${family} ${pciId}"
  grep -q 'ring test succeeded' $out/console.log || fail "ring test did not succeed"
  grep -q 'ib test succeeded' $out/console.log || fail "IB test did not succeed"
  ! grep -q 'Disabling GPU acceleration' $out/console.log || fail "acceleration was disabled"
  grep -q 'rv-legacy cs: PASS' $out/console.log || fail "the CS did not render the expected pixels"
  grep -q 'rv-legacy cs: exit 0' $out/console.log || fail "the CS program failed"
  ! grep -q 'GPU lockup' $out/console.log || fail "radeon detected a GPU lockup"
  [ ! -s $out/qemu.log ] || fail "the model reported guest errors"
''
