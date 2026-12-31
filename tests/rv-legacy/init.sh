#!/bin/sh
# SPDX-License-Identifier: MIT
mount -t proc proc /proc
mount -t sysfs sys /sys
mount -t devtmpfs dev /dev
for module in /lib/modules/*.ko; do
  insmod "$module"
done
echo "rv-legacy: modules loaded"
for arg in $(cat /proc/cmdline); do
  case "$arg" in
    rvcs=*)
      /bin/rvcs "${arg#rvcs=}"
      echo "rv-legacy cs: exit $?"
      ;;
  esac
done
poweroff -f
