#!/bin/bash
# Set up MainsailOS (or any Raspberry Pi OS) on the P3's CM3 for flashing the MCU with p3-mcu.
#   sudo ./install.sh            then reboot once
#   sudo ./install.sh --uninstall   remove the plugin again (keeps the firmware backups in /var/lib/p3-mcu,
#                                   printer.cfg and the boot configuration)
# Idempotent: running it again changes nothing that is already in place.
set -euo pipefail
cd "$(dirname "$0")"
[ "$(id -u)" = 0 ] || { echo "run as root (sudo)" >&2; exit 1; }
KUSER=${SUDO_USER:-pi}; [ "$KUSER" = root ] && KUSER=pi
KLIPPER=${KLIPPER_PATH:-$(getent passwd "$KUSER" | cut -d: -f6)/klipper}

if [ "${1:-}" = --uninstall ]; then
    echo "== services off and removed"
    for u in p3-screen.service p3-klipper-fw.path p3-klipper-fw.service; do
        systemctl disable --now "$u" 2>/dev/null || true
        rm -f "/etc/systemd/system/$u"
    done
    systemctl daemon-reload
    echo "== host module links removed from $KLIPPER (and from its .git/info/exclude)"
    plugin=$(cat /usr/local/share/p3/plugin-path 2>/dev/null || realpath ..)
    for l in "$KLIPPER"/klippy/extras/*.py; do
        [ -L "$l" ] || continue
        case $(readlink "$l") in "$plugin"/*|/home/*/klipper-p3/*) ;; *) continue ;; esac
        n=klippy/extras/${l##*/}
        rm -f "$l"
        sed -i "\#^$n\$#d" "$KLIPPER/.git/info/exclude" 2>/dev/null || true
        echo "   $n"
    done
    echo "== tools, data and rules removed"
    rm -f /usr/local/bin/p3-mcu /usr/local/bin/p3-klipper-fw /usr/local/bin/p3-screen
    rm -rf /usr/local/share/p3
    rm -f /etc/polkit-1/rules.d/50-p3-screen-networkmanager.rules /etc/sudoers.d/p3-screen
    systemctl unmask --runtime klipper 2>/dev/null || true
    echo
    echo "Removed. Kept: firmware backups in /var/lib/p3-mcu, printer.cfg (its p3_* sections now stop Klipper"
    echo "until they are removed), the boot configuration and the firmware build tree ~/klipper-p3."
    exit 0
fi

BOOT=/boot/firmware; [ -f $BOOT/config.txt ] || BOOT=/boot
CFG=$BOOT/config.txt; CMD=$BOOT/cmdline.txt
[ -f "$CFG" ] && [ -f "$CMD" ] || { echo "no config.txt/cmdline.txt in /boot/firmware or /boot" >&2; exit 1; }
changed=0

echo "== packages"
pk=(stm32flash psmisc git make gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi)
if command -v pinctrl >/dev/null || command -v raspi-gpio >/dev/null; then :
elif apt-cache show raspi-utils >/dev/null 2>&1; then pk+=(raspi-utils)
else pk+=(raspi-gpio); fi
apt-get install -y "${pk[@]}"

echo "== p3-mcu, p3-klipper-fw -> /usr/local/bin; Klipper patches -> /usr/local/share/p3/klipper-patches"
install -m 0755 p3-mcu /usr/local/bin/p3-mcu
install -m 0755 p3-klipper-fw /usr/local/bin/p3-klipper-fw
install -d /usr/local/share/p3/klipper-patches
rm -f /usr/local/share/p3/klipper-patches/*.patch
install -m 0644 klipper-patches/*.patch /usr/local/share/p3/klipper-patches/
echo "== RAM stub for the first MCU backup (romstub/ -> /usr/local/share/p3/romstub.bin)"
tmpd=$(mktemp -d)
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -Os -nostdlib -ffreestanding -Wl,-T,romstub/romstub.ld \
    romstub/romstub.c -o "$tmpd/romstub.elf"
arm-none-eabi-objcopy -O binary "$tmpd/romstub.elf" "$tmpd/romstub.bin"
install -m 0644 "$tmpd/romstub.bin" /usr/local/share/p3/romstub.bin
rm -rf "$tmpd"
echo "== host modules: symlinks from this repository into the host Klipper (hidden from its git)"
realpath .. > /usr/local/share/p3/plugin-path
p3-klipper-fw link
echo "== systemd units (installed, not enabled)"
install -m 0644 p3-klipper-fw.service p3-klipper-fw.path /etc/systemd/system/
echo "== p3-screen -> /usr/local/bin, p3-screen.service (enabled: the P3 display)"
install -m 0755 p3-screen /usr/local/bin/p3-screen
install -m 0644 p3-screen.service /etc/systemd/system/
# WiFi page of the screen: user pi may control NetworkManager without a login session
install -d -m 0755 /etc/polkit-1/rules.d
install -m 0644 50-p3-screen-networkmanager.rules /etc/polkit-1/rules.d/
# the screen's first-installation setup (original MCU firmware: backup, copy to USB, update to Klipper) may
# run exactly these commands as root
cat > /etc/sudoers.d/p3-screen.new <<EOT
# written by the P3 plugin's tools/install.sh: commands of the screen's MCU setup
$KUSER ALL=(root) NOPASSWD: /usr/local/bin/p3-mcu detect --hold, /usr/local/bin/p3-mcu release, \\
    /usr/local/bin/p3-mcu backup --stop-klipper --keep-klipper-off, /usr/local/bin/p3-mcu backup-usb, \\
    /usr/local/bin/p3-mcu restore, \\
    /usr/local/bin/p3-klipper-fw flash
EOT
chmod 0440 /etc/sudoers.d/p3-screen.new
visudo -cqf /etc/sudoers.d/p3-screen.new && mv /etc/sudoers.d/p3-screen.new /etc/sudoers.d/p3-screen ||
    { rm -f /etc/sudoers.d/p3-screen.new; echo "sudoers rule for the screen rejected by visudo" >&2; exit 1; }
systemctl daemon-reload
systemctl enable p3-screen.service

echo "== $CFG"
if grep -q '^# --- P3 control board' "$CFG"; then
    echo "   P3 block already present"
else
    cp -a "$CFG" "$CFG.before-p3"
    # an earlier [pi4]/[cm4]... filter section would hide the block: start it with [all]
    { echo; echo "[all]"; cat config-p3.txt; } >> "$CFG"
    echo "   appended (backup: $CFG.before-p3)"; changed=1
fi

echo "== $CFG: P3 display (legacy firmware DPI; the KMS driver is switched off)"
if grep -q '^# --- P3 display' "$CFG"; then
    echo "   display block already present"
else
    [ -f "$CFG.before-display" ] || cp -a "$CFG" "$CFG.before-display"
    sed -i 's/^dtoverlay=vc4-kms-v3d/#dtoverlay=vc4-kms-v3d  # P3 display: legacy DPI below/;
            s/^disable_fw_kms_setup=1/#disable_fw_kms_setup=1  # P3 display/;
            s/^display_auto_detect=1/#display_auto_detect=1  # P3 display/' "$CFG"
    cat >> "$CFG" <<'EOT'

[all]
# --- P3 display (legacy firmware DPI, 480x800 panel shown as 800x480)
disable_splash=1
dtoverlay=dpi24
framebuffer_width=800
framebuffer_height=480
enable_dpi_lcd=1
display_default_lcd=1
display_rotate=1
dpi_output_format=0x70217
dpi_timings=480 1 40 48 88 800 1 13 3 32 0 0 0 1 0 38400000 6
hdmi_force_hotplug=1
hdmi_group=2
hdmi_mode=9
EOT
    echo "   appended (backup: $CFG.before-display)"; changed=1
fi

echo "== $CMD: no kernel console on the MCU serial line"
if grep -Eq 'console=(serial0|ttyAMA0|ttyS0)[^ ]*' "$CMD"; then
    cp -a "$CMD" "$CMD.before-p3"
    sed -i -E 's/ ?console=(serial0|ttyAMA0|ttyS0)[^ ]*//g; s/^ //' "$CMD"
    echo "   removed serial console (backup: $CMD.before-p3)"; changed=1
else
    echo "   ok"
fi
for u in serial-getty@ttyAMA0.service serial-getty@serial0.service serial-getty@ttyS0.service; do
    systemctl is-enabled -q "$u" 2>/dev/null && { systemctl disable --now "$u"; echo "   disabled $u"; }
done
true

echo
if [ $changed = 1 ]; then echo "Reboot once, then: sudo p3-mcu info"
else echo "Everything in place: sudo p3-mcu info"; fi
echo "MCU firmware from the host Klipper + P3 MCU patches: sudo p3-klipper-fw flash"
echo "Keep it in step automatically (after Moonraker updates and at boot):"
echo "  sudo systemctl enable --now p3-klipper-fw.path; sudo systemctl enable p3-klipper-fw.service"
