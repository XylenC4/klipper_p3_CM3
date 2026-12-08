# Installation

Time: about 1 hour. You need a Linux PC (or a Linux VM), a USB cable for the P3's USB port and a USB
stick (FAT32) for the backup of the original MCU firmware.

## 1. Back up the CM3's eMMC (strongly recommended)

This is the only way back to the original system on the CM3. The image is about 30 GB (it compresses well).

1. Switch the P3 off and unplug its power supply.
2. Open the screen cover and lift out the **splice core**.
3. **Press and hold the button under the splice core**, and while holding it plug the P3's USB port into the
   PC. Keep holding for about 10 s, then release. The CM3 now waits for USB boot instead of starting from its
   eMMC (`lsusb` shows `0a5c:2764 BCM2710 Boot`).
4. Expose the eMMC as a USB drive with the Raspberry Pi tools
   ([usbboot / rpiboot](https://github.com/raspberrypi/usbboot)):
   ```bash
   sudo apt install rpiboot              # or build usbboot from source
   sudo rpiboot -d /usr/share/rpiboot/mass-storage-gadget
   ```
   Use the **mass-storage-gadget**; plain `rpiboot` mode is unstable on the CM3 and drops after a few MB.
   The CM3 re-enumerates (`0a5c:0001 Compute Module`) and the eMMC appears as a disk, e.g. `/dev/sdb`
   (check with `lsblk`; about 29 GiB).
5. Image it. The gadget can drop and reconnect while reading, and `dd` then stops early without an error, so
   use `ddrescue` with a map file and check the size:
   ```bash
   sudo ddrescue -f /dev/sdX p3-cm3-emmc.img p3-cm3-emmc.map
   ls -l p3-cm3-emmc.img; sudo blockdev --getsize64 /dev/sdX     # both sizes must match
   ```
   Keep the image (and a compressed copy, e.g. `pigz -k p3-cm3-emmc.img`) somewhere safe.

> **VM users:** the CM3 re-enumerates as a new USB device after `rpiboot`. Let the VM connect new USB devices
> automatically (VMware: VM → Settings → USB Controller → "Automatically connect new USB devices", USB 2.0),
> otherwise the eMMC disk ends up on the host instead of the VM.

## 2. Flash MainsailOS onto the eMMC

With the eMMC still exposed as a disk (button boot + `rpiboot` as above):

1. Start **Raspberry Pi Imager** → *Choose OS* → *Other specific-purpose OS* → *3D printing* → *MainsailOS*
   (Raspberry Pi, 32-bit; tested). *Choose storage*: the CM3's eMMC (about 29 GiB, check the size!).
2. In the OS customisation set:
   - user name **`pi`** (the P3 tools expect `/home/pi`) and your own password,
   - hostname (e.g. `p3`), WiFi (country, SSID, password) if you do not use LAN,
   - *Services*: enable SSH.
3. Write. Afterwards unplug USB, put the splice core back, connect the power supply and switch the P3 on.

The P3's screen stays dark until the plugin is installed. Find the P3 in your router's list (or
`ping p3.local`) and log in: `ssh pi@p3.local`.

## 3. Install the plugin

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/XylenC4/klipper_p3_CM3.git ~/klipper_p3_CM3
cd ~/klipper_p3_CM3/tools && sudo ./install.sh
sudo reboot
```

`install.sh` sets up the serial line to the MCU, the display, the board pins, the tools (`p3-mcu`,
`p3-klipper-fw`), the screen program and the links of the Klipper host modules into `~/klipper`. Copy the
example configuration before or after the reboot:

```bash
cp ~/klipper_p3_CM3/config/printer.cfg ~/klipper_p3_CM3/config/p3_touch_calibration.cfg ~/printer_data/config/
```

## 4. Switch the MCU to Klipper (on the P3's screen)

After the reboot the screen finds the MCU still running its original firmware and opens **MCU setup**:

1. **Disclaimer**: scroll the text to its end (v), then tap **Backup**. The whole MCU flash (512 KB) is read
   twice over the serial line and compared (about 3 minutes; do not switch the P3 off). If a backup of exactly
   this firmware is already on the CM3, the button reads **Continue** and the read is skipped.
2. **Proceed**: plug in the USB stick (FAT32) and tap Proceed. The backup is copied to `p3-mcu-backup/` on the
   stick, verified and the stick is unmounted. (If the stick was already plugged in during step 1 this step is
   done automatically.) Keep the stick's copy.
3. **Update MCU to Klipper**: the firmware is built for exactly the installed Klipper version and written
   (about 1-2 minutes). Klipper starts afterwards and the normal screen appears.

The backup also stays on the CM3 in `/var/lib/p3-mcu/original/` (`.bin`, `.sha256`, `.txt`).

## 5. Calibrate

1. Screen → Menu → **Touch calibration**.
2. Measure every input: `INPUT_MEASURE INPUT=n` (Mainsail console).
3. Screen → Menu → **Path calibration**, then **Splice tuning** if needed. `SAVE_CONFIG` keeps the results.

## 6. Updates

Add to `moonraker.conf`:

```ini
[update_manager klipper_p3_CM3]
type: git_repo
path: ~/klipper_p3_CM3
origin: https://github.com/XylenC4/klipper_p3_CM3.git
primary_branch: main
managed_services: klipper
```

Keep the MCU firmware in step with Klipper automatically (rebuilt and flashed after a Klipper or plugin update):

```bash
sudo systemctl enable --now p3-klipper-fw.path && sudo systemctl enable p3-klipper-fw.service
```

After an update of the plugin's tools or screen program run `sudo ~/klipper_p3_CM3/tools/install.sh`
again and restart the screen (`sudo systemctl restart p3-screen`) or reboot.
