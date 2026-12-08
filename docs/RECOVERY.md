# Recovery

Start at the top: the MCU's ROM bootloader can not be overwritten, so the MCU can always be reached again over
the CM3's serial line. Logs of every MCU operation: `/var/lib/p3-mcu/p3-mcu.log` (kept over reboots) and
`/run/p3-mcu.log` (current boot).

## MCU

### Go back to the original firmware

- Screen → Menu → **Original firmware** → Restore → **Restore now**. The newest backup kept on the CM3 is
  checked against its checksum and written back (whole 512 KB, verified, about 3 minutes). The screen then
  shows the MCU setup page, from where the MCU can be updated to Klipper again.
- Or on the command line: `sudo p3-mcu restore` (newest backup) or `sudo p3-mcu restore FILE` (e.g. the copy
  from the USB stick).

### An update or restore was interrupted (power loss, crash)

The MCU stays in its ROM bootloader; the CM3's supply is kept on by the MCU meanwhile.

- After a reboot of the CM3 the screen recognises this and **finishes the update to Klipper by itself**.
- By hand: `sudo p3-klipper-fw flash`, or for any image `sudo p3-mcu flash FILE --in-bootloader`
  (`--force --long` for a whole-flash backup).
- An interrupted *backup* read is harmless: the screen resets the MCU into its firmware and offers Backup again.

### Klipper reports "Lost communication with MCU" / the MCU does not answer

```bash
sudo p3-mcu reset                       # restart the MCU's firmware
sudo p3-mcu detect                      # klipper | original <version> ... | unknown
sudo p3-klipper-fw flash                # rebuild and write the Klipper firmware for the installed Klipper
```

If the P3 switches itself off during an MCU operation, press its power button: the CM3 boots and the screen
continues as described above.

### Last resort: SWD with an ST-Link

Use this when the MCU can not be reached over the serial line at all (e.g. no firmware and no CM3). It writes
the backup of the original firmware (`mcu_flash_original_<version>_<date>.bin`, 512 KB, from the USB stick or
`/var/lib/p3-mcu/original/` on the CM3) directly into the MCU's flash. No soldering needed.

**Debug pads** (2x5, Tag-Connect TC2050 footprint) next to the AUX header on the control board:

![MCU debug pads](img/swd-pads.jpg)

Pinout, seen from the pad side in the same orientation (AUX header to the right; numbered from the corner
mark next to pad 1, `?` = not used here):

```
                                            [ ┘ MARK ]
   ┌─────────┬─────────┬─────────┬─────────┬─────────┐
   │ 5 ?     │ 4 SWDIO │ 3 ?     │ 2 SWCLK │ 1 NRST  │
   ├─────────┼─────────┼─────────┼─────────┼─────────┤   [ AUX → ]
   │ 10 GND  │ 9 ?     │ 8 ?     │ 7 ?     │ 6 ?     │
   └─────────┴─────────┴─────────┴─────────┴─────────┘
```

| Pad | ST-Link V2 pin | Note |
|---|---|---|
| 4 SWDIO | SWDIO | |
| 2 SWCLK | SWCLK | |
| 10 GND | GND | check with a multimeter against a ground point before connecting |
| 1 NRST | (leave open) | not needed; a reset makes the MCU drop the P3's power enables |
| 3.3 V | (leave open) | the P3 powers the MCU itself |

Contact the pads with spring (pogo) pins or single wires and hold them in place for the whole write (about
1-2 minutes). Wire every signal individually: the pads do not follow the standard layout of ready-made
TC2050 debug cables, so such a cable would connect the wrong pins.

**Why without reset:** the MCU switches the power of the CM3 and of the P3 itself. A reset (also the one
`st-flash` does by default) lets these outputs float and can switch the P3 off in the middle of the write.
Halting the core keeps them as they are, so the procedure below only halts, writes and verifies.

1. Keep the P3 switched on. If the CM3 runs, stop Klipper and flush the disk:
   `sudo systemctl stop klipper && sync`.
2. Connect the ST-Link (SWDIO, SWCLK, GND) to the pads and to the PC (`sudo apt install openocd`).
3. Write and verify the backup without a reset:
   ```bash
   openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
     -c "init; halt; flash write_image erase mcu_flash_original_<version>_<date>.bin 0x08000000 bin" \
     -c "verify_image mcu_flash_original_<version>_<date>.bin 0x08000000 bin; shutdown"
   ```
   It must end with `verified ... bytes`. If it fails, run it again; the MCU stays halted meanwhile.
4. Disconnect the ST-Link, unplug the P3's power supply for about 10 s and plug it in again. The MCU starts the
   restored firmware; with the plugin installed the screen then shows the MCU setup page.

Always keep a copy of the backup outside the P3 (USB stick, PC).

## CM3 (eMMC)

Use this when the CM3 does not boot any more, or to go back to the original system.

1. Switch the P3 off and unplug its power supply; open the screen cover and lift out the **splice core**.
2. **Press and hold the button under the splice core while plugging the P3's USB port into the PC**, keep
   holding about 10 s, release.
3. Expose the eMMC as a disk with the Raspberry Pi tools:
   `sudo rpiboot -d /usr/share/rpiboot/mass-storage-gadget` (check `lsblk` for the about 29 GiB disk).
4. Then either
   - **reinstall**: write MainsailOS with Raspberry Pi Imager and install the plugin again
     ([Installation](INSTALL.md) steps 2-4). If the MCU already runs Klipper, the screen shows no MCU setup; run
     `sudo p3-klipper-fw flash` once so the MCU firmware matches the newly installed Klipper. Or
   - **return to the original system**: write your eMMC image from [Installation](INSTALL.md) step 1:
     ```bash
     sudo dd if=p3-cm3-emmc.img of=/dev/sdX bs=4M status=progress conv=fsync
     ```
     (or Raspberry Pi Imager → *Use custom*). Before that, restore the MCU's original firmware (above):
     the original system expects its own MCU firmware. If the CM3 can not run the plugin any more, write the
     MCU backup over SWD.
5. Unplug USB, put the splice core back, connect the power supply and switch the P3 on.

Double-check the target disk (`lsblk`) before writing: writing to the wrong disk destroys the PC's data.
