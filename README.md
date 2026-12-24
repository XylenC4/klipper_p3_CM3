# Klipper for the P3 filament splicer (CM3 host side)

Runs [Klipper](https://github.com/Klipper3d/klipper) on the P3 filament splicer: the STM32F411 control board
becomes a Klipper MCU and the Compute Module 3 (CM3) on the board runs the Klipper host (e.g. MainsailOS),
Moonraker and a touch screen program.

This repository holds the **host side**: Klipper modules, the screen program, the CM3 setup and an
example configuration. The **MCU firmware** is mainline Klipper plus a small board overlay, kept as a
branch of a Klipper fork: [XylenC4/klipper, branch `p3-mcu`](https://github.com/XylenC4/klipper/tree/p3-mcu).
The **printer side**, the link that drives the P3 from the printer's Klipper/Moonraker (splice plan from the
G-code, loading, sync while printing), is in its own repository,
[XylenC4/klipper_p3_link](https://github.com/XylenC4/klipper_p3_link), and is installed on the printer host.

> Work in progress. Use at your own risk: this drives a heater, a cutter and motors. Not affiliated with or
> endorsed by the maker of the device.

## Documentation

- [docs/INSTALL.md](docs/INSTALL.md): back up the CM3, flash MainsailOS, install the plugin, switch the MCU to
  Klipper, calibrate, updates
- [docs/RECOVERY.md](docs/RECOVERY.md): MCU (original firmware, interrupted updates, SWD) and CM3 (eMMC
  re-flash over USB with the button under the splice core)

## How it fits mainline Klipper

- The host Klipper (`~/klipper`) stays **plain upstream**; Moonraker updates it as usual.
- The host modules (`klippy/extras/*.py`) are **symlinked** into it and hidden from its git
  (`.git/info/exclude`), so the Klipper tree stays clean.
- The MCU firmware is built by `p3-klipper-fw` in a separate tree (`~/klipper-p3`) from **exactly the host's
  Klipper commit** plus the MCU patches in `tools/klipper-patches/` (generated from the `p3-mcu` branch).
  After a Klipper update it can rebuild and flash automatically (systemd path unit), so host and MCU
  always match.
- Flashing runs over the CM3's serial line: Klipper jumps into the STM32 ROM bootloader **without a reset**,
  keeping the CM3's own supply enable locked (a reset would cut the CM3's power).

## Repository layout

| Path | Content |
|---|---|
| `klippy/extras/p3_inputs.py` | filament inputs: presence, homing, parking, unloading, park-length measurement, path calibration (`PATH_CALIBRATE`), continuous drive moves |
| `klippy/extras/p3_job.py` | print jobs driven by the printer ([klipper_p3_link](https://github.com/XylenC4/klipper_p3_link)): splice plan, preparation, loading, buffer refill, scale fit on buffer_min references (taken only when no splice is near; the printer host answers each with its exact E, `JOB_REF`; buffer_max optional), plan end without overfilling the buffer, splices per material pair, unload; status object `p3_job`; after a print the screen asks to keep the fitted scale (`JOB_SCALE_SAVE`: SAVE_CONFIG) or not (`JOB_SCALE_DISCARD`: the one before stays); filament exchange while printing (`JOB_SWAP`: a spool runs out at its presence switch, also of a parked input the plan still needs and during a splice, or an input button is pressed: cut, park, eject, load, splice on, the printer waits paused; pressing another input while it waits, or `ACTION=use`, takes that input for all its pieces from now on); `JOB_PREP` shows the printer host's file pre-processing on the screen |
| `klippy/extras/p3_splice.py` | splice tuning wizard (`SPLICE_TUNE`, `_AGAIN`, `_FINISH`, `_FEED`, `_CUT`, `_ABORT`) |
| `klippy/extras/p3_cutter.py` | cutter: homing, cut through the 90° home window, test commands (continuous motor runs) |
| `klippy/extras/p3_cam.py` | selector cam homing and drive selection |
| `klippy/extras/p3_touch.py` | resistive touch panel events (read by the MCU); the MCU reports its raw values and ADC state every `idle_report` s, the host restarts the sampling (ADC reset, pins set up again) when that stops or the ADC looks wrong; `TOUCH_RESTART` by hand, `TOUCH_STATUS` |
| `klippy/extras/p3_usage.py` | usage counters in the board's I2C EEPROM (total splices / filament length, since the last splice-core tube change; lengths in cm), machine type (4 or 8 inputs), batch, serial; `USAGE_STATUS`, screen Menu → Usage (no reset) |
| `klippy/extras/filament_encoder.py` | quadrature filament encoder (AS5601), resolution set over I2C |
| `config/printer.cfg` | example configuration (pins, speeds, heater soft limits, path geometry) |
| `tools/install.sh` | CM3 setup (UART, display, board pins, tools, screen, host module links) |
| `tools/p3-klipper-fw` | build / flash the MCU firmware matching the host Klipper; link the host modules |
| `tools/p3-mcu` | flash / reset the MCU from the CM3 (ROM bootloader, safe entry, image check), back up and restore the original firmware |
| `tools/p3-screen` | screen program (framebuffer + touch): print job page (progress, buffer, margin, calibration plot: encoder track and buffer references with their fit, STOP, unload / reset), inputs, menu, touch calibration, path calibration, manual move, cutter test, splice tuning, usage, WiFi |

## Installation (on the CM3)

Step by step, including the CM3 backup and MainsailOS: [docs/INSTALL.md](docs/INSTALL.md). Short form:

1. Install MainsailOS (or Raspberry Pi OS + Klipper + Moonraker) on the CM3.
2. Clone this repository and run the setup once:
   ```bash
   git clone https://github.com/XylenC4/klipper_p3_CM3.git ~/klipper_p3_CM3
   cd ~/klipper_p3_CM3/tools && sudo ./install.sh
   ```
   Reboot once afterwards (serial line, display and board pin settings in `config.txt`).
3. Build and flash the MCU firmware for the installed Klipper: `sudo p3-klipper-fw flash`.
   Keep it in step automatically (recommended):
   `sudo systemctl enable --now p3-klipper-fw.path; sudo systemctl enable p3-klipper-fw.service`.
   After a Klipper update (e.g. from Moonraker), a plugin update with new MCU patches, or at boot, the
   firmware is rebuilt and, once Klipper reaches the MCU again, flashed; Klipper is stopped and blocked
   from restarting during the ~12 s in the bootloader.
4. Copy `config/printer.cfg` and `config/p3_touch_calibration.cfg` to `~/printer_data/config/` and restart
   Klipper. Calibrate the touch panel from the screen (Menu → Touch calibration), then measure every input
   (`INPUT_MEASURE INPUT=n`) and run the path calibration (Menu → Path calibration); `SAVE_CONFIG` keeps the
   results.

### Backup of the original MCU firmware (first installation)

On the first boot with the original firmware the screen opens **MCU setup**: a disclaimer that has to be scrolled
to its end before **Backup** is enabled, then **Proceed** (copy to a USB stick) and **Update MCU to Klipper**.
From the command line: if the MCU still runs its original firmware, `sudo p3-klipper-fw flash` (through `p3-mcu flash`) first backs
it up and only then writes Klipper: plug a **USB stick** into the P3 before (FAT/exFAT/ext4; it is mounted
automatically; without one the flash is refused). The original firmware is asked to jump into the STM32 ROM
bootloader; a small RAM stub (`tools/romstub/`) then keeps the CM3's supply enabled, the whole flash
(512 KB) is read twice and compared, and the backup (`.bin`, `.sha256`, info `.txt`) goes to
`p3-mcu-backup/` on the stick and to `/var/lib/p3-mcu/original/`. It takes about 3-4 minutes; do not switch
the P3 off meanwhile (a log is in `/run/p3-mcu.log`). Restore later: Menu → Original firmware or
`sudo p3-mcu restore`; without a working CM3 over SWD with an ST-Link ([docs/RECOVERY.md](docs/RECOVERY.md#last-resort-swd-with-an-st-link),
including the debug pad pinout). Tested on a unit: the serial backup was byte-identical to an ST-Link readout.

The backups stay on the CM3 (`/var/lib/p3-mcu/original/`, also kept by `install.sh --uninstall`). **Menu →
Original firmware** writes the newest one back (`sudo p3-mcu restore`: checksum checked, whole 512 KB written
and verified, Klipper left off); the screen then switches to the MCU setup page. Whenever Klipper is not ready,
the screen asks what runs on the MCU (again after every time Klipper was ready), so the original firmware is
recognised at any time, not only after the installation. `p3-mcu` runs one at a time (lock) and logs to
`/var/lib/p3-mcu/p3-mcu.log`.

### Updates with Moonraker

```ini
[update_manager klipper_p3_CM3]
type: git_repo
path: ~/klipper_p3_CM3
origin: https://github.com/XylenC4/klipper_p3_CM3.git
primary_branch: main
managed_services: klipper
```

The host modules are symlinks into this checkout, so an update takes effect with the Klipper restart. After
updates of the tools or the screen program run `sudo tools/install.sh` again.

## Safety

- Splice heater: soft limits in the `SPLICE_HEAT` macro / `p3_splice` (power ≤ 0.75, ≤ 8 s per heat,
  ≥ 10 s off, ≤ 25 s per 120 s) and hard limits in the MCU firmware (MCU shutdown on a violation);
  `maximum_mcu_duration` switches the heater off if the host stops refreshing it.
- Cutter: homing and cutting are refused while `home_1` / `home_2` see filament; every motion has a time limit.
- Splice tuning and path calibration need the PTFE tube plugged into the outlet with its other end free
  (not in an extruder). STOP on the screen (or any press in the input bar) stops a running stage.

## Ideas for later

- **Job graph in Mainsail.** Mainsail has no custom panels, but a webcam entry can be a still image
  that is reloaded about once a second. `p3-screen` would serve a larger copy (about 640×300) of the job
  page's graph (P3 position / printer link in %, with the pings as dots) from a small HTTP port on the
  P3. The image would only be drawn while someone is looking at it. Mainsail would show it through a
  webcam entry made with Moonraker's `/server/webcams/post`: service "Adaptive MJPEG-Streamer", snapshot
  URL `http://p3.local:<port>/plot.png`, about 1 fps.
  Limits: it is a picture (no hover or zoom), and the panel is titled "Webcam" (only the entry can be
  renamed). Not chosen: a fake temperature sensor in Mainsail's temperature chart. It would be
  interactive, but it cannot show the pings and puts a % value into a °C chart.

## License

GNU GPLv3, like Klipper (see `LICENSE`).
