# Vortac Firmware

Klipper plugins and config files for the **Vortac Toolchanger** — a custom
3D-printer toolchanger with CAN-bus tool boards, an angle-sensor-driven
grabber, and ARGB-based dock detection.

- **Full documentation (HTML):** open [DOCS/index.html](DOCS/index.html) in a browser —
  setup, configuration, calibration, module reference, G-code reference and
  troubleshooting, with interactive checklists.
- Module documentation (Klipper extras): [klippy/extras/README.md](klippy/extras/README.md)
- Config layout and boot order: [configs/README.md](configs/README.md)

---

# Setup Guide

Step-by-step guide for bringing up a Vortac toolchanger from scratch — from
flashing a toolhead board to a calibrated grabber.

## 1. Flash the toolhead board

Flash Katapult (bootloader) and Klipper onto the CAN toolhead board.
Follow the excellent guide at:

> https://canbus.esoterical.online/toolhead_flashing.html

After flashing, note the board's **CAN bus UUID** (`~/klippy-env/bin/python
~/klipper/scripts/canbus_query.py can0`) — you will need it in step 3.2.

## 2. Install VortacFirmware on the Pi

If not already installed, either clone the repository directly:

```bash
git clone https://github.com/VortacDesign/VortacFirmware.git ~/vortac
```

or let Moonraker manage it by adding this to `moonraker.conf`
(adjust path/branch if needed):

```ini
[update_manager vortac]
type: git_repo
path: ~/vortac
origin: https://github.com/VortacDesign/VortacFirmware.git
primary_branch: development
managed_services: klipper
```

Then run the installer once:

```bash
cd ~/vortac && sudo ./install.sh
```

The installer symlinks the Klipper plugins into `klippy/extras/`, mounts the
config files into `~/printer_data/config/vortac_configs/`, and sets up a
systemd path trigger that re-runs itself on every `git pull` — so this is
normally a one-time step. If KlipperScreen or nginx are installed, it also
links the Vortac KlipperScreen panel and serves the web UI on port 7130.

> **Note:** If `vortac_configs/` shows up empty in your config folder, run
> `install.sh` manually once more, then clear your browser cache and reload
> the web interface (Mainsail/Fluidd caches the file tree).

## 3. Adapt the configs to your setup

Include the Vortac configs from your `printer.cfg` in this order (template:
`configs/printer.example.cfg`):

```ini
[include vortac_configs/mcu/octopus.cfg]   # mainboard
[include vortac_configs/mcu/vortac.cfg]    # grabber MCU + [vortac_grabber] + [vortac_qgl_state]
[include vortac_configs/tools.cfg]         # tools + [vortac_manager]
[include vortac_configs/macros.cfg]        # PRINT_START / PRINT_END (copy of macros.example.cfg)
```

### 3.1 Pick the right mainboard

Choose the include that matches your mainboard from
`vortac_configs/mcu/` (currently `octopus.cfg`; `kraken.cfg` is a
placeholder). Verify stepper/fan/LED pins against your wiring.

### 3.2 Set up `tools.cfg`

`vortac_configs/tools.cfg` is the tool registry: it includes one file per
tool and configures `[vortac_manager]`.

For each tool, create/adjust a file under `vortac_configs/tools/`
(use `tools/tool0.example.cfg` as the template). Tool NUMBERS come from the
include ORDER in `tools.cfg` (first include is T0); the tool's NAME is the
`[mcu]` / `include_with` namespace and appears only in those two headers:

1. Copy a tool file → `tools/<yourToolName>.cfg`
2. Rename the namespace in the two headers (`[mcu <name>]`,
   `[include_with <name> …]`)
3. Set the board's `canbus_uuid` (from step 1) — docks are established at
   runtime by `VORTAC_DETECT` (optional manual fallback:
   `overrides:` → `vortac_tool TN.home_dock: dock<N>`)
4. Set rough nozzle offsets (`vortac_tool TN.nozzle_offset_x/y/z` in
   `overrides:`, probe minus nozzle from CAD) — Klipper refuses to start
   without them
5. Add `[include tools/<yourToolName>.cfg]` to `tools.cfg` — its position in
   the include list is its tool number
6. Dock positions are calibrated later at runtime and persisted via
   `SAVE_CONFIG` (they survive commenting the tool out)

See [configs/README.md](configs/README.md) for details on the `include_with`
template mechanism and section renaming.

Restart Klipper after config changes:

```bash
sudo systemctl restart klipper
```

## 4. Calibrate the grabber (key)

Prerequisites: `[vortac_grabber]` loads without errors, the grabber can
rotate freely (no tool attached).

1. **Build the angle lookup table:**

   ```
   VORTAC_CALIBRATE
   ```

   By default the grabber sweeps 2 full revolutions clockwise and 2
   counterclockwise, sampling 180 bins. At each bin it settles, takes 8
   direct SPI reads of the AS5047D and stores their circular mean; per
   direction the last revolution wins, and the saved LUT is the per-bin
   midpoint of both directions. The cw/ccw spread is reported as a direct
   backlash measurement (`Backlash ... mean/max`).

   Optional parameters (defaults in parentheses): `SAMPLES` (180) bins per
   revolution, `SPEED` (40) deg/s, `TURNS` (2) revolutions per direction,
   `DIR` (`both`) — `cw`, `ccw` or `both`; with `cw`/`ccw` only that
   direction is swept (pick the later operating direction), `PHASE`
   (half a bin) pre-roll, `SETTLE` (0.10 s) dwell before reading, `READS`
   (8) SPI reads per bin, `READ_DWELL` (0.001 s) pause between reads.

2. On success Klipper reports `Calibration OK. lookup_table saved (...)` —
   persist it:

   ```
   SAVE_CONFIG
   ```

3. **Set the zero position:** move the grabber to its mechanical reference
   position <!-- TODO: document how the zero position is physically
   defined/approached --> (if you use `engage_mode`/`disengage_mode` cw or
   ccw, approach the reference in that same direction), then:

   ```
   VORTAC_SET_ZERO
   SAVE_CONFIG
   ```

   `VORTAC_SET_ZERO` may also be run directly after `VORTAC_CALIBRATE`,
   before saving — one `SAVE_CONFIG` then persists both values.

4. **Verify:**

   ```
   VORTAC_SIMPLE_READ      ; prints raw and true angle
   VORTAC_MOVE TARGET=90   ; closed-loop test move
   ```

   The true angle should read ~0° at the reference position and
   `VORTAC_MOVE` should reach its target within tolerance (default ±2°) in
   1–2 moves. Optional `VORTAC_MOVE` parameters (defaults in parentheses):
   `MODE` (`shortest`) — `shortest`, `cw` or `ccw` direction constraint,
   `SPEED` (config `speed`), `TOL` (2.0°) acceptance tolerance, `BACKOFF`
   (0.5·TOL) and `GUARD_FRAC` (0.05) — how far cw/ccw passes stop short of
   the target, `MAX_ITERS` (10) measure/move passes, `READS` (2) sensor
   reads per measurement, `READ_SETTLE` (0.010 s) dwell before reading.
   `VORTAC_MESURE [SAMPLES=90] [SPEED=60]` sweeps a full revolution for
   detailed diagnostics.

## 5. Test the setup

1. **Grabber only** (no tool attached):

   ```
   VORTAC_SIMPLE_READ        ; sensor sanity check — raw and true angle
   VORTAC_ENGAGE             ; move to engage_pos (default 130)
   VORTAC_DISENGAGE          ; move to disengage_pos (default 0)
   ```

   Both are closed-loop moves to the positions configured on
   `[vortac_grabber]` — equivalent to `VORTAC_MOVE TARGET=<pos>`. The
   direction can be constrained via the `engage_mode` / `disengage_mode`
   config options (`shortest` (default), `cw`, `ccw`).

   Both moves should converge within tolerance (default ±2°) in 1–2 moves
   (the console reports e.g. `Reached 130.02° ... in 1 move(s)`).

   To verify the LUT linearizes the full 360°, run a diagnostic sweep:

   ```
   VORTAC_MESURE SAMPLES=180
   ```

   It steps through one full revolution and prints three data sets:
   `rawPairs` (commanded vs. raw sensor), `lutPairs` (LUT-corrected) and
   `finalPairs` (LUT + zero offset). Paste a set into
   `dev_scripts/plotData.py` to plot it: `rawPairs` may be arbitrarily
   non-linear, but `lutPairs`/`finalPairs` must form a straight line with
   slope 1 (one clean wrap at the 360° seam). The sweep starts at the
   current position, so the line is offset — the slope is what matters.

2. **Sense pins and dock detection** (tools parked in their docks):

   ```
   VORTAC_SENSE_STATUS       ; raw dock/grab sense pin states per tool
   VORTAC_DETECT             ; strobe-based dock occupancy + grabbed tool
   VORTAC_STATUS             ; current tool, dock map, QGL state
   ```

3. **First manual tool change** (after dock positions are calibrated):

   ```
   VORTAC_LOAD TOOL=T0       ; fetch T0 from its dock
   VORTAC_UNLOAD             ; park it back
   T0                        ; full tool-change command
   ```

<!-- TODO: continue guide — dock position calibration
     (VORTAC_SELECT_DOCK / VORTAC_DOCK_CAL_SAVE / VORTAC_DOCK_SAVE_POS)
     belongs before the first tool change test -->
