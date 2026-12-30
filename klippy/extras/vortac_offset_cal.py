# vortac_offset_cal.py — measure tool nozzle offsets against fixed sensors
#
# [vortac_offset_cal <name>] describes ONE contact sensor at a fixed position.
# `axes` says what it measures: z (a Sexbolt-style switch), xy (a Nudge-style
# pin that triggers when pushed sideways) or xyz (one Nudge for everything).
# Each axis is measured by at most one sensor. One VORTAC_OFFSET_CAL run
# picks every tool once and visits the Z sensor, then the XY sensor.
#
# A tool's offset is "nozzle relative to the probe" (see vortac_manager).
#
# Z — the probe and the nozzle touch the same sensor:
#   P = toolhead Z where the carriage probe triggers on the sensor
#       (empty carriage, at probe_position)
#   N = toolhead Z where the tool's nozzle triggers the sensor
#   nozzle Z offset = N - P + K
# K (trigger_compensation) absorbs the different trigger travel of probe and
# sensor (and any height difference between the probe's and the nozzle's
# touch point) plus the first-layer preference. It is set once by folding a
# tuned live_z (VORTAC_OFFSET_CAL_SAVE_LIVE_Z) and lives in the
# SAVE_CONFIG block only — written into an included config file, SAVE_CONFIG
# would refuse the conflict. Until then K = INITIAL_COMPENSATION, a
# deliberately high start.
#
# XY — the probe cannot touch a pin from the side, so the reference is the
# configured position X/Y (toolhead with the probe over the pin centre, by
# eye). Each nozzle touches the pin from -X and +X, then from -Y and +Y on the
# corrected X; the midpoint of two opposite touches is the pin centre C. (The
# midpoint of a chord lies on the centre line, so X comes out exact even with
# the Y guess off, and opposite touches cancel trigger force and deflection.)
#   nozzle XY offset = C - position XY
# A pin at the rear end of the Y travel leaves no room to touch it from +Y.
# With y_touch: front that touch is skipped and Y follows from the other three
# (see _centre_from_front). Trigger force and deflection no longer cancel in
# Y, but they are the same for every tool.
# An error in position XY shifts every tool alike: the tools still agree with
# each other, only probe-to-nozzle is off, which only moves the mesh lookup.
# The touch height is the pin top minus approach_depth. An xy sensor needs a
# Z sensor and leaves the top to the config: position Z is the pin top minus
# a nozzle's N - P on the Z sensor (VORTAC_OFFSET_CAL_PIN_TOP reports it), so
# pin top = position Z + (Z offset - K) — K-free, a live_z fold does not
# move it. An xyz sensor touches the top, which is its Z measurement. The
# depth only moves the contact up or down the nozzle cone, the same on both
# sides, so the centre does not depend on it.
#
# Where a sensor sits does not matter (bed or frame), only that it does not
# move during a run. Travel runs at the highest safe_z of all sensors, so it
# clears every one of them. Motion runs in raw toolhead coordinates
# (toolhead.manual_move), so neither the bed mesh nor the gcode offset takes
# part. Nothing drives down unmonitored below safe_z: Z searches are probing
# moves bounded by search_range around the expected trigger height, and the
# descent beside an XY pin must NOT trigger — if it does, the nozzle came
# down on the pin and the run stops. Klipper's probing_move is not used: its
# no-movement check fails on any attached stepper that stood still (the Z
# steppers of a side touch, the X/Y steppers of a Z touch on an xyz sensor),
# so every move is a HomingMove checked on its own axis.

import logging

from . import homing

# Above this nozzle temperature a measurement is not "cold" (ooze, thermal
# growth); the nozzle should also be clean.
MAX_COLD_TEMP = 50.0
# A live_z worth folding is a first-layer tweak. Anything bigger means the
# live offset is not what it seems (e.g. zeroed for dock motion).
OFFSET_FOLD_LIMIT = 1.0
# K until the first fold is saved. A nozzle measured on a switch reads too
# low by the switch pretravel (0.4-1.5 mm on pin plunger switches) plus
# thermal growth, so the untuned first layer starts high, never in the bed.
INITIAL_COMPENSATION = 2.0
# Fold limit (and vortac_manager's offset guard margin) while K is untuned:
# the first live_z may have to come down the whole initial margin.
UNTUNED_OFFSET_LIMIT = 2.5
# A guarded descent that ends further than this above its target was
# stopped by the sensor.
STOPPED_EARLY = 0.01

AXES = {'z': {'z'}, 'xy': {'xy'}, 'xyz': {'z', 'xy'}}


class VortacOffsetCal:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.sensor_name = self.name.split()[-1]

        axes = config.get('axes', 'z').strip().lower()
        if axes not in AXES:
            raise config.error(
                f"[{self.name}] axes: {axes} — use z, xy or xyz")
        self.axes = AXES[axes]
        self.measures_z = 'z' in self.axes
        self.measures_xy = 'xy' in self.axes
        # Machine (toolhead) coordinates. X, Y: no tool held, the probe
        # exactly over the sensor centre — jog there and read the position.
        # Z: a Z sensor's rough probe trigger height on it; an xy sensor's
        # pin top minus a nozzle's N - P (see VORTAC_OFFSET_CAL_PIN_TOP).
        self.position = config.getfloatlist('position', count=3)
        self.safe_z = config.getfloat('safe_z')
        self.search_range = config.getfloat('search_range', 2.0, above=0.)
        self.travel_speed = config.getfloat('travel_speed', 150., above=0.)
        self.lift_speed = config.getfloat('lift_speed', 10., above=0.)
        self.speed = config.getfloat('speed', 5., above=0.)
        self.probe_speed = config.getfloat('probe_speed', 1., above=0.)
        self.retract_dist = config.getfloat('retract_dist', 1.0, above=0.)
        self.samples = config.getint('samples', 3, minval=1)
        self.sample_tolerance = config.getfloat(
            'sample_tolerance', 0.02, above=0.)
        self.trigger_compensation = 0.
        self.k_tuned = True
        if self.measures_z:
            # Where the probe touches for P: any rigid part of the sensor
            # (K takes the height difference), e.g. when the probe must not
            # press on a sprung pin.
            self.probe_position = config.getfloatlist(
                'probe_position', self.position[:2], count=2)
            self.trigger_compensation = config.getfloat(
                'trigger_compensation', None)
            self.k_tuned = self.trigger_compensation is not None
            if not self.k_tuned:
                self.trigger_compensation = INITIAL_COMPENSATION
            if self.safe_z <= self.position[2] + self.search_range:
                raise config.error(
                    f"[{self.name}] safe_z must be above position z + "
                    f"search_range")
        if self.measures_xy:
            # Start this far beside the centre guess: more than pin radius
            # plus nozzle radius, plus the error of the guess.
            self.approach_distance = config.getfloat(
                'approach_distance', 5.0, above=0.)
            # Nozzle tip this far below the pin top for the side touches.
            self.approach_depth = config.getfloat(
                'approach_depth', 1.0, above=0.)
            # front: never go behind the pin (+Y), for a pin at the rear end
            # of the Y travel.
            self.y_front_only = config.getchoice(
                'y_touch', {'both': False, 'front': True}, default='both')

        ppins = self.printer.lookup_object('pins')
        self.mcu_endstop = ppins.setup_pin('endstop', config.get('pin'))
        query_endstops = self.printer.load_object(config, 'query_endstops')
        query_endstops.register_endstop(
            self.mcu_endstop, f"vortac_{self.sensor_name}")

        self.manager = None
        self.probe_endstop = None
        self.printer.register_event_handler(
            'klippy:mcu_identify', self._handle_mcu_identify)
        self.printer.register_event_handler(
            'klippy:connect', self._handle_connect)

        # The first sensor section registers the commands; they work across
        # every sensor (each axis has one).
        if not self.printer.lookup_objects('vortac_offset_cal'):
            gcode = self.printer.lookup_object('gcode')
            gcode.register_command(
                'VORTAC_OFFSET_CAL', self.cmd_VORTAC_OFFSET_CAL,
                desc="Measure tool offsets on the offset sensors "
                     "[TOOL=<name>[,<name>...]|ALL] [AXES=z|xy|xyz] "
                     "[WRITE_CFG=1] [END_TOOL=<name>]")
            gcode.register_command(
                'VORTAC_OFFSET_CAL_SAVE_LIVE_Z',
                self.cmd_VORTAC_OFFSET_CAL_SAVE_LIVE_Z,
                desc="Fold live_z into the Z sensor's "
                     "trigger_compensation and every tool's Z offset")
            gcode.register_command(
                'VORTAC_OFFSET_CAL_PIN_TOP',
                self.cmd_VORTAC_OFFSET_CAL_PIN_TOP,
                desc="Report the XY sensor's position Z while the held "
                     "tool's nozzle just triggers the pin from above")

    # --------------------------------------------------------------------
    # Startup
    # --------------------------------------------------------------------

    def _handle_mcu_identify(self):
        # An XY sensor stops the X/Y steppers on its side touches (on CoreXY
        # both A and B move each axis) and the Z steppers on the guarded
        # descent beside the pin.
        axes = ['x', 'y', 'z'] if self.measures_xy else ['z']
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for stepper in kin.get_steppers():
            if any(stepper.is_active_axis(a) for a in axes):
                self.mcu_endstop.add_stepper(stepper)

    def _handle_connect(self):
        self.manager = self.printer.lookup_object('vortac_manager', None)
        if self.manager is None:
            raise self.printer.config_error(
                f"[{self.name}] requires [vortac_manager]")
        for axis in self.axes:
            owners = [s.sensor_name for s in self._sensors()
                      if axis in s.axes]
            if len(owners) > 1:
                raise self.printer.config_error(
                    f"[{self.name}] {axis} is measured by more than one "
                    f"sensor ({', '.join(owners)}). Set axes so that each "
                    f"axis has one sensor.")
        if (self.measures_xy and not self.measures_z
                and self._sensor_for('z') is None):
            raise self.printer.config_error(
                f"[{self.name}] axes: xy needs a Z sensor — the touch height "
                f"comes from the measured Z offsets. Add one, or set axes: "
                f"xyz to measure Z on this sensor too.")
        endstops = [("sensor", self.mcu_endstop)]
        if self.measures_z:
            # P is measured with the probe's MCU endstop directly. Current
            # Klipper wraps it (probe.mcu_probe is a ProbeEndstopWrapper
            # without the homing API, the endstop is its .mcu_endstop);
            # older Klipper hands out the endstop itself. Going direct skips
            # the probe's activate/deactivate gcode — fine for a fixed
            # probe, not for a deployable one.
            probe = self.printer.lookup_object('probe', None)
            wrapper = getattr(probe, 'mcu_probe', None)
            self.probe_endstop = getattr(wrapper, 'mcu_endstop', wrapper)
            endstops.append(("probe", self.probe_endstop))
        for label, endstop in endstops:
            # Without steppers a homing move would run the full distance and
            # report the end position as a trigger.
            if (endstop is None or not hasattr(endstop, 'home_start')
                    or not endstop.get_steppers()):
                raise self.printer.config_error(
                    f"[{self.name}] the {label} endstop is not usable for "
                    f"probing (missing, or no steppers attached)")
        # Fail at startup, not halfway through a measurement.
        problems = self._reach_problems()
        if problems:
            raise self.printer.config_error(
                f"[{self.name}] cannot reach the sensor: "
                + "; ".join(problems))

    def _reach_problems(self):
        """Every point the probe and the nozzles go to must be inside the
        axis limits, and safe_z must clear every tool's search window.
        Returns what is not, with the offsets currently in use."""
        toolhead = self.printer.lookup_object('toolhead')
        status = toolhead.get_status(
            self.printer.get_reactor().monotonic())
        lo, hi = status['axis_minimum'], status['axis_maximum']
        problems = []

        def reach(label, px, py):
            if not (lo[0] <= px <= hi[0] and lo[1] <= py <= hi[1]):
                problems.append(
                    f"{label} at X={px:.2f} Y={py:.2f} is outside the travel "
                    f"(X {lo[0]:.1f} to {hi[0]:.1f}, Y {lo[1]:.1f} to "
                    f"{hi[1]:.1f})")

        if self.measures_z:
            reach("probe", *self.probe_position)
            if self.position[2] - self.search_range < lo[2]:
                problems.append(
                    "probe search window reaches below Z axis minimum")
        for _, tool in self.printer.lookup_objects('vortac_tool'):
            if not tool.available:
                continue
            x, y = self._nozzle_toolhead_xy(tool)
            top = self._expected_n(self.position[2], tool)
            if self.measures_xy:
                d = self.approach_distance
                starts = [(x - d, y), (x + d, y), (x, y - d)]
                if not self.y_front_only:
                    starts.append((x, y + d))
                for px, py in starts:
                    reach(tool.tool_id, px, py)
                if top - self.approach_depth < lo[2]:
                    problems.append(
                        f"{tool.tool_id}: touch height below Z axis minimum")
            else:
                reach(tool.tool_id, x, y)
            if top + self.search_range >= self.safe_z:
                problems.append(
                    f"{tool.tool_id}: search window reaches "
                    f"Z={top + self.search_range:.1f}, above safe_z")
        if self.safe_z > hi[2]:
            problems.append(f"safe_z {self.safe_z:.1f} above axis maximum")
        return problems

    # --------------------------------------------------------------------
    # Commands (registered on the first sensor, run across all of them)
    # --------------------------------------------------------------------

    def cmd_VORTAC_OFFSET_CAL(self, gcmd):
        mgr = self.manager
        z_s, xy_s = self._run_sensors(gcmd)
        tools = self._resolve_tools(gcmd)
        end_tool = self._resolve_end_tool(gcmd, tools)
        write_cfg = gcmd.get_int('WRITE_CFG', 0, minval=0, maxval=1)
        self._check_ready(gcmd, tools)
        if xy_s is not None and not xy_s.measures_z and z_s is None:
            # The touch height comes from the measured Z offset.
            rough = [t.tool_id for t in tools if t.measured_offset_z is None]
            if rough:
                raise gcmd.error(
                    f"{', '.join(rough)}: no measured Z offset, and the XY "
                    f"touch height on {xy_s.sensor_name} is based on it. "
                    f"Measure Z first (or together: no AXES=)")
        start_tool = mgr.current_tool
        p = None
        results = []
        # The sensor the probe or a nozzle may be down at. Only a failure
        # there gets the blind lift; a failed tool change may leave a tool
        # half-hooked in a dock.
        active = None
        try:
            mgr.cold_pickup = True
            if z_s is not None:
                if mgr.current_tool is not None:
                    z_s._lift()
                    mgr.change_tool(None, gcmd)
                # Bypasses the probe guard (no probe session), so check here.
                mgr._ensure_no_tool_for_probing()
                active = z_s
                p = z_s.measure_probe(gcmd)
                z_s._lift()
                active = None
                z_s.check_safe_z(gcmd, p, tools)
            for tool in tools:
                if mgr.current_tool is not tool:
                    self._lift()
                    mgr.change_tool(tool, gcmd)
                r = {}
                if z_s is not None:
                    active = z_s
                    r['n'] = z_s.measure_nozzle_z(gcmd, tool, p)
                    r['z'] = r['n'] - p + z_s.trigger_compensation
                    z_s._lift()
                if xy_s is not None:
                    active = xy_s
                    if xy_s.measures_z:
                        # xyz: the pin top is the nozzle's own Z touch.
                        top = r.get('n')
                        if top is None:
                            top = xy_s.measure_nozzle_z(
                                gcmd, tool, xy_s.position[2])
                            xy_s._lift()
                    elif 'n' in r:
                        top = xy_s.position[2] + r['n'] - p
                    else:
                        top = xy_s._expected_n(xy_s.position[2], tool)
                    r['xy'], r['width'] = xy_s.measure_xy(gcmd, tool, top)
                active = None
                results.append((tool, r))
            # Report (and apply) before restoring the carriage: a failing
            # tool change must not throw the measurements away.
            self._apply_and_report(gcmd, z_s, xy_s, p, results, write_cfg)
            # Without END_TOOL the carriage goes back to what it started
            # with: a measured start tool was cold (checked above) and stays
            # cold, an unmeasured one gets its normal pickup. END_TOOL was
            # measured last and simply stays on, cold; its T<n> completes
            # the pickup — away from the sensor, not dripping onto it here.
            if end_tool is None:
                mgr.cold_pickup = start_tool in tools
                if mgr.current_tool is not start_tool:
                    mgr.change_tool(start_tool, gcmd)
        except Exception:
            # Leave the offsets untouched and get away from the sensor; the
            # original error is the one that matters.
            if active is not None:
                try:
                    active._lift()
                except Exception:
                    logging.exception("vortac_offset_cal: lift after error")
            raise
        finally:
            mgr.cold_pickup = False

    def _apply_and_report(self, gcmd, z_s, xy_s, p, results, write_cfg):
        """Every result is used from now on; write_cfg also stages it for
        SAVE_CONFIG."""
        mgr = self.manager
        lines = ["Offset calibration:"]
        if z_s is not None:
            lines.append(f"  Z on {z_s.sensor_name}: P={p:.4f}, "
                         f"K={z_s.trigger_compensation:.4f}")
        if xy_s is not None:
            lines.append(f"  XY on {xy_s.sensor_name}: reference "
                         f"X={xy_s.position[0]:.3f} Y={xy_s.position[1]:.3f}")
        for tool, r in results:
            lines.append(f"  {tool.tool_id}:")
            if 'z' in r:
                new = r['z']
                lines.append(
                    f"    Z {tool.gcode_offset_z:.4f} -> {new:.4f} "
                    f"(delta {new - tool.gcode_offset_z:+.4f})")
                lines.append(
                    f"      measured N - P = {r['n']:.4f} - ({p:.4f}) = "
                    f"{r['n'] - p:.4f}, plus K {z_s.trigger_compensation:.4f}")
                mgr.set_tool_offset_z(tool, new)
            if 'xy' in r:
                (nx, ny), (wx, wy) = r['xy'], r['width']
                lines.append(
                    f"    X {tool.nozzle_offset_x:.4f} -> {nx:.4f} "
                    f"(delta {nx - tool.nozzle_offset_x:+.4f}), "
                    f"Y {tool.nozzle_offset_y:.4f} -> {ny:.4f} "
                    f"(delta {ny - tool.nozzle_offset_y:+.4f}), "
                    f"contact width X={wx:.3f} Y={wy:.3f}")
                mgr.set_tool_offset_xy(tool, nx, ny)
        # Written to the config, these would stop Klipper from starting.
        problems = [f"[{s.name}] {problem}" for s in self._sensors()
                    for problem in s._reach_problems()]
        if not write_cfg:
            lines.append("In use until the next Klipper restart. To keep "
                         "them: run again with WRITE_CFG=1, then SAVE_CONFIG.")
        elif problems:
            lines.append(
                f"In use until the next Klipper restart, but NOT kept for "
                f"SAVE_CONFIG — Klipper would refuse to start with them: "
                f"{'; '.join(problems)}. Correct the sensor's position, "
                f"restart and measure again.")
        else:
            for tool, r in results:
                tool.stage_measured_offsets(
                    ('z' if 'z' in r else '') + ('xy' if 'xy' in r else ''))
            lines.append("In use. Run SAVE_CONFIG to write them to the "
                         "config.")
        if z_s is not None and not z_s.k_tuned:
            lines.append(
                f"K is not tuned yet (initial "
                f"{z_s.trigger_compensation:.1f}): the first layer starts "
                f"about 0.5-1.6 mm high. Tune it once, with one tool:")
            lines.append(
                "  1. Print a first layer and lower the Z offset in the UI "
                "until it is right (this adjustment is live_z).")
            lines.append(
                "  2. While it still prints: VORTAC_OFFSET_CAL_SAVE_LIVE_Z "
                "(or the UI's save Z offset button) moves live_z into K and "
                "every measured tool.")
            lines.append("  3. After the print: SAVE_CONFIG.")
        gcmd.respond_info("\n".join(lines))

    def cmd_VORTAC_OFFSET_CAL_SAVE_LIVE_Z(self, gcmd):
        z_s = self._sensor_for('z')
        if z_s is None:
            raise gcmd.error(
                "No offset sensor measures Z (axes: z or xyz) — there is "
                "no K to fold live_z into")
        z_s.fold_live_z(gcmd)

    def cmd_VORTAC_OFFSET_CAL_PIN_TOP(self, gcmd):
        """Setup helper for an xy sensor's position Z: the held tool's
        nozzle rests on the pin top, just triggering it. position Z is the
        toolhead Z minus the nozzle's N - P, i.e. its Z offset minus K."""
        xy_s = self._sensor_for('xy')
        z_s = self._sensor_for('z')
        if xy_s is None or xy_s.measures_z:
            raise gcmd.error(
                "Only for an axes: xy sensor (an xyz sensor touches the "
                "pin top itself)")
        tool = self.manager.current_tool
        if tool is None or tool.measured_offset_z is None:
            raise gcmd.error(
                f"Hold a tool whose Z offset was measured on "
                f"{z_s.sensor_name} (VORTAC_OFFSET_CAL AXES=z)")
        if not xy_s._sensor_triggered():
            raise gcmd.error(
                f"{xy_s.sensor_name} is not triggered. Lower the nozzle onto "
                f"the pin top in small steps until QUERY_ENDSTOPS shows "
                f"vortac_{xy_s.sensor_name} TRIGGERED, then run this again.")
        toolhead_z = self.printer.lookup_object(
            'toolhead').get_position()[2]
        value = toolhead_z - (tool.gcode_offset_z
                              - z_s.trigger_compensation)
        gcmd.respond_info(
            f"{xy_s.sensor_name} position Z = {value:.3f} (toolhead Z "
            f"{toolhead_z:.3f} minus ({tool.tool_id}'s Z offset "
            f"{tool.gcode_offset_z:.3f} minus K "
            f"{z_s.trigger_compensation:.3f})). Write it as the third value "
            f"of position: in [{xy_s.name}] and restart.")

    def fold_live_z(self, gcmd):
        """The held tool prints a good first layer with a live_z of b.
        b is the error of K (shared by every measured tool), so it moves
        into K and into every tool's Z offset; the held tool's live offset
        already contains it."""
        mgr = self.manager
        tool = mgr.current_tool
        qgl = mgr.qgl_state
        if (tool is None or not mgr.offsets_applied
                or (qgl is not None and qgl.in_dock_frame())):
            raise gcmd.error(
                "Hold the tool you tuned the first layer with, in the print "
                "frame with its offsets applied, and run this again")
        if tool.measured_offset_z is None:
            raise gcmd.error(
                f"{tool.tool_id} has no measured Z offset: K only means "
                f"something for measured tools. Run VORTAC_OFFSET_CAL "
                f"TOOL={tool.tool_id} first")
        origin = self.printer.lookup_object(
            'gcode_move').get_status()['homing_origin']
        b = origin[2] - tool.gcode_offset_z
        if abs(b) < 1e-4:
            gcmd.respond_info("No live_z to fold.")
            return
        limit = self.offset_limit()
        if abs(b) > limit:
            raise gcmd.error(
                f"Refused: a live_z of {b:+.3f} mm is not a first-layer "
                f"tweak (limit {limit:.1f} mm). Check the live Z "
                f"offset against {tool.tool_id}'s Z offset "
                f"{tool.gcode_offset_z:.3f}.")
        self.trigger_compensation += b
        self.k_tuned = True
        self.printer.lookup_object('configfile').set(
            self.name, 'trigger_compensation',
            f'{self.trigger_compensation:.4f}')
        # Only measured tools carry K; a tool still on its rough
        # nozzle_offset_z keeps it until it is measured.
        # Disabled ("ghost") tools too: their calibration is kept for when
        # they come back and must not miss a fold meanwhile.
        for _, t in self.printer.lookup_objects('vortac_tool'):
            if t.measured_offset_z is not None:
                mgr.set_tool_offset_z(t, t.gcode_offset_z + b,
                                      adjust_live=t is not tool)
                # Goes into the config together with the K it contains.
                t.stage_measured_offsets('z')
        gcmd.respond_info(
            f"Folded live_z {b:+.4f}: {self.sensor_name} K="
            f"{self.trigger_compensation:.4f}, every measured tool's Z "
            f"offset moved by the same amount. Run SAVE_CONFIG to persist.")

    # --------------------------------------------------------------------
    # Measurements (on the sensor they are called on)
    # --------------------------------------------------------------------

    def measure_probe(self, gcmd):
        """P: the empty carriage's probe on the sensor."""
        return self._measure(gcmd, self.probe_endstop, *self.probe_position,
                             self.position[2], "probe")

    def measure_nozzle_z(self, gcmd, tool, p):
        """N: the held tool's nozzle on the sensor."""
        return self._measure(gcmd, self.mcu_endstop,
                             *self._nozzle_toolhead_xy(tool),
                             self._expected_n(p, tool), tool.tool_id)

    def check_safe_z(self, gcmd, p, tools):
        """The startup check used the rough position Z; P may sit up to
        search_range higher. Travel at safe_z must still clear the sensor
        with every nozzle."""
        for tool in tools:
            top = self._expected_n(p, tool) + self.search_range
            if top >= self.safe_z:
                raise gcmd.error(
                    f"{tool.tool_id}: search window reaches Z={top:.2f} "
                    f"(P={p:.2f}), above safe_z {self.safe_z:.2f}. "
                    f"Raise safe_z or correct position Z.")

    def measure_xy(self, gcmd, tool, top):
        """The held tool's nozzle XY offset: pin centre minus the reference,
        touched at `top` - approach_depth. Also returns the contact width
        per axis: Y is pin plus nozzle diameter at that depth, X is a chord
        and comes out shorter by as much as the Y guess was off."""
        gx, gy = self._nozzle_toolhead_xy(tool)
        z = top - self.approach_depth
        if z + self.approach_depth + self.search_range >= self.safe_z:
            raise gcmd.error(
                f"{tool.tool_id}: pin top Z={top:.2f} too close to safe_z "
                f"{self.safe_z:.2f} on {self.sensor_name}. Raise safe_z or "
                f"correct position Z.")
        cx, wx = self._centre(gcmd, 0, gx, gy, z, tool.tool_id)
        if self.y_front_only:
            cy, wy = self._centre_from_front(gcmd, gy, cx, wx, z,
                                             tool.tool_id)
        else:
            cy, wy = self._centre(gcmd, 1, gy, cx, z, tool.tool_id)
        self._lift()
        logging.info("vortac_offset_cal %s: %s centre X=%.4f Y=%.4f "
                     "width X=%.4f Y=%.4f", self.sensor_name, tool.tool_id,
                     cx, cy, wx, wy)
        return ((cx - self.position[0], cy - self.position[1]), (wx, wy))

    def _centre(self, gcmd, axis, guess, other, z, label):
        """Pin centre on one axis: touch it from the minus side moving plus,
        then from the plus side moving minus, at `other` on the other axis.
        Each sweep may run to the opposite start point."""
        d = self.approach_distance
        from_minus, from_plus = [
            self._touch_side(gcmd, axis, sign, guess, other, z,
                             guess + sign * d, label)
            for sign in (1, -1)]
        return (from_minus + from_plus) / 2.0, from_plus - from_minus

    def _centre_from_front(self, gcmd, gy, cx, x_width, z, label):
        """Pin centre in Y from one touch, moving +Y at the pin centre `cx`.
        That touch and the two X touches (made at Y = gy, x_width apart) lie
        on one circle around the pin centre, radius pin + nozzle:
          (cy - front)^2 = (x_width / 2)^2 + (cy - gy)^2
        solved for cy. The nozzle never goes further back than gy."""
        front = self._touch_side(gcmd, 1, 1, gy, cx, z, gy, label)
        cy = ((gy + front) / 2.0
              + (x_width / 2.0) ** 2 / (2.0 * (gy - front)))
        return cy, 2.0 * (cy - front)

    def _touch_side(self, gcmd, axis, sign, guess, other, z, limit, label):
        """Lower beside the pin, approach_distance before `guess`, and touch
        it moving along `axis` in direction `sign`, at most to `limit`."""
        start = [None, None]
        start[axis] = guess - sign * self.approach_distance
        start[1 - axis] = other
        self._travel_to(*start)
        self._descend_beside(gcmd, z, label)
        return self._touch(gcmd, self.mcu_endstop, axis, sign, limit, label)

    # --------------------------------------------------------------------
    # Helpers
    # --------------------------------------------------------------------

    def _sensors(self):
        return [s for _, s in self.printer.lookup_objects('vortac_offset_cal')]

    def _sensor_for(self, axis):
        for s in self._sensors():
            if axis in s.axes:
                return s
        return None

    def _run_sensors(self, gcmd):
        """(Z sensor, XY sensor) for this run: AXES= picks, default is
        every axis a sensor is configured for."""
        arg = gcmd.get('AXES', None)
        if arg is None:
            wanted = {'z', 'xy'}
        elif arg.strip().lower() in AXES:
            wanted = AXES[arg.strip().lower()]
        else:
            raise gcmd.error(f"AXES={arg}: use z, xy or xyz")
        found = {axis: self._sensor_for(axis) for axis in wanted}
        if arg is not None:
            missing = [a for a, s in found.items() if s is None]
            if missing:
                raise gcmd.error(
                    f"No offset sensor measures {' and '.join(missing)}")
        return found.get('z'), found.get('xy')

    def offset_limit(self):
        """Largest live_z accepted below a tool's Z offset (also used by
        vortac_manager's offset guard)."""
        return OFFSET_FOLD_LIMIT if self.k_tuned else UNTUNED_OFFSET_LIMIT

    def _expected_n(self, ref_z, tool):
        """Expected nozzle trigger height from P on a Z sensor, or the pin
        top from position Z on an xy sensor. A measured offset is
        N - P + K with the Z sensor's K; a rough nozzle_offset_z from CAD
        carries no K."""
        z_s = self if self.measures_z else self._sensor_for('z')
        k = (z_s.trigger_compensation
             if z_s is not None and tool.measured_offset_z is not None
             else 0.)
        return ref_z + tool.gcode_offset_z - k

    def _nozzle_toolhead_xy(self, tool):
        """Toolhead position that puts the tool's nozzle where the probe
        stands at `position`: the nozzle offset is probe minus nozzle."""
        x, y = self.position[:2]
        return x + tool.nozzle_offset_x, y + tool.nozzle_offset_y

    def _resolve_tools(self, gcmd):
        mgr = self.manager
        arg = gcmd.get('TOOL', None)
        if arg is None:
            if mgr.current_tool is None:
                raise gcmd.error(
                    "No tool held — load one or pass "
                    "TOOL=<name>[,<name>...]|ALL")
            return [mgr.current_tool]
        if arg.upper() == 'ALL':
            return sorted(mgr.tools.values(), key=lambda t: t.tool_index)
        tools = []
        for name in arg.split(','):
            if name.strip():
                tool = mgr._get_tool(name.strip(), gcmd)
                if tool not in tools:
                    tools.append(tool)
        if not tools:
            raise gcmd.error("TOOL= names no tool")
        return tools

    def _resolve_end_tool(self, gcmd, tools):
        """END_TOOL=<name>: one of the measured tools, moved to the end of
        `tools` so the run finishes holding it."""
        arg = gcmd.get('END_TOOL', None)
        if arg is None:
            return None
        tool = self.manager._get_tool(arg, gcmd)
        if tool not in tools:
            raise gcmd.error(
                f"END_TOOL={tool.tool_id} is not among the measured tools "
                f"(TOOL=)")
        tools.remove(tool)
        tools.append(tool)
        return tool

    def _check_ready(self, gcmd, tools):
        mgr = self.manager
        # A print holds a tool from its first T<n> on, so an empty carriage
        # while printing is PRINT_START, before anything is printed. (PRINT_END
        # empties it too; measuring there would travel at safe_z over the
        # finished part, so don't call it from there.)
        if mgr._is_printing() and mgr.current_tool is not None:
            raise gcmd.error(
                "Refused while printing with a tool held — measure in "
                "PRINT_START, before the first tool change")
        hot = []
        for tool in tools:
            st = mgr._extruder_status(tool) or {}
            if (float(st.get('target') or 0.0) > 0.0
                    or float(st.get('temperature') or 0.0) > MAX_COLD_TEMP):
                hot.append(tool.tool_id)
        if hot:
            raise gcmd.error(
                f"Measure cold: {', '.join(hot)} is heating or above "
                f"{MAX_COLD_TEMP:.0f}C. Switch the heater off, let it cool "
                f"and clean the nozzle tip.")
        eventtime = self.printer.get_reactor().monotonic()
        toolhead = self.printer.lookup_object('toolhead')
        if 'xyz' not in toolhead.get_status(eventtime)['homed_axes']:
            raise gcmd.error("Home all axes first (G28)")
        qgl = mgr.qgl_state
        if qgl is not None and (qgl.state != 'tilted'
                                or qgl.in_dock_frame()):
            raise gcmd.error(
                "Run QUAD_GANTRY_LEVEL first — offsets are measured in the "
                "print geometry, the same one the mesh and the print use")

    # Travel moves run at travel_speed; toolhead clamps the Z part to
    # max_z_velocity. lift_speed is only for the short retracts at the sensor.
    def _lift(self):
        """Up to the travel height: the highest safe_z of all sensors, so
        travel clears every one of them."""
        travel_z = max(s.safe_z for s in self._sensors())
        toolhead = self.printer.lookup_object('toolhead')
        if toolhead.get_position()[2] < travel_z:
            toolhead.manual_move([None, None, travel_z], self.travel_speed)

    def _travel_to(self, x, y):
        """Arrive at safe_z above (x, y): up to the travel height first,
        XY there, then down to this sensor's safe_z."""
        toolhead = self.printer.lookup_object('toolhead')
        self._lift()
        toolhead.manual_move([x, y, None], self.travel_speed)
        toolhead.manual_move([None, None, self.safe_z], self.travel_speed)

    def _retract(self, axis, coord):
        pos = [None, None, None]
        pos[axis] = coord
        self.printer.lookup_object('toolhead').manual_move(
            pos, self.lift_speed)

    def _homing_move(self, gcmd, endstop, axis, target, speed, label,
                     expect_trigger):
        """Move along `axis` to `target` with `endstop` armed; returns the
        stop coordinate on that axis and whether a stepper of that axis
        stood still before the stop. expect_trigger: no trigger is an
        error."""
        pos = self.printer.lookup_object('toolhead').get_position()
        pos[axis] = target
        name = "probe" if endstop is self.probe_endstop else self.sensor_name
        hmove = homing.HomingMove(self.printer, [(endstop, name)])
        try:
            reached = hmove.homing_move(pos, speed, probe_pos=True,
                                        check_triggered=expect_trigger)
        except self.printer.command_error as e:
            if self.printer.is_shutdown():
                raise gcmd.error(
                    f"{label} ({self.sensor_name}): printer shut down")
            raise gcmd.error(f"{label} ({self.sensor_name}): {e}")
        # Compared in whole steps like Klipper's check_no_movement, but only
        # for the steppers that drive this axis.
        stood_still = any(
            sp.start_pos == sp.trig_pos for sp in hmove.stepper_positions
            if sp.stepper.is_active_axis('xyz'[axis]))
        return reached[axis], stood_still

    def _probe_to(self, gcmd, endstop, axis, target, speed, label):
        """Move along `axis` towards `target` until `endstop` triggers;
        returns the trigger coordinate. No trigger is an error."""
        hit, stood_still = self._homing_move(gcmd, endstop, axis, target,
                                             speed, label,
                                             expect_trigger=True)
        if stood_still:
            raise gcmd.error(
                f"{label} ({self.sensor_name}): triggered before moving — "
                f"the {'probe' if endstop is self.probe_endstop else 'sensor'}"
                f" is still triggered (QUERY_ENDSTOPS / QUERY_PROBE)")
        return hit

    def _sensor_triggered(self):
        print_time = self.printer.lookup_object(
            'toolhead').get_last_move_time()
        return bool(self.mcu_endstop.query_endstop(print_time))

    def _descend_beside(self, gcmd, z, label):
        """Lower to `z` with the sensor armed, expecting NO trigger: beside
        the pin the nozzle must not touch anything. A trigger stops the move
        and the run; so does a sensor still pressed at the bottom (a touch
        in the last hundredth)."""
        reached, _ = self._homing_move(gcmd, self.mcu_endstop, 2, z,
                                       self.speed, label,
                                       expect_trigger=False)
        if reached > z + STOPPED_EARLY or self._sensor_triggered():
            raise gcmd.error(
                f"{label}: {self.sensor_name} triggered while lowering "
                f"beside the pin (stopped at Z={reached:.2f}, target "
                f"{z:.2f}). The nozzle came down on the pin: its XY offset "
                f"is off by more than approach_distance "
                f"({self.approach_distance:.1f}), approach_distance is "
                f"smaller than pin radius + nozzle radius, or the sensor "
                f"is stuck triggered (QUERY_ENDSTOPS).")

    def _touch(self, gcmd, endstop, axis, sign, limit, label):
        """Touch the sensor moving along `axis` in direction `sign`, at most
        to `limit`: a fast armed move finds it, then `samples` slow touches
        give the median. Each of those is printed to the console. Ends backed
        off by retract_dist."""
        name = 'XYZ'[axis]
        where = f"{label} on {self.sensor_name}"
        if axis != 2:
            where += f", {'-' if sign > 0 else '+'}{name} side"
        last = self._probe_to(gcmd, endstop, axis, limit, self.speed, label)
        readings = []
        for i in range(self.samples):
            self._retract(axis, last - sign * self.retract_dist)
            last = self._probe_to(gcmd, endstop, axis, limit,
                                  self.probe_speed, label)
            readings.append(last)
            gcmd.respond_info(
                f"{where} {i + 1}/{self.samples}: {name}={last:.4f}")
        self._retract(axis, last - sign * self.retract_dist)
        spread = max(readings) - min(readings)
        if spread > self.sample_tolerance:
            raise gcmd.error(
                f"{label}: {name} samples spread {spread:.4f} mm > "
                f"sample_tolerance {self.sample_tolerance:.4f} "
                f"({', '.join(f'{r:.4f}' for r in readings)})")
        readings.sort()
        mid = len(readings) // 2
        if len(readings) % 2:
            result = readings[mid]
        else:
            result = (readings[mid - 1] + readings[mid]) / 2.0
        logging.info("vortac_offset_cal %s: %s %s readings %s -> %.4f",
                     self.sensor_name, label, name, readings, result)
        return result

    def _measure(self, gcmd, endstop, x, y, expected, label):
        """Trigger height of `endstop` above (x, y), searched within
        expected +- search_range."""
        self._travel_to(x, y)
        result = self._touch(gcmd, endstop, 2, -1,
                             expected - self.search_range, label)
        if result > expected + self.search_range:
            raise gcmd.error(
                f"{label}: triggered at Z={result:.3f}, above the expected "
                f"window ({expected:.3f} +- {self.search_range:.1f}). Check "
                f"the rough Z offset and the sensor position.")
        return result


def load_config_prefix(config):
    return VortacOffsetCal(config)
