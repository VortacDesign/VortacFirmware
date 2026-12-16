# vortac_offset_cal.py — measure tool nozzle offsets against a fixed sensor
#
# [vortac_offset_cal <name>] describes ONE contact sensor at a fixed position
# (first: a Sexbolt Z switch). A tool's Z offset is "nozzle tip relative to
# the probe trigger" (see vortac_manager), so both can be measured on the
# same sensor:
#
#   P = toolhead Z where the carriage probe triggers on the sensor head
#       (empty carriage)
#   N = toolhead Z where the tool's nozzle triggers the sensor switch
#   nozzle Z offset = N - P + K
#
# K (trigger_compensation) absorbs the different trigger travel of probe and
# sensor plus the first-layer preference. It is set once by folding a tuned
# babystep (VORTAC_OFFSET_CAL_SAVE_BABYSTEP) and lives in the SAVE_CONFIG
# block only — written into an included config file, SAVE_CONFIG would refuse
# the conflict. Until then K = INITIAL_COMPENSATION, a deliberately high
# start.
#
# Where the sensor sits does not matter (bed or frame), only that it does not
# move between P and N. Motion runs in raw toolhead coordinates
# (toolhead.manual_move), so neither the bed mesh nor the gcode offset takes
# part. Every descent below safe_z is an armed probing move bounded by
# search_range around the expected trigger height — nothing drives down
# unmonitored, and a missing trigger is an error, not a crash.

import logging

# Above this nozzle temperature a measurement is not "cold" (ooze, thermal
# growth); the nozzle should also be clean.
MAX_COLD_TEMP = 50.0
# A babystep worth folding is a first-layer tweak. Anything bigger means the
# live offset is not what it seems (e.g. zeroed for dock motion).
OFFSET_FOLD_LIMIT = 1.0
# K until the first fold is saved. A nozzle measured on a switch reads too
# low by the switch pretravel (0.4-1.5 mm on pin plunger switches) plus
# thermal growth, so the untuned first layer starts high, never in the bed.
INITIAL_COMPENSATION = 2.0
# Fold limit (and vortac_manager's offset guard margin) while K is untuned:
# the first babystep may have to come down the whole initial margin.
UNTUNED_OFFSET_LIMIT = 2.5


class VortacOffsetCal:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.sensor_name = self.name.split()[-1]

        axes = config.get('axes', 'z').strip().lower()
        if axes != 'z':
            raise config.error(
                f"[{self.name}] axes: {axes} is not supported yet (only z)")
        # Machine (toolhead) coordinates with no tool held and the probe
        # exactly over the sensor centre — jog there and read the position;
        # z = rough height at which the probe triggers on it.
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
        self.trigger_compensation = config.getfloat(
            'trigger_compensation', None)
        self.k_tuned = self.trigger_compensation is not None
        if not self.k_tuned:
            self.trigger_compensation = INITIAL_COMPENSATION
        if self.safe_z <= self.position[2] + self.search_range:
            raise config.error(
                f"[{self.name}] safe_z must be above position z + "
                f"search_range")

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

        # One command for every sensor, SENSOR=<name> picks one. The first
        # sensor section is also the default, so a single sensor needs no
        # SENSOR= at all.
        gcode = self.printer.lookup_object('gcode')
        is_default = not self.printer.lookup_objects('vortac_offset_cal')
        for key in ([self.sensor_name, None] if is_default
                    else [self.sensor_name]):
            gcode.register_mux_command(
                'VORTAC_OFFSET_CAL', 'SENSOR', key,
                self.cmd_VORTAC_OFFSET_CAL,
                desc="Measure tool Z offsets on the sensor "
                     "[TOOL=<name>[,<name>...]|ALL] [SAVE=1]")
            gcode.register_mux_command(
                'VORTAC_OFFSET_CAL_SAVE_BABYSTEP', 'SENSOR', key,
                self.cmd_VORTAC_OFFSET_CAL_SAVE_BABYSTEP,
                desc="Fold the live Z babystep into the sensor's "
                     "trigger_compensation and every tool's Z offset")

    # --------------------------------------------------------------------
    # Startup
    # --------------------------------------------------------------------

    def _handle_mcu_identify(self):
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for stepper in kin.get_steppers():
            if stepper.is_active_axis('z'):
                self.mcu_endstop.add_stepper(stepper)

    def _handle_connect(self):
        self.manager = self.printer.lookup_object('vortac_manager', None)
        if self.manager is None:
            raise self.printer.config_error(
                f"[{self.name}] requires [vortac_manager]")
        # P is measured with the probe's MCU endstop directly. Current
        # Klipper wraps it (probe.mcu_probe is a ProbeEndstopWrapper without
        # the homing API, the endstop is its .mcu_endstop); older Klipper
        # hands out the endstop itself. Going direct skips the probe's
        # activate/deactivate gcode — fine for a fixed probe, not for a
        # deployable one.
        probe = self.printer.lookup_object('probe', None)
        wrapper = getattr(probe, 'mcu_probe', None)
        self.probe_endstop = getattr(wrapper, 'mcu_endstop', wrapper)
        for label, endstop in (("probe", self.probe_endstop),
                               ("sensor", self.mcu_endstop)):
            # Without steppers probing_move would run the full distance and
            # report the end position as a trigger.
            if (endstop is None or not hasattr(endstop, 'home_start')
                    or not endstop.get_steppers()):
                raise self.printer.config_error(
                    f"[{self.name}] the {label} endstop is not usable for "
                    f"probing (missing, or no Z steppers attached)")
        self._check_reach()

    def _check_reach(self):
        """Fail at startup, not halfway through a measurement: the probe
        above the sensor and every tool's nozzle above it must be inside
        the axis limits, and safe_z must clear every tool's search window."""
        toolhead = self.printer.lookup_object('toolhead')
        status = toolhead.get_status(
            self.printer.get_reactor().monotonic())
        lo, hi = status['axis_minimum'], status['axis_maximum']
        z = self.position[2]
        problems = []

        def reach(label, px, py):
            if not (lo[0] <= px <= hi[0] and lo[1] <= py <= hi[1]):
                problems.append(f"{label} at X={px:.1f} Y={py:.1f}")

        reach("probe", *self.position[:2])
        if z - self.search_range < lo[2]:
            problems.append(
                "probe search window reaches below Z axis minimum")
        for _, tool in self.printer.lookup_objects('vortac_tool'):
            if not tool.available:
                continue
            reach(tool.tool_id, *self._nozzle_toolhead_xy(tool))
            top = self._expected_n(z, tool) + self.search_range
            if top >= self.safe_z:
                problems.append(
                    f"{tool.tool_id}: search window reaches Z={top:.1f}, "
                    f"above safe_z")
        if self.safe_z > hi[2]:
            problems.append(f"safe_z {self.safe_z:.1f} above axis maximum")
        if problems:
            raise self.printer.config_error(
                f"[{self.name}] cannot reach the sensor: "
                + "; ".join(problems))

    # --------------------------------------------------------------------
    # Commands
    # --------------------------------------------------------------------

    def cmd_VORTAC_OFFSET_CAL(self, gcmd):
        mgr = self.manager
        tools = self._resolve_tools(gcmd)
        save = gcmd.get_int('SAVE', 0, minval=0, maxval=1)
        self._check_ready(gcmd, tools)
        start_tool = mgr.current_tool
        K = self.trigger_compensation
        z = self.position[2]
        results = []
        # Only a failure at the sensor gets the blind lift; a failed tool
        # change may leave a tool half-hooked in a dock.
        at_sensor = False
        try:
            mgr.cold_pickup = True
            if mgr.current_tool is not None:
                self._lift()
                mgr.change_tool(None, gcmd)
            # Bypasses the probe guard (no probe session), so check here.
            mgr._ensure_no_tool_for_probing()
            at_sensor = True
            p = self._measure(gcmd, self.probe_endstop,
                              *self.position[:2], z, "probe")
            at_sensor = False
            # The startup check used the rough position Z; P may sit up to
            # search_range higher. Travel at safe_z must still clear the
            # sensor with every nozzle.
            for tool in tools:
                top = self._expected_n(p, tool) + self.search_range
                if top >= self.safe_z:
                    raise gcmd.error(
                        f"{tool.tool_id}: search window reaches Z={top:.2f} "
                        f"(P={p:.2f}), above safe_z {self.safe_z:.2f}. "
                        f"Raise safe_z or correct position Z.")
            for tool in tools:
                if mgr.current_tool is not tool:
                    self._lift()
                    mgr.change_tool(tool, gcmd)
                at_sensor = True
                n = self._measure(
                    gcmd, self.mcu_endstop, *self._nozzle_toolhead_xy(tool),
                    self._expected_n(p, tool), tool.tool_id)
                at_sensor = False
                results.append((tool, n))
            self._lift()
            # Report (and save) before restoring the carriage: a failing
            # tool change must not throw the measurements away.
            self._report(gcmd, p, K, results, save)
            # A measured start tool was cold (checked above) and stays cold;
            # an unmeasured one gets its normal pickup.
            mgr.cold_pickup = start_tool in tools
            if mgr.current_tool is not start_tool:
                mgr.change_tool(start_tool, gcmd)
        except Exception:
            # Leave the offsets untouched and get the nozzle away from the
            # sensor; the original error is the one that matters.
            if at_sensor:
                try:
                    self._lift()
                except Exception:
                    logging.exception("vortac_offset_cal: lift after error")
            raise
        finally:
            mgr.cold_pickup = False

    def _report(self, gcmd, p, K, results, save):
        mgr = self.manager
        lines = [f"Offset calibration ({self.sensor_name}): P={p:.4f}, "
                 f"K={K:.4f}"]
        for tool, n in results:
            new = n - p + K
            lines.append(
                f"  {tool.tool_id}: N={n:.4f}  Z offset "
                f"{tool.gcode_offset_z:.4f} -> {new:.4f} "
                f"(delta {new - tool.gcode_offset_z:+.4f})")
            if save:
                mgr.set_tool_offset_z(tool, new)
        lines.append("Saved — run SAVE_CONFIG to persist." if save else
                     "Not saved (add SAVE=1 to apply).")
        if not self.k_tuned:
            lines.append(
                f"K is not tuned yet (initial {K:.1f}): the first layer "
                f"starts about 0.5-1.6 mm high. Babystep it down (or paper "
                f"test over the bed), then save the Z offset in the UI or run "
                f"VORTAC_OFFSET_CAL_SAVE_BABYSTEP, and SAVE_CONFIG.")
        gcmd.respond_info("\n".join(lines))

    def cmd_VORTAC_OFFSET_CAL_SAVE_BABYSTEP(self, gcmd):
        """The held tool prints a good first layer with a live babystep b.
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
                f"TOOL={tool.tool_id} SAVE=1 first")
        origin = self.printer.lookup_object(
            'gcode_move').get_status()['homing_origin']
        b = origin[2] - tool.gcode_offset_z
        if abs(b) < 1e-4:
            gcmd.respond_info("No Z babystep to fold.")
            return
        limit = self.offset_limit()
        if abs(b) > limit:
            raise gcmd.error(
                f"Refused: a babystep of {b:+.3f} mm is not a first-layer "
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
        gcmd.respond_info(
            f"Folded babystep {b:+.4f}: {self.sensor_name} K="
            f"{self.trigger_compensation:.4f}, every measured tool's Z "
            f"offset moved by the same amount. Run SAVE_CONFIG to persist.")

    # --------------------------------------------------------------------
    # Helpers
    # --------------------------------------------------------------------

    def offset_limit(self):
        """Largest babystep accepted below a tool's Z offset (also used by
        vortac_manager's offset guard)."""
        return OFFSET_FOLD_LIMIT if self.k_tuned else UNTUNED_OFFSET_LIMIT

    def _expected_n(self, p, tool):
        """Expected nozzle trigger height from P. A measured offset is
        N - P + K; a rough nozzle_offset_z (from CAD) carries no K."""
        k = (self.trigger_compensation
             if tool.measured_offset_z is not None else 0.)
        return p + tool.gcode_offset_z - k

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
                "Run QUAD_GANTRY_LEVEL first — P and N are measured in the "
                "print geometry, the same one the mesh and the print use")

    # Travel moves run at travel_speed; toolhead clamps the Z part to
    # max_z_velocity. lift_speed is only for the short retracts at the sensor.
    def _lift(self):
        toolhead = self.printer.lookup_object('toolhead')
        if toolhead.get_position()[2] < self.safe_z:
            toolhead.manual_move([None, None, self.safe_z], self.travel_speed)

    def _travel_to(self, x, y):
        """Arrive at safe_z above (x, y): up first if lower, XY at the
        higher of both heights, then down to safe_z."""
        toolhead = self.printer.lookup_object('toolhead')
        self._lift()
        toolhead.manual_move([x, y, None], self.travel_speed)
        toolhead.manual_move([None, None, self.safe_z], self.travel_speed)

    def _probe_down(self, gcmd, endstop, bottom, speed, label):
        toolhead = self.printer.lookup_object('toolhead')
        pos = toolhead.get_position()
        pos[2] = bottom
        phoming = self.printer.lookup_object('homing')
        try:
            return phoming.probing_move(endstop, pos, speed)[2]
        except self.printer.command_error as e:
            # Klipper words every failure as "probe"; name the real one.
            raise gcmd.error(f"{label} ({self.sensor_name}): {e}")

    def _measure(self, gcmd, endstop, x, y, expected, label):
        """Trigger height of `endstop` above (x, y), searched within
        expected +- search_range. A fast armed descent finds the sensor,
        then `samples` slow touches give the median."""
        toolhead = self.printer.lookup_object('toolhead')
        top = expected + self.search_range
        bottom = expected - self.search_range
        self._travel_to(x, y)
        coarse = self._probe_down(gcmd, endstop, bottom, self.speed, label)
        if coarse > top:
            raise gcmd.error(
                f"{label}: triggered at Z={coarse:.3f}, above the expected "
                f"window ({expected:.3f} +- {self.search_range:.1f}). Check "
                f"the rough Z offset and the sensor position.")
        readings = []
        last = coarse
        for _ in range(self.samples):
            toolhead.manual_move(
                [None, None, last + self.retract_dist], self.lift_speed)
            last = self._probe_down(gcmd, endstop, bottom, self.probe_speed,
                                    label)
            readings.append(last)
        toolhead.manual_move(
            [None, None, last + self.retract_dist], self.lift_speed)
        spread = max(readings) - min(readings)
        if spread > self.sample_tolerance:
            raise gcmd.error(
                f"{label}: samples spread {spread:.4f} mm > "
                f"sample_tolerance {self.sample_tolerance:.4f} "
                f"({', '.join(f'{r:.4f}' for r in readings)})")
        readings.sort()
        mid = len(readings) // 2
        if len(readings) % 2:
            result = readings[mid]
        else:
            result = (readings[mid - 1] + readings[mid]) / 2.0
        logging.info("vortac_offset_cal %s: %s readings %s -> %.4f",
                     self.sensor_name, label, readings, result)
        return result


def load_config_prefix(config):
    return VortacOffsetCal(config)
