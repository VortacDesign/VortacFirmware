# vortac_tool.py — per-tool config sections for the Vortac toolchanger
#
# Each [vortac_tool <name>] block describes ONE logical tool: its target MCU
# namespace, nozzle offsets (relative to the probe), sense pins, and per-dock
# hooked/engage positions.
# Normally the section is INJECTED by include_with from the MCU template
# ([vortac_tool TN] placeholder -> [vortac_tool miniGrey]) with tool_index,
# mcu_name, canbus_uuid and extruder_name auto-filled; a statically written
# [vortac_tool T0] still works (identity derived from the trailing number).
#
# Hardware sections ([mcu <name>], extruder, fans, LEDs, etc.) must be present
# in normal Klipper config before this extra loads. Klipper registers MCU pin
# chips before extras are initialized, so [vortac_tool] intentionally does not
# inject [mcu ...] sections at runtime.
#
# GHOST sections: dock calibration is persisted via SAVE_CONFIG into this
# section. When a tool file is commented out, its `#*# [vortac_tool <name>]`
# autosave block remains and Klipper still instantiates a VortacTool from the
# params_*-only config. Such a ghost must load without error, defaults to
# available=False (no sense pins configured), and simply preserves the
# calibration data until the tool file is included again. A sense-pin-less
# tool that should still be usable (degraded blind-unhook mode) must set
# `available: True` explicitly.
#
# vortac_manager iterates registered VortacTool objects, only wires
# T<tool_index> commands for available tools, and uses get_dock_pos() to
# drive the dock-approach motion.


import logging
import re


def _trailing_int(name):
    m = re.search(r'(\d+)$', name)
    return int(m.group(1)) if m else None


def _probe_xy_offset(config):
    """[probe] x/y_offset, read from the config so tool and probe load order
    does not matter."""
    if not config.has_section('probe'):
        return 0.0, 0.0
    probe = config.getsection('probe')
    return (probe.getfloat('x_offset', 0.0),
            probe.getfloat('y_offset', 0.0))


# shaper_defs is imported lazily: only tools with their own input shaper
# need it, so configs without one keep loading on any Klipper version.

def _shaper_cfg(shaper_type):
    """Klipper's shaper definition for a type, or None -- matched exactly as
    the running Klipper's [input_shaper] would match it."""
    from . import shaper_defs
    get_shaper_cfg = getattr(shaper_defs, 'get_shaper_cfg', None)
    if get_shaper_cfg is not None:  # newer Klipper, knows "mzv(n=3, t=0.75)"
        return get_shaper_cfg(shaper_type)
    return next((s for s in shaper_defs.INPUT_SHAPERS
                 if s.name == shaper_type), None)


def _global_damping(config, axis):
    """damping_ratio_<axis> of the global [input_shaper] -- a tool's own
    shaper type runs with it, so it must fit that type's limit."""
    from . import shaper_defs
    default = getattr(shaper_defs, 'DEFAULT_DAMPING_RATIO', 0.1)
    if not config.has_section('input_shaper'):
        return default
    return config.getsection('input_shaper').getfloat(
        f'damping_ratio_{axis}', default)


def _parse_dock_positions(config):
    """Parse params_<dock>_<axis> options into {dock_name: {x, y, z}}.

    Tolerates non-float legacy params_* entries (like the old
    params_x_doc_pos) by skipping them silently.
    """
    out = {}
    for opt in config.get_prefix_options('params_'):
        rest = opt[len('params_'):]
        if '_' not in rest:
            continue
        dock_part, axis = rest.rsplit('_', 1)
        if axis not in ('x', 'y', 'z'):
            continue
        try:
            val = config.getfloat(opt)
        except Exception:
            continue
        out.setdefault(dock_part, {})[axis] = val
    return out


class VortacTool:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()  # e.g. "vortac_tool T0"
        parts = self.name.split()
        self.tool_id = parts[1] if len(parts) >= 2 else self.name

        # Identity. Injected sections get tool_index/mcu_name/extruder_name
        # from include_with; a static [vortac_tool T1] derives them from its
        # trailing number. A ghost (autosave-only section, see module
        # docstring) has neither — tool_index stays None, which is fine as
        # long as the tool is not available.
        default_index = _trailing_int(self.tool_id)
        explicit_index = config.getint('tool_index', default=None, minval=0)
        # Explicit vs name-derived matters for the manager's contiguity
        # check: a ghost autosave section left over from the OLD naming
        # scheme ([vortac_tool T1]) derives an index from its name but must
        # not count against the live tools' index range.
        self.tool_index_explicit = explicit_index is not None
        self.tool_index = (explicit_index if explicit_index is not None
                           else default_index)
        default_mcu = (f"tool{self.tool_index}"
                       if self.tool_index is not None else None)
        self.mcu_name = config.get('mcu_name', default=default_mcu)
        self.canbus_uuid = config.get('canbus_uuid', default='').lower().strip()
        default_extruder = None
        if self.tool_index == 0:
            default_extruder = 'extruder'
        elif self.tool_index is not None:
            default_extruder = f"extruder{self.tool_index}"
        self.extruder_name = config.get(
            'extruder_name', default=default_extruder)
        # Dashboard prefix of this tool's hardware sections
        # (<name><index>, e.g. miniGrey1 -> miniGrey1_logo_rgb). Injected
        # by include_with; derived here as fallback for static sections.
        # NOT the persistence key — that stays the pure section name.
        if self.mcu_name and re.search(r'\d$', self.mcu_name):
            default_display = self.mcu_name
        elif self.mcu_name and self.tool_index is not None:
            default_display = f"{self.mcu_name}{self.tool_index}"
        else:
            default_display = self.mcu_name or self.tool_id
        self.display_name = config.get(
            'display_name', default=default_display)

        # Tool-change config. home_dock is intentionally NOT derived from
        # tool_index — order-based numbering makes the index unstable while
        # the physical dock is not. Injected tools set it via include_with
        # overrides; static [vortac_tool T0] sections keep deriving it from
        # their (stable) trailing number.
        default_dock = (f"dock{default_index}"
                        if default_index is not None else None)
        self.home_dock = config.get('home_dock', default=default_dock)
        self.dock_sense_pin = config.get('dock_sense_pin', default=None)
        self.grab_sense_pin = config.get('grab_sense_pin', default=None)

        # Ghost detection: without sense pins this is (almost always) a
        # leftover autosave section for a commented-out tool — default to
        # unavailable so vortac_manager skips it while the calibration data
        # survives. Explicit `available: True` re-enables the degraded
        # blind-unhook mode for genuinely sense-pin-less tools.
        default_available = bool(self.dock_sense_pin and self.grab_sense_pin)
        self.available = config.getboolean('available', default_available)
        if not default_available and not self.available:
            logging.info(
                "vortac_tool %s: no sense pins configured — treating as "
                "ghost/unavailable; calibration data is preserved. Set "
                "'available: True' explicitly for a sense-pin-less tool.",
                self.tool_id)
        self.dock_sense_state = None
        self.grab_sense_state = None
        self.sense_state_time = None

        # Nozzle offsets: distance from the PROBE to this nozzle, probe minus
        # nozzle (seen from above: nozzle in front of the probe -> +Y, left
        # of it -> +X; tip below the probe trigger height -> +Z). That is
        # what CAD or a sensor measures. Required for a usable tool: 0/0/0
        # would put the nozzle where the probe is, i.e. mm into the bed.
        #
        # The gcode offset the manager applies when the tool is loaded is
        # the distance from the kinematic reference point instead (the
        # reference point is the probe minus [probe] x/y_offset):
        #   gcode_offset = nozzle_offset - [probe] offset
        # (Z: [probe] z_offset is 0, checked by vortac_manager.)
        for axis in 'xyz':
            if config.get(f'gcode_offset_{axis}', None) is not None:
                raise config.error(
                    f"vortac_tool {self.tool_id}: gcode_offset_{axis} is no "
                    f"longer supported. Offsets are now relative to the "
                    f"probe: rename to nozzle_offset_x/y/z and convert once "
                    f"(x + [probe] x_offset, y + [probe] y_offset, z - the "
                    f"old [probe] z_offset). See DOCS/tool-offsets.html"
                    f"#migration.")
        def offset(axis):
            # No default for a usable tool -> Klipper reports it as missing.
            # A ghost (calibration-only autosave section) needs none.
            key = f'nozzle_offset_{axis}'
            if self.available:
                return config.getfloat(key)
            return config.getfloat(key, 0.0)
        self.nozzle_offset_x = offset('x')
        self.nozzle_offset_y = offset('y')
        self.gcode_offset_z = offset('z')
        # A sensor measurement (vortac_offset_cal) wins over the rough value.
        # Lives in the SAVE_CONFIG block only — no template provides it, so
        # include_with never overwrites it.
        self.measured_offset_z = config.getfloat('measured_offset_z', None)
        if self.measured_offset_z is not None:
            self.gcode_offset_z = self.measured_offset_z
        self.measured_offset_x = config.getfloat('measured_offset_x', None)
        self.measured_offset_y = config.getfloat('measured_offset_y', None)
        if (self.measured_offset_x is None) != (self.measured_offset_y is None):
            raise config.error(
                f"vortac_tool {self.tool_id}: measured_offset_x and "
                f"measured_offset_y come as a pair (VORTAC_OFFSET_CAL writes "
                f"both) — delete the single one from the SAVE_CONFIG block")
        if self.measured_offset_x is not None:
            self.nozzle_offset_x = self.measured_offset_x
            self.nozzle_offset_y = self.measured_offset_y
        self.probe_x, self.probe_y = _probe_xy_offset(config)
        self.gcode_offset_x = self.nozzle_offset_x - self.probe_x
        self.gcode_offset_y = self.nozzle_offset_y - self.probe_y

        # Per-dock hooked/engage positions: params_<dock>_x|y|z
        self.dock_positions = _parse_dock_positions(config)

        # Activate/deactivate gcode templates. Left as None when the option
        # is absent -- vortac_manager then falls back to its OWN
        # tool_activate_gcode/tool_deactivate_gcode, which is where the
        # shared behaviour (retract, park heater, prime) belongs.
        # A tool only spells one out to DEVIATE from the shared default; an
        # empty value ("tool_activate_gcode:") is a deliberate "run nothing
        # for this tool" and is honoured as such.
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.tool_activate_gcode = None
        self.tool_deactivate_gcode = None
        if config.get('tool_activate_gcode', None) is not None:
            self.tool_activate_gcode = gcode_macro.load_template(
                config, 'tool_activate_gcode', '')
        if config.get('tool_deactivate_gcode', None) is not None:
            self.tool_deactivate_gcode = gcode_macro.load_template(
                config, 'tool_deactivate_gcode', '')

        # Optional per-tool input shaper, axis -> (type, freq). vortac_manager
        # applies it whenever this tool becomes the held one; an axis without
        # its own values uses the global [input_shaper] settings. Type and
        # frequency come as a pair -- a frequency is only meaningful for the
        # shaper type it was measured for. Validated here, at startup:
        # SET_INPUT_SHAPER refusing it would only surface mid tool change.
        self.shaper = {}
        for axis in 'xy':
            type_key, freq_key = f'shaper_type_{axis}', f'shaper_freq_{axis}'
            shaper_type = config.get(type_key, None)
            has_freq = config.get(freq_key, None) is not None
            if (shaper_type is not None) != has_freq:
                raise config.error(
                    f"vortac_tool {self.tool_id}: {type_key} and {freq_key} "
                    f"come as a pair (SHAPER_CALIBRATE recommends both)")
            if shaper_type is None:
                continue
            shaper_type = shaper_type.strip().lower()
            cfg = _shaper_cfg(shaper_type)
            if cfg is None:
                raise config.error(
                    f"vortac_tool {self.tool_id}: unsupported {type_key} "
                    f"'{shaper_type}'")
            max_damping = getattr(cfg, 'max_damping_ratio', None)
            damping = _global_damping(config, axis)
            if max_damping is not None and damping > max_damping:
                raise config.error(
                    f"vortac_tool {self.tool_id}: {type_key} '{shaper_type}' "
                    f"allows damping_ratio_{axis} up to {max_damping}, but "
                    f"[input_shaper] sets {damping}")
            self.shaper[axis] = (
                shaper_type, config.getfloat(freq_key, minval=0.0))

        if self.available and self.dock_sense_pin and self.grab_sense_pin:
            buttons = self.printer.load_object(config, 'buttons')
            buttons.register_buttons(
                [self.dock_sense_pin, self.grab_sense_pin],
                self._handle_sense_state)

    # --------------------------------------------------------------------
    # Python API for vortac_manager
    # --------------------------------------------------------------------

    def _handle_sense_state(self, eventtime, state):
        # buttons.register_buttons returns a bit mask in pin-list order.
        self.dock_sense_state = bool(state & 0x01)
        self.grab_sense_state = bool(state & 0x02)
        self.sense_state_time = eventtime

    def is_docked(self):
        # Sense lines are default HIGH and actively pulled LOW.
        return self.dock_sense_state is False

    def is_grabbed(self):
        return self.grab_sense_state is False

    def sense_ready(self):
        return (self.dock_sense_state is not None
                and self.grab_sense_state is not None)

    def get_dock_pos(self, dock_name, axis):
        """Return calibrated coordinate for this tool at `dock_name`.
        Raises on missing entry — manager surfaces this as a gcode error."""
        d = self.dock_positions.get(dock_name)
        if d is None or axis not in d:
            raise self.printer.command_error(
                f"vortac_tool {self.tool_id}: no '{axis}' position saved for "
                f"dock '{dock_name}' (option params_{dock_name}_{axis})")
        return d[axis]

    def has_dock_pos(self, dock_name):
        d = self.dock_positions.get(dock_name)
        return d is not None and all(a in d for a in ('x', 'y', 'z'))

    def save_dock_pos(self, dock_name, x, y, z):
        """Persist hooked/engage XYZ for `dock_name` (user runs SAVE_CONFIG)."""
        cfg = self.printer.lookup_object('configfile')
        for axis, val in (('x', x), ('y', y), ('z', z)):
            cfg.set(self.name, f'params_{dock_name}_{axis}', f'{val:.4f}')
        self.dock_positions.setdefault(dock_name, {}).update(
            {'x': float(x), 'y': float(y), 'z': float(z)})

    def set_measured_offset_z(self, value):
        """Use a measured Z offset until the next restart. Only call through
        vortac_manager.set_tool_offset_z, which keeps the live gcode offset
        consistent."""
        self.measured_offset_z = value
        self.gcode_offset_z = value

    def set_measured_offset_xy(self, x, y):
        """Use a measured XY nozzle offset until the next restart. Only call
        through vortac_manager.set_tool_offset_xy, which keeps the live gcode
        offset consistent."""
        self.measured_offset_x = self.nozzle_offset_x = x
        self.measured_offset_y = self.nozzle_offset_y = y
        self.gcode_offset_x = x - self.probe_x
        self.gcode_offset_y = y - self.probe_y

    def stage_measured_offsets(self, axes):
        """Hand the measured offsets of `axes` (e.g. 'xy') to the config, for
        the next SAVE_CONFIG."""
        configfile = self.printer.lookup_object('configfile')
        for axis in axes:
            option = f'measured_offset_{axis}'
            configfile.set(self.name, option, f'{getattr(self, option):.4f}')

    # --------------------------------------------------------------------
    # Status (for Mainsail/Fluidd dashboards and templates)
    # --------------------------------------------------------------------

    def get_status(self, eventtime):
        return {
            'tool_id': self.tool_id,
            'tool_index': self.tool_index,
            'mcu_name': self.mcu_name,
            'canbus_uuid': self.canbus_uuid,
            'extruder_name': self.extruder_name,
            'display_name': self.display_name,
            'available': self.available,
            'home_dock': self.home_dock,
            'nozzle_offset_x': self.nozzle_offset_x,
            'nozzle_offset_y': self.nozzle_offset_y,
            'gcode_offset_x': self.gcode_offset_x,
            'gcode_offset_y': self.gcode_offset_y,
            'gcode_offset_z': self.gcode_offset_z,
            'measured_offset_x': self.measured_offset_x,
            'measured_offset_y': self.measured_offset_y,
            'measured_offset_z': self.measured_offset_z,
            # Whether this tool overrides the manager's shared hooks
            'has_activate_gcode': self.tool_activate_gcode is not None,
            'has_deactivate_gcode': self.tool_deactivate_gcode is not None,
            'dock_positions': self.dock_positions,
            'dock_sense_state': self.dock_sense_state,
            'grab_sense_state': self.grab_sense_state,
        }


def load_config_prefix(config):
    return VortacTool(config)
