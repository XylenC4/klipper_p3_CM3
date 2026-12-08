# Filament motion measurement with a quadrature (A/B) encoder
#
# The MCU polls both encoder channels (src/quadrature.c) and reports a
# signed step count; this module converts it to filament position (mm)
# and speed (mm/s).
#
# [filament_encoder my_encoder]
# pin_a: PB3
# pin_b: PD7
# pulses_per_mm: 51.87
#   Encoder steps per mm of filament (each A/B edge is one step).
# #invert: False
#   Swap the direction (forward filament motion gives a positive position).
# #poll_interval: 0.00005
#   Seconds between pin samples. Must be shorter than the time between two
#   encoder steps at the highest filament speed, else steps are reported as
#   errors (20 kHz default: up to ~190 mm/s at 51.87 pulses/mm).
# #sample_time: 0.1
#   Seconds between reports from the MCU.
# #i2c_bus:
# #i2c_address: 54
# #abn: 15
#   Optional: the A/B signals come from an AS5601 magnetic angle sensor that
#   is configured over I2C. Its ABN register (0x09) sets the A/B resolution
#   (0 = 8 ... 8-15 = 2048 positions per turn) and is volatile: the power-on
#   default is 8 positions, far below pulses_per_mm. If i2c_bus is set, the
#   value `abn` is written at every MCU configuration and read back once
#   Klipper is ready (0x0F: 2048 positions).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import bus

AS5601_REG_ABN = 0x09

class FilamentEncoder:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        ppins = self.printer.lookup_object('pins')
        pa = ppins.lookup_pin(config.get('pin_a'), can_pullup=True)
        pb = ppins.lookup_pin(config.get('pin_b'), can_pullup=True)
        if pa['chip'] is not pb['chip']:
            raise config.error("filament_encoder %s: pin_a and pin_b must be"
                               " on the same mcu" % (self.name,))
        self.mcu = pa['chip']
        self.pin_a, self.pin_b = pa['pin'], pb['pin']
        self.pullup = 1 if (pa['pullup'] or pb['pullup']) else 0
        self.pulses_per_mm = config.getfloat('pulses_per_mm', above=0.)
        self.sign = -1 if config.getboolean('invert', False) else 1
        self.poll_interval = config.getfloat('poll_interval', 0.00005,
                                             above=0.)
        self.sample_time = config.getfloat('sample_time', 0.1, above=0.)
        self.oid = self.mcu.create_oid()
        self.poll_ticks = 0
        # state
        self.last_raw = None
        self.steps = 0              # signed steps since start (64-bit safe)
        self.errors = 0
        self.last_time = None
        self.last_steps = 0
        self.speed = 0.
        self.offset_steps = 0       # set by SET_FILAMENT_ENCODER RESET=1
        self.mcu.register_config_callback(self._build_config)
        self.i2c = None
        self.abn = None
        if config.get('i2c_bus', None) is not None:
            self.abn = config.getint('abn', 15, minval=0, maxval=15)
            self.i2c = bus.MCU_I2C_from_config(config, default_addr=0x36,
                                               default_speed=100000)
            # queued until the MCU is configured, then sent with the init
            # commands (every Klipper start / firmware restart)
            self.i2c.i2c_write([AS5601_REG_ABN, self.abn])
            self.printer.register_event_handler("klippy:ready",
                                                self._handle_ready)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command("QUERY_FILAMENT_ENCODER", "ENCODER",
                                   self.name, self.cmd_QUERY,
                                   desc=self.cmd_QUERY_help)
        gcode.register_mux_command("SET_FILAMENT_ENCODER", "ENCODER",
                                   self.name, self.cmd_SET,
                                   desc=self.cmd_SET_help)

    def _handle_ready(self):
        # ready handlers must not wait for the MCU: read back in a callback
        self.printer.get_reactor().register_callback(self._check_abn)

    def _check_abn(self, eventtime=None):
        try:
            params = self.i2c.i2c_read([AS5601_REG_ABN], 1)
            val = bytearray(params['response'])[0] & 0x0f
        except Exception as e:
            logging.exception("filament_encoder %s: ABN read failed", self.name)
            self.printer.lookup_object('gcode').respond_info(
                "filament_encoder %s: could not read the encoder resolution"
                " (%s)" % (self.name, e))
            return
        if val != self.abn:
            msg = ("filament_encoder %s: encoder resolution register reads"
                   " 0x%02x, expected 0x%02x" % (self.name, val, self.abn))
            logging.warning(msg)
            self.printer.lookup_object('gcode').respond_info(msg)
        else:
            logging.info("filament_encoder %s: AS5601 ABN = 0x%02x",
                         self.name, val)

    def _build_config(self):
        self.mcu.add_config_cmd(
            "config_quadrature oid=%d a_pin=%s b_pin=%s pull_up=%d"
            % (self.oid, self.pin_a, self.pin_b, self.pullup))
        clock = self.mcu.get_query_slot(self.oid)
        self.poll_ticks = self.mcu.seconds_to_clock(self.poll_interval)
        sample_ticks = self.mcu.seconds_to_clock(self.sample_time)
        self.mcu.add_config_cmd(
            "query_quadrature oid=%d clock=%d poll_ticks=%d sample_ticks=%d"
            % (self.oid, clock, self.poll_ticks, sample_ticks), is_init=True)
        # upstream replaced register_response(cb, name, oid) by
        # register_serial_response(cb, full message format, oid) (2026)
        if hasattr(self.mcu, 'register_serial_response'):
            self.mcu.register_serial_response(
                self._handle_state,
                "quadrature_state oid=%c next_clock=%u position=%i"
                " errors=%u change_clock=%u", self.oid)
        else:
            self.mcu.register_response(self._handle_state, "quadrature_state",
                                       self.oid)

    def _handle_state(self, params):
        next_clock = self.mcu.clock32_to_clock64(params['next_clock'])
        time = self.mcu.clock_to_print_time(next_clock - self.poll_ticks)
        self.update(time, params['position'], params['errors'])

    # Separated from the MCU callback so it can be tested without hardware
    def update(self, time, raw_position, errors):
        raw = raw_position & 0xffffffff
        if self.last_raw is not None:
            delta = (raw - self.last_raw) & 0xffffffff
            if delta >= 0x80000000:
                delta -= 0x100000000
            self.steps += delta
        self.last_raw = raw
        if errors != self.errors and self.errors is not None:
            if errors > self.errors:
                logging.info("filament_encoder %s: %d decode errors (encoder"
                             " faster than poll_interval)", self.name,
                             errors - self.errors)
        self.errors = errors
        if self.last_time is not None and time > self.last_time:
            self.speed = ((self.steps - self.last_steps) * self.sign
                          / self.pulses_per_mm / (time - self.last_time))
        self.last_time = time
        self.last_steps = self.steps

    def get_position(self):
        return (self.steps - self.offset_steps) * self.sign / self.pulses_per_mm

    def get_status(self, eventtime=None):
        return {'position': round(self.get_position(), 3),
                'speed': round(self.speed, 3),
                'errors': self.errors}

    cmd_QUERY_help = "Report filament encoder position and speed"
    def cmd_QUERY(self, gcmd):
        gcmd.respond_info("filament_encoder %s: position %.2f mm, speed %.2f"
                          " mm/s, decode errors %d"
                          % (self.name, self.get_position(), self.speed,
                             self.errors))

    cmd_SET_help = "Reset the filament encoder position"
    def cmd_SET(self, gcmd):
        if gcmd.get_int('RESET', 0):
            self.offset_steps = self.steps
        gcmd.respond_info("filament_encoder %s: position %.2f mm"
                          % (self.name, self.get_position()))

def load_config_prefix(config):
    return FilamentEncoder(config)
