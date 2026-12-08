# Usage counters and machine data in the P3 control board's I2C EEPROM
# (24C16 on I2C3, 2 KB, block 0 at bus address 0x50, 1-byte memory address,
# 4-byte little-endian fields):
#
#   0x000 u32   machine type: 0 = 4 inputs, 1 = 8 inputs       (read only)
#   0x004 u32   drive calibration flag                         (read only)
#   0x008 u32   batch number                                   (read only)
#   0x040 u32   total splices
#   0x044 u32   splices of the current job ("last", journal)
#   0x048 f32   total filament length, cm
#   0x04C f32   filament length of the current job, cm ("last", journal)
#   0x050 str   serial number, ASCII, NUL terminated           (read only)
#   0x064 u32   splices since the splice-core tube was reset
#   0x068 f32   filament length since the tube was reset, cm
#
# Counting: the filament length is what the outgoing drive moved (net, both
# directions), splices are counted by p3_splice. While a job runs, the "last"
# fields are written as a journal; at the end of the job (and at start-up if
# a journal was left by a power loss) they are added to the totals and to the
# tube counters and cleared. Only 0x040-0x04F and 0x064-0x06B are written.
# If the EEPROM content does not look like the expected layout, nothing is
# written (read only).
#
# The machine type sets the number of inputs in use (p3_inputs).
#
# USAGE_STATUS (the counters can not be reset from here)
#
# [p3_usage]
# i2c_bus: i2c3
# i2c_address: 80                 (0x50, block 0)
# inputs_for_type_0: 4
# inputs_for_type_1: 8
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, struct
from . import bus

F_TYPE, F_CAL, F_BATCH = 0x000, 0x004, 0x008
F_TOTAL_N, F_LAST_N, F_TOTAL_CM, F_LAST_CM = 0x040, 0x044, 0x048, 0x04C
F_SERIAL = 0x050
F_TUBE_N, F_TUBE_CM = 0x064, 0x068
READ_END = 0x070
CHUNK = 16

class P3Usage:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.i2c = bus.MCU_I2C_from_config(config, default_addr=0x50, default_speed=100000)
        self.inputs_by_type = {0: config.getint('inputs_for_type_0', 4, minval=1),
                               1: config.getint('inputs_for_type_1', 8, minval=1)}
        self.retries = config.getint('retries', 5, minval=1)
        self.data = None               # fields as read
        self.ok = False                # EEPROM readable
        self.writable = False          # layout plausible: counters may be written
        self.error = ''
        self.pending_mm = 0.           # outgoing drive movement not yet journaled
        self.pending_n = 0             # splices not yet journaled
        self.session = False           # a job (splice tuning) runs: journal only
        self.inputs = None
        self.printer.register_event_handler('klippy:connect', self._connect)
        self.printer.register_event_handler('klippy:ready', self._ready)
        gcode = self.printer.lookup_object('gcode')
        for cmd in ('USAGE_STATUS',):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd), desc=getattr(self, 'cmd_%s_help' % cmd))
    def _connect(self):
        self.inputs = self.printer.lookup_object('p3_inputs', None)
    def _ready(self):
        # no pause in a ready handler: read from a reactor callback
        self.reactor.register_callback(self._startup)
    # I2C with status check: a busy EEPROM (write cycle) NACKs, which must not shut Klipper down
    def _xfer(self, write, read_len=0):
        cmd = getattr(self.i2c, 'i2c_transfer_cmd', None)
        last = ''
        for attempt in range(self.retries):
            try:
                if cmd is None:
                    if read_len:
                        return bytes(self.i2c.i2c_read(write, read_len)['response'])
                    self.i2c.i2c_write(write)
                    return b''
                p = cmd.send([self.i2c.get_oid(), write, read_len])
                if p['i2c_bus_status'] == 'SUCCESS':
                    return bytes(p['response'])
                last = p['i2c_bus_status']
            except Exception as e:
                last = str(e)
            self.reactor.pause(self.reactor.monotonic() + 0.01)
        raise self.printer.command_error("p3_usage: EEPROM I2C error (%s)" % (last,))
    def _read(self, addr, n):
        out = b''
        while n > 0:
            k = min(CHUNK, n)
            out += self._xfer([addr], k)
            addr += k
            n -= k
        return out
    def _write(self, addr, payload):
        # one page write (must not cross a 16-byte page), then wait for the write cycle and verify
        if addr // CHUNK != (addr + len(payload) - 1) // CHUNK:
            raise self.printer.command_error("p3_usage: write crosses a page")
        if not self.writable:
            raise self.printer.command_error("p3_usage: EEPROM is read only (%s)" % (self.error,))
        self._xfer([addr] + list(payload))
        self.reactor.pause(self.reactor.monotonic() + 0.012)
        if self._read(addr, len(payload)) != bytes(payload):
            raise self.printer.command_error("p3_usage: EEPROM write at 0x%03x not verified" % (addr,))
    # fields
    def _parse(self, raw):
        u = lambda a: struct.unpack_from('<I', raw, a)[0]
        f = lambda a: struct.unpack_from('<f', raw, a)[0]
        serial = raw[F_SERIAL:F_SERIAL + 16].split(b'\0')[0]
        return {'type': u(F_TYPE), 'cal': u(F_CAL), 'batch': u(F_BATCH),
                'total_n': u(F_TOTAL_N), 'last_n': u(F_LAST_N), 'total_cm': f(F_TOTAL_CM),
                'last_cm': f(F_LAST_CM), 'tube_n': u(F_TUBE_N), 'tube_cm': f(F_TUBE_CM),
                'serial': serial.decode('ascii', 'replace'),
                'serial_ok': 0 < len(serial) < 16 and all(32 <= c < 127 for c in serial)}
    def _plausible(self, d):
        nums_ok = all(v < 10 ** 8 for v in (d['total_n'], d['last_n'], d['tube_n']))
        cm_ok = all(v == v and 0. <= v < 1e9 for v in (d['total_cm'], d['last_cm'], d['tube_cm']))
        return d['type'] in self.inputs_by_type and d['serial_ok'] and nums_ok and cm_ok
    def load(self):
        raw = self._read(0, READ_END)
        d = self._parse(raw)
        self.data = d
        self.ok = True
        self.writable = self._plausible(d)
        self.error = '' if self.writable else 'unexpected EEPROM content'
        return d
    def _startup(self, eventtime):
        try:
            d = self.load()
        except Exception as e:
            self.ok = self.writable = False
            self.error = str(e)
            logging.exception("p3_usage: EEPROM not readable")
            return
        n = self.inputs_by_type.get(d['type'])
        if n is not None and self.inputs is not None:
            self.inputs.set_active_count(n)
        logging.info("p3_usage: type %d (%s inputs), batch %d, %d splices / %.2f m total, tube %d / %.2f m,"
                     " journal %d / %.2f cm%s", d['type'], n, d['batch'], d['total_n'], d['total_cm'] / 100.,
                     d['tube_n'], d['tube_cm'] / 100., d['last_n'], d['last_cm'],
                     '' if self.writable else ' (read only: %s)' % (self.error,))
        if self.writable and (d['last_n'] or d['last_cm']):
            # a job ended without consolidating (power loss): add its journal now, like at a job start
            try:
                self.consolidate()
            except Exception:
                logging.exception("p3_usage: consolidating the journal")
    # counting (called by p3_inputs / p3_splice)
    def add_length(self, mm):
        self.pending_mm += mm
    def add_splice(self, n=1):
        self.pending_n += n
    def _page40(self, total_n, last_n, total_cm, last_cm):
        return struct.pack('<IIff', total_n, last_n, total_cm, last_cm)
    def journal(self):
        # pending counts into the "last" fields (totals unchanged)
        d = self.data
        if not self.writable or d is None or (not self.pending_n and abs(self.pending_mm) < 0.5):
            return
        last_n = d['last_n'] + self.pending_n
        last_cm = max(0., d['last_cm'] + self.pending_mm / 10.)
        self._write(F_TOTAL_N, self._page40(d['total_n'], last_n, d['total_cm'], last_cm))
        d['last_n'], d['last_cm'] = last_n, last_cm
        self.pending_n, self.pending_mm = 0, 0.
    def consolidate(self):
        # journal + pending into the totals and the tube counters, journal cleared
        d = self.data
        if not self.writable or d is None:
            return
        n = d['last_n'] + self.pending_n
        cm = max(0., d['last_cm'] + self.pending_mm / 10.)
        if not n and cm < 0.05:
            self.pending_n, self.pending_mm = 0, 0.
            if d['last_n'] or d['last_cm']:
                self._write(F_TOTAL_N, self._page40(d['total_n'], 0, d['total_cm'], 0.))
                d['last_n'], d['last_cm'] = 0, 0.
            return
        total_n, total_cm = d['total_n'] + n, d['total_cm'] + cm
        tube_n, tube_cm = d['tube_n'] + n, d['tube_cm'] + cm
        self._write(F_TOTAL_N, self._page40(total_n, 0, total_cm, 0.))
        d.update(total_n=total_n, total_cm=total_cm, last_n=0, last_cm=0.)
        self._write(F_TUBE_N, struct.pack('<If', tube_n, tube_cm))
        d.update(tube_n=tube_n, tube_cm=tube_cm)
        self.pending_n, self.pending_mm = 0, 0.
    def end_of_procedure(self):
        # after an input procedure / calibration stage: journal while a job runs, else consolidate
        try:
            if self.session:
                self.journal()
            else:
                self.consolidate()
        except Exception:
            logging.exception("p3_usage: updating the counters")
    def session_begin(self):
        self.session = True
    def session_end(self):
        self.session = False
        self.end_of_procedure()
    # commands
    def _report(self):
        d = self.data
        if d is None:
            return "EEPROM not read (%s)" % (self.error or 'not ready',)
        p_n, p_cm = d['last_n'] + self.pending_n, d['last_cm'] + self.pending_mm / 10.
        return ("type %d (%s inputs), batch %d, serial %s; total %d splices, %.2f m; tube %d splices, %.2f m;"
                " current job %d splices, %.2f m%s"
                % (d['type'], self.inputs_by_type.get(d['type'], '?'), d['batch'], d['serial'],
                   d['total_n'] + p_n, (d['total_cm'] + p_cm) / 100., d['tube_n'] + p_n,
                   (d['tube_cm'] + p_cm) / 100., p_n, p_cm / 100.,
                   '' if self.writable else ' (read only: %s)' % (self.error,)))
    cmd_USAGE_STATUS_help = "Usage counters and machine data from the EEPROM"
    def cmd_USAGE_STATUS(self, gcmd):
        gcmd.respond_info("USAGE: " + self._report())
    def get_status(self, eventtime):
        d = self.data or {}
        p_n = d.get('last_n', 0) + self.pending_n
        p_cm = d.get('last_cm', 0.) + self.pending_mm / 10.
        return {'ok': self.ok, 'writable': self.writable, 'error': self.error,
                'machine_type': d.get('type'), 'inputs': self.inputs_by_type.get(d.get('type')),
                'batch': d.get('batch'), 'serial': d.get('serial'),
                'total_splices': d.get('total_n', 0) + p_n if d else None,
                'total_m': round((d.get('total_cm', 0.) + p_cm) / 100., 2) if d else None,
                'tube_splices': d.get('tube_n', 0) + p_n if d else None,
                'tube_m': round((d.get('tube_cm', 0.) + p_cm) / 100., 2) if d else None,
                'job_splices': p_n, 'job_m': round(p_cm / 100., 2), 'session': self.session}

def load_config(config):
    return P3Usage(config)
