"""One serial transport for both motion and sensors; no FluidNC dependency."""
import math
import re
import threading
import time
from .contracts import MachineStatus, Measurement, Position, SensorTimeout
from machine_settings import X_MAX, Z_MAX, MAX_FEED, RECOVERY_MAX_MM, RECOVERY_FEED
from measurement_settings import SENSOR_REPLY_TIMEOUT_S
from .measurement.fs7 import voltage_to_speed

class CustomESP32:
    def __init__(self, port, serial_factory=None, boot_wait=2.0):
        self.port = port
        self.factory = serial_factory
        self.boot_wait = boot_wait
        self.ser = None
        self.homed = False
        self.position = None
        self.sensor_mode = None
        self.motion_enabled = False
        self._write_lock = threading.Lock()
        self._transaction = threading.Lock()
        self._buffer = bytearray()
        self._broken = False
        self._last_ok = None          # time of the last good reply, for the link diagnosis
        self._resync_lines = []       # lines seen between a timeout and the answer to the resync PING
        self._resync_s = None         # how long the resync PING took to be answered (None: never)

    def connect(self):
        if self.factory is None:
            import serial
            self.factory = serial.Serial
        self.ser = self.factory(self.port, 115200, timeout=0.05, write_timeout=0.5)
        try:
            time.sleep(self.boot_wait)
            self.ser.reset_input_buffer()
            self._buffer.clear(); self._broken = False
            if self._ask('PING', 'PONG') != ['WINDTUNNEL_CUSTOM_V3']:
                raise RuntimeError('Wrong firmware: upload custom base_esp32 sketch (not FluidNC)')
            caps = self._ask('CAPS', 'CAPS')
            if len(caps) != 4 or caps[0] not in ('ENABLED','LOCKED') or tuple(map(float,caps[1:])) != (X_MAX,Z_MAX,MAX_FEED):
                raise RuntimeError('Firmware limits disagree with machine_settings.py')
            self.motion_enabled = caps[0] == 'ENABLED'
            mode = self._ask('MODE', 'MODE')
            if mode not in (['DEMO'],['REAL']):
                raise RuntimeError('Unknown sensor mode')
            self.sensor_mode = mode[0]
            self.homed = False; self.position = None
            self.feed_hold() # invalidate any reference left over from earlier session
        except Exception:
            self.disconnect()
            raise

    def disconnect(self):
        self.homed = False; self.position = None
        if self.ser is not None:
            try:
                self._send(b'!')
            except Exception:
                pass
            finally:
                self.ser.close(); self.ser = None

    def _send(self, data, cancelled=None):
        with self._write_lock:
            if self.ser is None:
                raise RuntimeError('ESP32 not connected')
            if cancelled is not None and cancelled.is_set():
                raise InterruptedError('Cancelled before command was sent')
            if self.ser.write(data) != len(data):
                raise IOError('Incomplete serial write')

    def _ask(self, command, expected, timeout=3.0, cancelled=None, moving=False, soft=False):
        with self._transaction:
            if self._broken:
                raise RuntimeError('Serial session uncertain; disconnect and reconnect before retrying')
            started = time.monotonic()
            deadline = started + timeout
            next_heartbeat = 0.0
            junk, received = [], 0       # unexpected lines and number of bytes that arrived while waiting
            try:
                self._send((command+'\n').encode('ascii'), cancelled)
                while time.monotonic() < deadline:
                    if cancelled is not None and cancelled.is_set():
                        raise InterruptedError('Operation stopped; reconnect and re-home')
                    if moving and time.monotonic() >= next_heartbeat:
                        self._send(b'~', cancelled)
                        next_heartbeat = time.monotonic()+0.25
                    chunk = self.ser.readline()
                    if not chunk:
                        continue
                    received += len(chunk)
                    self._buffer.extend(chunk)
                    if len(self._buffer)>4096:
                        raise IOError('Serial response too long')
                    while b'\n' in self._buffer:
                        raw, _, tail = self._buffer.partition(b'\n'); self._buffer = bytearray(tail)
                        fields = raw.decode('ascii','replace').strip().split(',')
                        if fields[0] == 'ERR':
                            raise FirmwareError(','.join(fields[1:]))
                        if fields[:2] == ['OK',expected]:
                            self._last_ok = time.monotonic()
                            return fields[2:]
                        if fields[0] == 'READY' and moving:
                            raise IOError('ESP32 reset during motion')
                        # Ignore boot chatter; never treat stale/unmatched OK as success.
                        if fields[0] == 'OK':
                            raise IOError('Unexpected serial response: '+','.join(fields))
                        junk.append(raw.decode('ascii','replace').strip())
                raise TimeoutError('No '+expected+' response; reconnect and re-home')
            except FirmwareError:
                if moving:
                    self.homed=False; self.position=None
                raise
            except TimeoutError as timed_out:
                # soft (read-only, machine standing still): resync the link and keep the session and homing.
                partial = bytes(self._buffer)
                resynced = soft and self._resync()
                if soft:
                    summary, detail = self._diagnose(expected, started, time.monotonic()-started, received, junk, partial, resynced)
                if resynced:
                    error = SensorTimeout('No '+expected+' reply; link resynchronised ('+summary+')')
                    error.detail = detail
                    raise error from None
                self._broken=True
                self.feed_hold()
                if soft:
                    raise TimeoutError(str(timed_out)+' ('+summary+')') from None
                raise
            except Exception:
                self._broken=True
                self.feed_hold()
                raise

    def _resync(self, timeout=1.0):
        """Drop old input, send PING and wait for its answer.

        The firmware answers in order, so anything that arrives before the PING answer is a late
        reply to an earlier command and is discarded. Returns False if the link does not answer.
        """
        self._resync_lines, self._resync_s = [], None
        try:
            self.ser.reset_input_buffer()
            self._buffer.clear()
            self._send(b'PING\n')
            started = time.monotonic()
            deadline = started + timeout
            while time.monotonic() < deadline:
                chunk = self.ser.readline()
                if not chunk:
                    continue
                self._buffer.extend(chunk)
                while b'\n' in self._buffer:
                    raw, _, tail = self._buffer.partition(b'\n'); self._buffer = bytearray(tail)
                    text = raw.decode('ascii', 'replace').strip()
                    if text.split(',')[:2] == ['OK', 'PONG']:
                        self._buffer.clear()
                        self._resync_s = time.monotonic() - started
                        return True
                    self._resync_lines.append(text)
                if len(self._buffer) > 4096:
                    self._buffer.clear()
        except Exception:
            return False
        return False

    BOOT_MARKERS = ('READY', 'rst:', 'ets ', 'boot:', 'configsip', 'load:', 'entry 0x')

    def _diagnose(self, expected, started, waited_s, received, junk, partial, resynced):
        """What did the link show while the reply was missing? Returns (short summary, detail line).

        nothing received   -> no byte at all: USB/serial stall or the ESP32 did not answer
        late reply         -> the reply arrived after the time limit (delay, not loss)
        corrupted data     -> bytes arrived but not a valid reply (cable, interference)
        ESP32 reset        -> boot message seen: the ESP32 restarted (brownout or watchdog) and is no longer homed
        PING unanswered    -> the link is dead (ESP32 hung, cable unplugged)"""
        seen = list(junk) + list(self._resync_lines)
        if partial:
            seen.append(partial.decode('ascii', 'replace').strip())
        seen = [line for line in seen if line]
        boot = [line for line in seen if line.startswith(self.BOOT_MARKERS) or 'rst:' in line]
        late = [line for line in self._resync_lines if line.startswith('OK,' + expected)]
        since = None if self._last_ok is None else started - self._last_ok
        facts = [f'waited {waited_s:.2f} s', f'{received} byte(s) received']
        if since is not None:
            facts.append(f'last good reply {since:.2f} s before the command')
        if self._resync_s is not None:
            facts.append(f'PING answered after {self._resync_s * 1000:.0f} ms')
        if seen:
            facts.append('data seen: ' + ' | '.join(repr(line[:60]) for line in seen[:5]))
        if boot:
            reason = re.search(r'rst:0x[0-9a-fA-F]+ \(([A-Z_0-9]+)\)', ' '.join(boot))
            if reason:
                facts.append('reset reason ' + reason.group(1))
            self.homed = False; self.position = None
            summary, cause = 'ESP32 reset', 'the ESP32 restarted (supply dip or watchdog); it is no longer homed, re-home before moving'
        elif not resynced:
            summary, cause = 'PING also unanswered', 'the link does not answer at all (ESP32 hung, cable or USB problem)'
        elif late:
            summary, cause = 'late reply', 'the reply arrived after the time limit: a delay in the ESP32 or USB, not a lost reply'
        elif received == 0 and not seen:
            summary, cause = 'nothing received', 'no byte came back, yet PING works: the command or reply was lost, or USB stalled'
        else:
            summary, cause = 'corrupted data', 'bytes arrived but not a valid reply: cable or interference'
        return summary, f'{cause}; ' + ', '.join(facts)

    def _position(self, fields):
        if len(fields)!=3:
            raise ValueError('Malformed position response')
        if fields==['NA','NA','UNHOMED']:
            self.homed=False; self.position=None
            return None
        x,z=map(float,fields[:2])
        if fields[2]!='HOMED' or not (math.isfinite(x) and math.isfinite(z) and 0<=x<=X_MAX and 0<=z<=Z_MAX):
            raise ValueError('Invalid reported position')
        self.homed=True; self.position=Position(x,z)
        return self.position

    def home(self, cancelled):
        if not self.motion_enabled:
            raise RuntimeError('Motion locked in config.h; complete bench checks first')
        self.homed=False; self.position=None
        try:
            p=self._position(self._ask('HOME','HOME',180,cancelled,True))
            if p is None: raise RuntimeError('Homing did not establish reference')
            return p
        except Exception:
            self.feed_hold(); raise

    def move_to(self, position, feed_mm_min, cancelled):
        if not self.homed or self.position is None:
            raise RuntimeError('Home required')
        if not (0<=position.x_mm<=X_MAX and 0<=position.z_mm<=Z_MAX and 1<=feed_mm_min<=MAX_FEED):
            raise ValueError('Target or feed outside configured limits')
        distance=math.hypot(position.x_mm-self.position.x_mm,position.z_mm-self.position.z_mm)
        timeout=max(10, distance*60/feed_mm_min*2+10)
        try:
            p=self._position(self._ask(f'MOVE,{position.x_mm:.4f},{position.z_mm:.4f},{feed_mm_min:.3f}', 'MOVE', timeout,cancelled,True))
            if p is None or math.hypot(p.x_mm-position.x_mm,p.z_mm-position.z_mm)>0.01:
                raise RuntimeError('Unexpected reported target position')
            return p
        except Exception:
            self.feed_hold(); raise

    def recover(self, axis, distance_mm, cancelled):
        if not self.motion_enabled:
            raise RuntimeError('Motion locked in config.h')
        if self.homed:
            raise RuntimeError('Homing bypass is only for an unhomed machine')
        if axis not in ('X', 'Z') or not (0.1 <= distance_mm <= RECOVERY_MAX_MM):
            raise ValueError('Homing bypass axis or distance out of range')
        self.homed=False; self.position=None
        try:
            timeout=max(10, distance_mm*60/RECOVERY_FEED*2+10)
            fields=self._ask(f'RECOVER,{axis},{distance_mm:.4f}', 'RECOVER', timeout,cancelled,True)
            if fields != ['NA','NA','UNHOMED']:
                raise RuntimeError('Unexpected homing bypass response')
        except Exception:
            self.feed_hold(); raise

    def get_status(self):
        p=self._position(self._ask('POS','POS'))
        return MachineStatus('Idle' if p is not None else 'Unhomed',p)

    def feed_hold(self):
        self.homed=False; self.position=None
        if self.ser is not None:
            self._send(b'!')

    def read_measurement(self):
        """MEASURE reply: OK,MEASURE,<sensor voltage U in V>,<pressure>,<temperature>.
        The ESP32 sends the raw voltage; it is converted to m/s here."""
        fields=self._ask('MEASURE','MEASURE', timeout=SENSOR_REPLY_TIMEOUT_S, soft=True)
        if len(fields)!=3:
            raise ValueError('Malformed measurement response')
        values=[None if field=='NA' else float(field) for field in fields]
        if values[0] is None or any(v is not None and not math.isfinite(v) for v in values):
            raise ValueError('Invalid measurement')
        voltage_v, pressure_pa, temperature_c = values
        return Measurement(voltage_to_speed(voltage_v), pressure_pa, temperature_c, voltage_v=voltage_v)

class FirmwareError(RuntimeError):
    """Explicit negative reply; no timeout or unacknowledged movement."""

class SharedSensor:
    """SensorPort facade; CustomESP32 owns the only open serial port."""
    def __init__(self, device): self.device=device
    def connect(self):
        if self.device.ser is None: raise RuntimeError('Connect shared ESP32 first')
    def disconnect(self): pass
    def sample(self): return self.device.read_measurement()
