"""The simulated flight controller as fly.py uses it: the SITL process, its settings by CLI,
and its MSP port. Standard library only.

Every aircraft has a run directory of its own, where the SITL keeps eeprom.bin, so its
settings survive between flights and never mix with another one's. The SITL's ports are
fixed, therefore one runs at a time:

  UDP 9002 / 9003   actuators out, sensors in (jsbsim_bridge.py)
  TCP 5761 (UART1)  MSP: sticks and status, from fly.py
  TCP 5762 (UART2)  MSP: the GPS
  TCP 5763 (UART3)  MSP: free for the Configurator
  TCP 5764 (UART4)  FBUS master: the ESC's telemetry
  TCP 5765 (UART5)  CRSF receiver, once a radio wanted telemetry (radio_link.py)
"""
import ctypes
import os
import socket
import subprocess
import threading
import time

import jsbsim_bridge as jb
import radio_link

HOST = "127.0.0.1"
MSP_UART, GPS_UART, CONFIGURATOR_UART, FBUS_UART, RADIO_UART = 1, 2, 3, 4, 5
MSP_STATUS, MSP_SET_RAW_RC, MSP_ACC_CALIBRATION = 101, 200, 205

# in the order of the bits (firmware: fc/runtime_config.c)
ARMING_FLAG_NAMES = (
    "NOGYRO", "FAILSAFE", "RXLOSS", "BADRX", "BOXFAILSAFE", "GOVERNOR", "CRASH", "THROTTLE", "ANGLE",
    "BOOTGRACE", "NOPREARM", "LOAD", "CALIB", "CLI", "NO_ARM_SWITCH", "BST", "MSP", "PARALYZE", "GPS",
    "RESCUE_SW", "RPMFILTER", "REBOOT_REQD", "DSHOT_BBANG", "NO_ACC_CAL", "MOTOR_PROTO", "SETUP",
    "BACKUPRX", "ARMSWITCH",
)
# the CLI has no status codes: a command it did not take shows in the text of its answer
REJECTED = (b"###ERROR", b"Invalid")
# features that older firmware has to be told of and newer ones no longer know: always there
RETIRED = ("feature GPS", "feature THRUST_VECTOR")


def uart_port(n):
    return 5760 + n


def connect(uart, timeout=3.0):
    return socket.create_connection((HOST, uart_port(uart)), timeout=timeout)


class MspStream:
    """Splits the MSP v1 replies out of a TCP stream."""

    def __init__(self):
        self.buf = b""

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b"$M")
            if i < 0:
                self.buf = self.buf[-1:]
                return
            self.buf = self.buf[i:]
            if len(self.buf) < 5 or len(self.buf) < 6 + self.buf[3]:
                return
            size, cmd = self.buf[3], self.buf[4]
            if self.buf[2:3] == b">":
                yield cmd, self.buf[5:5 + size]
            self.buf = self.buf[6 + size:]


def cli(uart, commands, timeout=3.0, end="save"):
    """Runs commands in the CLI, each up to its "# " prompt, then `end` -> those it rejected.
    end None: "save", but "exit" if it rejected any, so that nothing is stored then."""
    rejected = []
    with connect(uart) as s:
        s.settimeout(0.05)

        def until_prompt(seconds):
            out, deadline = b"", time.monotonic() + seconds
            while time.monotonic() < deadline and not out.endswith(b"\n# "):
                try:
                    data = s.recv(65536)
                    if not data:
                        break
                    out += data
                except socket.timeout:
                    pass
                except OSError:
                    break
            return out

        # a lone "#", then silence for longer than the firmware's guard time
        s.sendall(b"#")
        time.sleep(0.3)
        if b"CLI" not in until_prompt(timeout):
            raise RuntimeError("the flight controller did not open its CLI")
        for command in commands:
            s.sendall(command.encode() + b"\r\n")
            answer = until_prompt(timeout)
            if command not in RETIRED and any(word in answer for word in REJECTED):
                rejected.append(command)
        s.sendall(((end or ("exit" if rejected else "save")) + "\r\n").encode())
        until_prompt(1.0)
    return rejected


class PowerThrottling(ctypes.Structure):
    _fields_ = [(name, ctypes.c_uint32) for name in ("version", "control", "state")]


def raise_priority(proc=None):
    """Windows: high priority and full processor speed for this process or proc. The model and
    the flight controller hand over to each other all the time, and Windows saves power on
    programs without a window. Elsewhere raising the priority takes root: left alone."""
    if os.name != "nt":
        return
    kernel = ctypes.WinDLL("kernel32")
    kernel.GetCurrentProcess.restype = ctypes.c_void_p
    kernel.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    kernel.SetProcessInformation.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32]
    handle = int(proc._handle) if proc else kernel.GetCurrentProcess()
    # with few cores "above normal" only, or the browser would not get its turn
    kernel.SetPriorityClass(handle, 0x80 if (os.cpu_count() or 1) >= 4 else 0x8000)
    full_speed = PowerThrottling(1, 1, 0)            # execution speed: not throttled
    kernel.SetProcessInformation(handle, 4, ctypes.byref(full_speed), ctypes.sizeof(full_speed))


class JobLimits(ctypes.Structure):
    """JOBOBJECT_EXTENDED_LIMIT_INFORMATION"""
    _fields_ = [("process_time", ctypes.c_int64), ("job_time", ctypes.c_int64), ("flags", ctypes.c_uint32),
                ("min_set", ctypes.c_size_t), ("max_set", ctypes.c_size_t), ("active", ctypes.c_uint32),
                ("affinity", ctypes.c_size_t), ("priority", ctypes.c_uint32), ("scheduling", ctypes.c_uint32),
                ("io", ctypes.c_uint64 * 6), ("memory", ctypes.c_size_t * 4)]


def end_with_us(proc, _job=[]):
    """Windows: proc ends when this process does, however that happens. A SITL left behind would
    hold the ports, and no simulator could start again."""
    if os.name != "nt":
        return
    kernel = ctypes.WinDLL("kernel32")
    kernel.CreateJobObjectW.restype = ctypes.c_void_p
    kernel.SetInformationJobObject.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32]
    kernel.AssignProcessToJobObject.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    if not _job:                         # one for all; Windows closes it, and with it the SITL, at our end
        _job.append(kernel.CreateJobObjectW(None, None))
        limits = JobLimits(flags=0x2000)             # kill on job close
        kernel.SetInformationJobObject(_job[0], 9, ctypes.byref(limits), ctypes.sizeof(limits))
    kernel.AssignProcessToJobObject(_job[0], int(proc._handle))


def ports_taken():
    """Whether something else holds the SITL's fixed ports: another SITL, or another simulator."""
    try:
        connect(MSP_UART, timeout=0.3).close()
        return True
    except OSError:
        return False


class Stopped(Exception):
    """shutdown() came before the firmware was up."""


class Firmware:
    """The SITL process: configured once per run directory, and started again on the same
    configuration whenever it reboots (the SITL exits instead)."""
    patience = 30.0                      # s for a boot to come to an end, before it is killed

    def __init__(self, elf, rundir, commands):
        self.elf, self.rundir, self.commands = elf, rundir, commands
        self.proc = self.log = self.msp = self.gps = None
        self.radio = None                # CRSF UART, once a radio's telemetry was wanted
        self.radio_rate = None           # bytes/s of telemetry to set up at the next boot
        self.no_receiver = False         # this SITL was built without the CRSF receiver
        self.ready = False
        self.error = None
        self.stopping = False
        self._starting = threading.Lock()        # no process starts once shutdown() has begun
        self._thread = None

    @property
    def configured(self):
        return os.path.join(self.rundir, "configured")

    def forget(self):
        """Back to the aircraft's original settings at the next boot. Only this tool's own marker
        and the SITL's store go: the blackbox flash stays."""
        for name in ("configured", "eeprom.bin", "radio"):
            if os.path.exists(os.path.join(self.rundir, name)):
                os.remove(os.path.join(self.rundir, name))

    def boot(self):
        """Start in the background; `ready` once it can fly."""
        self.ready = False
        self._thread = threading.Thread(target=self._boot, name="sitl-boot", daemon=True)
        self._thread.start()

    def _boot(self):
        try:
            self.close()
            if not os.path.isfile(self.configured):
                self._configure()
            if self.radio_rate and self.radio_rate != self.radio_configured:
                self._add_radio()
            self._start("fly")
            self.msp = connect(MSP_UART)
            self.msp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.msp.setblocking(False)
            self.send(MSP_ACC_CALIBRATION)
            self.gps = jb.MspGpsFeeder(HOST, uart_port(GPS_UART), 10.0, say=lambda _: None)
            self.gps.connect(time.monotonic())
            if self.radio_configured:
                self.radio = connect(RADIO_UART)
                self.radio.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.radio.setblocking(False)
            self.ready = not self.stopping
        except Stopped:
            pass
        except Exception as e:            # shown in the page and on the console by the loop
            self.error = "%s: %s" % (type(e).__name__, e)

    def _launch(self, name):
        with self._starting:
            if self.stopping:
                raise Stopped
            self.log = open(os.path.join(self.rundir, name + ".log"), "w")
            self.proc = subprocess.Popen([self.elf], cwd=self.rundir, stdout=self.log, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL)
            end_with_us(self.proc)

    def _start(self, name):
        """Up to its MSP port."""
        self._launch(name)
        raise_priority(self.proc)
        deadline = time.monotonic() + 15.0
        while True:
            try:
                connect(MSP_UART, timeout=0.5).close()
                break
            except OSError:
                if self.proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("the SITL did not open its MSP port (see %s)"
                                       % os.path.join(self.rundir, name + ".log")) from None
                if self.stopping:
                    raise Stopped from None
                time.sleep(0.1)
        time.sleep(0.2)                   # it serves one client per port: let this one's end arrive

    def _configure(self):
        """First flight in this directory: defaults, then the aircraft's settings by CLI."""
        self._launch("defaults")
        self.proc.wait(self.patience)     # without an eeprom.bin it writes one and exits
        self.log.close()
        for command in self._cli("config", self.commands):
            print("CLI rejected:", command, flush=True)
        with open(self.configured, "w") as f:
            f.write("\n".join(self.commands) + "\n")

    def _cli(self, name, commands, end="save"):
        self._start(name)
        rejected = cli(CONFIGURATOR_UART, commands, end=end)
        self.proc.wait(15)                # save and exit both reboot
        self.log.close()
        return rejected

    def _add_radio(self):
        """The CRSF receiver on UART5. A SITL that was built without one refuses these; stored
        halfway they would leave it without any sticks."""
        if self._cli("radio", radio_link.firmware_commands(self.radio_rate), end=None):
            self.no_receiver = True
            return
        with open(self.radio_file, "w") as f:
            f.write("%d\n" % self.radio_rate)

    @property
    def radio_file(self):
        return os.path.join(self.rundir, "radio")

    @property
    def radio_configured(self):
        """Bytes/s of telemetry the stored settings send to a radio; None: no radio so far."""
        try:
            with open(self.radio_file) as f:
                return int(f.read())
        except (OSError, ValueError):
            return None

    def send(self, cmd, payload=b""):
        try:
            self.msp.send(jb.MspGpsFeeder._frame(cmd, payload))
        except OSError:
            pass                          # rebooting: the loop sees the process end

    def receive(self):
        try:
            return self.msp.recv(4096)
        except OSError:
            return b""

    @property
    def exited(self):
        return self.proc is not None and self.proc.poll() is not None

    def close(self):
        for connection in (self.msp, self.radio, self.gps and self.gps.sock):
            if connection:
                connection.close()
        self.msp = self.radio = self.gps = None
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        if self.log:
            self.log.close()
            self.log = None

    def again(self, radio_rate=None):
        """This firmware, not started yet."""
        new = Firmware(self.elf, self.rundir, self.commands)
        new.radio_rate, new.no_receiver = radio_rate, self.no_receiver
        return new

    def shutdown(self):
        """Nothing of this firmware runs any more afterwards. A boot may finish the step it is at:
        that can be the CLI saving the settings."""
        with self._starting:
            self.stopping = True
        if self._thread:
            self._thread.join(self.patience)
            if self._thread.is_alive() and self.proc and self.proc.poll() is None:
                self.proc.kill()          # it hangs
            self._thread.join()
        self.close()
