#!/usr/bin/env python3
"""Offline test suite for code.py — runs the real firmware on a desktop, no board required.

    python3 test_code.py            (from anywhere; exits non-zero on failure)

WHY THIS EXISTS
    The cue ring's firmware is hard to exercise on hardware: the board ends up bolted inside a
    closed end effector, its behaviour is timing-dependent, and the failure that matters most --
    a cue that does not fire, or one that latches ON -- is exactly the one you do not want to
    discover during an experiment.

HOW IT WORKS
    CircuitPython's modules (board, neopixel, digitalio, the ESP32 driver, the HTTP server,
    microcontroller.nvm) are stubbed in-process, and time.monotonic_ns is replaced with a virtual
    clock so a 2.5 s cue takes no real time and never flakes. code.py is then executed up to --
    but not including -- its `while True:` main loop, which leaves every function and every route
    handler callable directly.

    Nothing here is imported by the firmware, and this file is NEVER copied to the board.

WHAT IT DOES NOT COVER
    Anything physical: the flange wiring, the real ESP32, actual LED timing, current draw. It
    checks logic and state machines, not electrons. Bench-test with a jumper on D2 as well --
    see README.md.
"""
from __future__ import annotations

import os
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
FIRMWARE = os.path.join(HERE, "code.py")


# ---------------------------------------------------------------------------
# CircuitPython stubs, built in-process so this stays a single file
# ---------------------------------------------------------------------------
def install_stubs():
    board = types.ModuleType("board")
    for pin in ("D5", "D2", "D0", "D8", "A2", "SCL", "SDA", "ESP_CS", "ESP_BUSY", "ESP_RESET", "SCK", "MOSI", "MISO"):
        setattr(board, pin, pin)

    busio = types.ModuleType("busio")
    busio.SPI = lambda *a, **k: "spi"

    class UART:
        """A UART whose receive side is fed by the test (feed) and whose writes are recorded.
        on_write, if set, is called at each write -- used to check WHEN the ack goes out.
        Set busio.UART_FAILS = True to make opening it raise, like a pin the chip refuses."""

        def __init__(self, tx, rx, baudrate=9600, timeout=1):
            if busio.UART_FAILS:
                raise ValueError("Invalid pins")
            self.tx, self.rx, self.baudrate = tx, rx, baudrate
            self._rx = b""
            self.written = b""
            self.on_write = None

        def feed(self, data):
            self._rx += data

        @property
        def in_waiting(self):
            return len(self._rx)

        def read(self, n):
            data, self._rx = self._rx[:n], self._rx[n:]
            return data

        def write(self, data):
            if self.on_write:
                self.on_write()
            self.written += data
            return len(data)

        def take(self):
            out, self.written = self.written, b""
            return out

    busio.UART = UART
    busio.UART_FAILS = False
    busio.I2C = lambda scl, sda: ("i2c", scl, sda)

    analogio = types.ModuleType("analogio")

    class AnalogIn:
        """The FSR input: the test sets .value (0-65535). analogio.FAILS = True makes opening it raise."""

        def __init__(self, pin):
            if analogio.FAILS:
                raise ValueError("no ADC on that pin")
            self.pin, self.value = pin, 1000

    analogio.AnalogIn, analogio.FAILS = AnalogIn, False

    drv_mod = types.ModuleType("adafruit_drv2605")
    drv_mod.MODE_REALTIME = 5

    class DRV2605:
        """Records what the firmware drives: .writes lists every real-time value written.
        adafruit_drv2605.FAILS = True makes it raise, like a driver missing from the bus."""

        def __init__(self, i2c):
            if drv_mod.FAILS:
                raise ValueError("No I2C device at address: 0x5a")
            self.i2c, self.mode, self.erm, self.writes = i2c, None, False, []
            self._rt = 0

        def use_ERM(self):
            self.erm = True

        @property
        def realtime_value(self):
            return self._rt

        @realtime_value.setter
        def realtime_value(self, v):
            self._rt = v
            self.writes.append(v)

    drv_mod.DRV2605, drv_mod.FAILS = DRV2605, False

    digitalio = types.ModuleType("digitalio")

    class Direction:
        INPUT, OUTPUT = "in", "out"

    class Pull:
        UP, DOWN = "up", "down"

    class DigitalInOut:
        def __init__(self, pin):
            self.pin, self.direction, self.pull, self.value = pin, None, None, True

    digitalio.Direction, digitalio.Pull, digitalio.DigitalInOut = Direction, Pull, DigitalInOut

    neopixel = types.ModuleType("neopixel")
    neopixel.GRBW = "GRBW"

    class NeoPixel:
        """Enough of adafruit_pixelbuf to check what would be sent to the ring.

        Values are stored unscaled, as PixelBuf does — `brightness` is applied on the way out to
        the LEDs, which is exactly why the firmware does not scale colours itself.
        """

        def __init__(self, pin, n, brightness=1.0, auto_write=True, pixel_order=None):
            self.n, self.brightness = n, brightness
            self._buf = [(0, 0, 0, 0)] * n
            self.shows = 0

        def fill(self, c):
            self._buf = [tuple(c)] * self.n

        def show(self):
            self.shows += 1

        def __len__(self):
            return self.n

        def __getitem__(self, i):
            return self._buf[i]

        def __setitem__(self, i, v):
            self._buf[i] = tuple(v)

    neopixel.NeoPixel = NeoPixel

    microcontroller = types.ModuleType("microcontroller")
    microcontroller.nvm = bytearray(256)

    esp_pkg = types.ModuleType("adafruit_esp32spi")
    esp_pkg.__path__ = []
    esp_mod = types.ModuleType("adafruit_esp32spi.adafruit_esp32spi")
    esp_mod.WL_IDLE_STATUS = 0
    esp_mod.SOCKET_CLOSED = 0

    class ESP_SPIcontrol:
        def __init__(self, *a):
            self.status = 0
            self.firmware_version = b"1.7.4"
            self.MAC_address = b"\x01\x02\x03\x04\x05\x06"
            self.ip_address = b"\xc0\xa8\x04\x01"       # 192.168.4.1
            self.joined = None                          # set only by connect_AP
            self.sockets = {}                           # socket number -> state (0 = closed)

        def socket_status(self, n):
            return self.sockets.get(n, 0)

        def create_AP(self, ssid, password, channel=1):
            if not ssid or not password:
                raise RuntimeError("bad credentials")

        def connect_AP(self, ssid, password, timeout_s=10):
            self.joined = ssid          # recorded so any attempt to join another network (station mode) is visible

        def pretty_ip(self, ip):
            return ".".join(str(b) for b in ip)

    esp_mod.ESP_SPIcontrol = ESP_SPIcontrol
    sock_mod = types.ModuleType("adafruit_esp32spi.adafruit_esp32spi_socketpool")

    class SocketPool:
        def __init__(self, esp):
            self.esp = esp

    sock_mod.SocketPool = SocketPool

    http = types.ModuleType("adafruit_httpserver")

    class _QueryParams:
        def __init__(self, d):
            self._d = d

        def get(self, key, default=None):
            return self._d.get(key, default)

    class Request:
        def __init__(self, params=None):
            self.query_params = _QueryParams(params or {})

    class Response:
        def __init__(self, request, text):
            self.text = text

    class _Conn:
        def __init__(self, esp, n):
            self._socknum, self._esp = n, esp
            esp.sockets[n] = 4                          # established

        def close(self):
            self._esp.sockets[self._socknum] = 0

    class _Listen:
        def __init__(self, esp):
            self.esp, self.next = esp, 1

        def accept(self):
            conn = _Conn(self.esp, self.next)
            self.next += 1
            return conn, ("192.168.4.2", 50000)

    class Server:
        """Each poll() serves one request from `incoming`, ending it as the real server would:
        "ok" closes the connection, "reset" returns WITHOUT closing it (adafruit_httpserver on
        ECONNRESET / EAGAIN), "error" raises without closing it."""
        def __init__(self, pool, debug=False):
            self.routes = {}
            self.esp = pool.esp
            self.incoming = []

        def route(self, path, methods=None):
            def deco(fn):
                self.routes[path] = fn
                return fn
            return deco

        def start(self, ip, port=80):
            self._sock = _Listen(self.esp)

        def poll(self):
            if not self.incoming:
                return
            how = self.incoming.pop(0)
            conn, _ = self._sock.accept()
            if how == "ok":
                conn.close()
            elif how == "error":
                raise OSError("handler failed")

    http.Request, http.Response, http.Server = Request, Response, Server

    for name, mod in (
        ("board", board), ("busio", busio), ("digitalio", digitalio), ("neopixel", neopixel),
        ("microcontroller", microcontroller), ("adafruit_esp32spi", esp_pkg),
        ("analogio", analogio), ("adafruit_drv2605", drv_mod),
        ("adafruit_esp32spi.adafruit_esp32spi", esp_mod),
        ("adafruit_esp32spi.adafruit_esp32spi_socketpool", sock_mod),
        ("adafruit_httpserver", http),
    ):
        sys.modules[name] = mod
    esp_pkg.adafruit_esp32spi = esp_mod
    esp_pkg.adafruit_esp32spi_socketpool = sock_mod
    return microcontroller, Request


NVM, Request = install_stubs()

# Virtual clock: cues advance instantly and deterministically, so a 2.5 s duration costs nothing
# and the suite cannot flake on a slow machine.
CLOCK = {"ns": 0}
time.monotonic_ns = lambda: CLOCK["ns"]
time.sleep = lambda s: CLOCK.__setitem__("ns", CLOCK["ns"] + int(s * 1e9))


def advance(seconds):
    CLOCK["ns"] += int(seconds * 1e9)


with open(FIRMWARE) as f:
    SOURCE = f.read()
BODY = SOURCE[:SOURCE.index("while True:")]     # everything but the main loop


def load(ssid="KUKA_NEOPIXEL", password="testpassword"):
    """Boot the firmware fresh, as a power cycle would."""
    for key in ("CIRCUITPY_WIFI_SSID", "CIRCUITPY_WIFI_PASSWORD", "WIFI_MODE"):
        os.environ.pop(key, None)
    if ssid:
        os.environ["CIRCUITPY_WIFI_SSID"] = ssid
    if password:
        os.environ["CIRCUITPY_WIFI_PASSWORD"] = password
    mod = types.ModuleType("firmware")
    exec(compile(BODY, FIRMWARE, "exec"), mod.__dict__)
    return mod


def call(fw, route, **params):
    """Invoke an HTTP route handler and return its body."""
    return fw.server.routes[route](Request({k: str(v) for k, v in params.items()})).text


def trigger_on(fw):
    """Assert the trigger line and let the debouncer see it."""
    fw.cue_in.value = False                     # active-low: asserted pulls the pin down
    fw.poll_trigger()
    advance(0.010)
    fw.poll_trigger()


def trigger_off(fw):
    fw.cue_in.value = True
    fw.poll_trigger()
    advance(0.010)
    fw.poll_trigger()


RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"   {detail}" if detail else ""))


def section(title):
    print(f"\n{title}")


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
def test_access_point_only():
    section("Access point only — the board never joins another network")
    fw = load()
    check("hosts its own AP", fw.esp.joined is None)
    check("gateway is 192.168.4.1", fw.wifi_ip == "192.168.4.1", fw.wifi_ip)
    os.environ["WIFI_MODE"] = "client"
    fw2 = load()
    check("a stray WIFI_MODE is ignored", fw2.esp.joined is None)


def test_trigger_is_on_off_with_a_timer():
    section("The trigger is on/off with a timer — the whole behaviour")
    fw = load()
    call(fw, "/config", r=0, g=255, b=0, w=0, duration=1.0, pattern="solid")
    check("idle before the trigger", not fw.cue_active())
    trigger_on(fw)
    check("ON at the trigger", fw.cue_active() and fw._cue_color == (0, 255, 0, 0))
    trigger_off(fw)
    advance(0.5)
    fw.cue_service()
    check("stays on after the line drops — the board's timer owns it", fw.cue_active())
    advance(0.6)
    fw.cue_service()
    check("OFF when the timer expires", not fw.cue_active())
    check("ring left dark", all(fw.pixels[i] == (0, 0, 0, 0) for i in range(60)))
    check("fire count incremented", fw.fired == 1)

    for duration in (0.3, 1.0, 2.5):
        call(fw, "/config", duration=duration)
        call(fw, "/off")
        trigger_on(fw)
        trigger_off(fw)
        advance(duration - 0.05)
        fw.cue_service()
        still_on = fw.cue_active()
        advance(0.1)
        fw.cue_service()
        check(f"duration={duration}s: on before, off after", still_on and not fw.cue_active())


def test_colour_is_used_exactly_as_set():
    section("Colour is used exactly as set — no scaling surprises")
    fw = load()
    check("no per-cue intensity setting", "intensity" not in fw.cfg)
    call(fw, "/config", r=255, g=140, b=0, w=0, pattern="segment", segments=6, duration=5)
    trigger_on(fw)
    check("the configured colour is what runs", fw._cue_color == (255, 140, 0, 0), fw._cue_color)
    check("pattern and segments applied", fw._cue_pattern == "segment" and fw._cue_segments == 6)
    lit = sum(1 for i in range(60) if fw.pixels[i] != (0, 0, 0, 0))
    check("segment lights blocks, not the whole ring", 0 < lit < 60, f"{lit} of 60")
    body = call(fw, "/config")
    check("read-back is unrounded", "r=255" in body and "g=140" in body)


def test_brightness_is_uncapped_but_clamped():
    section("Brightness — the single scale, uncapped, the operator's call")
    fw = load()
    check("no MAX_BRIGHTNESS constant", not hasattr(fw, "MAX_BRIGHTNESS"))
    check("conservative 0.2 default", fw.cfg["brightness"] == 0.2)
    call(fw, "/config", brightness=1.0)
    check("reaches 1.0 — no firmware cap", fw.cfg["brightness"] == 1.0)
    check("applied to the ring", fw.pixels.brightness == 1.0)
    call(fw, "/config", brightness=2.5)
    check("clamped to the valid range at the top", fw.cfg["brightness"] == 1.0)
    call(fw, "/config", brightness=-1)
    check("and at the bottom", fw.cfg["brightness"] == 0.0)
    call(fw, "/config", brightness="banana")
    check("garbage keeps the previous value", fw.cfg["brightness"] == 0.0)


def test_settings_compose():
    section("One endpoint, and settings compose")
    fw = load()
    call(fw, "/config", r=10)
    check("one field alone",
          fw.cfg["r"] == 10 and fw.cfg["pattern"] == "flash" and fw.cfg["duration"] == 2.0)
    call(fw, "/config", pattern="chase", segments=8)
    check("more fields, earlier ones kept",
          fw.cfg["pattern"] == "chase" and fw.cfg["segments"] == 8 and fw.cfg["r"] == 10)
    call(fw, "/config", brightness=0.5, debounce_ms=12, mode="follow")
    check("board settings share the endpoint",
          fw.cfg["brightness"] == 0.5 and fw.cfg["debounce_ms"] == 12 and fw.cfg["mode"] == "follow")
    check("cue settings survived", fw.cfg["pattern"] == "chase" and fw.cfg["r"] == 10)
    body = call(fw, "/config")
    check("read-back shows both sections", "# cue" in body and "# board" in body)
    call(fw, "/config", pattern="disco")
    check("an unknown pattern is rejected", fw.cfg["pattern"] == "chase")


def test_persistence():
    section("Settings survive a power cycle")
    NVM.nvm[:] = bytearray(256)
    fw = load()
    call(fw, "/config", r=1, g=2, b=3, w=4, pattern="breathe", segments=9,
         duration=1.75, period=0.45, brightness=0.9, debounce_ms=15, mode="follow", save=1)
    fw2 = load()
    check("cue restored",
          (fw2.cfg["r"], fw2.cfg["g"], fw2.cfg["b"], fw2.cfg["w"]) == (1, 2, 3, 4)
          and fw2.cfg["pattern"] == "breathe" and fw2.cfg["segments"] == 9)
    check("timing restored", fw2.cfg["duration"] == 1.75 and fw2.cfg["period"] == 0.45)
    # brightness is one byte on the way to NVM, so expect ~0.4% quantisation, not equality
    check("brightness restored", abs(fw2.cfg["brightness"] - 0.9) < 0.005,
          f"{fw2.cfg['brightness']:.4f}")
    check("board settings restored", fw2.cfg["debounce_ms"] == 15 and fw2.cfg["mode"] == "follow")

    NVM.nvm[5] ^= 0xFF                          # corrupt one byte -> checksum fails
    fw3 = load()
    check("a corrupt record is rejected wholesale, not half-loaded",
          fw3.cfg["w"] == 255 and fw3.cfg["mode"] == "pulse")
    check("and the board still boots", fw3.server is not None)

    call(fw3, "/config", r=99, save=1)
    call(fw3, "/config", reset=1)
    check("reset clears NVM too", load().cfg["r"] == 0)


def test_flash_wear():
    section("Flash wear — a write only happens when something actually changed")
    NVM.nvm[:] = bytearray(256)
    fw = load()
    check("no writes at boot", fw.nvm_writes == 0)

    call(fw, "/config", r=42, save=1)
    check("first save writes once", fw.nvm_writes == 1)

    for _ in range(50):
        call(fw, "/config", save=1)
    check("50 identical saves cost ZERO further writes", fw.nvm_writes == 1,
          f"{fw.nvm_writes} writes")

    call(fw, "/config", r=43, save=1)
    check("a real change writes again", fw.nvm_writes == 2)

    call(fw, "/config", r=99)                   # changed, but not saved
    check("changing without save=1 does not write", fw.nvm_writes == 2)

    call(fw, "/config", reset=1)
    check("reset invalidates the record (one write)", fw.nvm_writes == 3)
    for _ in range(10):
        call(fw, "/config", reset=1)
    check("repeated resets cost nothing more", fw.nvm_writes == 3, f"{fw.nvm_writes} writes")

    check("/status reports the write count", "nvm_writes=" in call(fw, "/status"))
    check("real flash is reported as available", "nvm=available" in call(fw, "/status"))

    # The saved value must still be correct after all that skipping.
    call(fw, "/config", r=7, g=8, b=9, w=10, save=1)
    check("the record is still accurate after skipped saves",
          (load().cfg["r"], load().cfg["g"]) == (7, 8))


def test_survives_missing_nvm():
    section("A build with no NVM must still boot and cue")
    # The board this ships on HAS nvm (/status says so). This covers the failure mode, not the
    # probability: nvm_load() runs at module scope, before the trigger exists, so an unguarded
    # None here would stop code.py before poll_trigger() and the ring would never fire.
    real = sys.modules["microcontroller"]
    try:
        sys.modules["microcontroller"] = None       # `import microcontroller` -> ImportError
        fw = load()
        check("the board boots", fw.server is not None)
        check("falls back to a RAM buffer", not fw._nvm_is_flash)
        check("settings are still changeable", (call(fw, "/config", r=7) or True)
              and fw.cfg["r"] == 7)
        body = call(fw, "/config", save=1)
        check("save reports the truth, not a fake success", "RAM ONLY" in body, body.splitlines()[0])
        check("/status says it is not persistent", "RAM ONLY" in call(fw, "/status"))
        trigger_on(fw)
        check("and the wire still fires the cue", fw.cue_active())
        advance(2.1)
        fw.cue_service()
        check("which still times out", not fw.cue_active())
    finally:
        sys.modules["microcontroller"] = real


def test_wire_survives_wifi_failure():
    section("Wi-Fi down — the trigger must still work")
    NVM.nvm[:] = bytearray(256)
    fw = load(ssid=None, password=None)
    check("no HTTP server", fw.server is None)
    trigger_on(fw)
    check("the cue still runs", fw.cue_active() and fw._cue_color == (0, 0, 0, 255))
    advance(2.1)
    fw.cue_service()
    check("and still times out", not fw.cue_active())


def test_no_socket_leak():
    section("HTTP connections are always closed — no socket leak")
    fw = load()
    loop = SOURCE[SOURCE.index("while True:"):]
    check("the main loop closes leftovers after every poll", "close_accepted()" in loop)
    fw.server.incoming = ["ok", "reset", "error", "reset", "ok"]
    for _ in range(5):
        try:
            fw.server.poll()
        except OSError:
            pass
        finally:
            fw.close_accepted()
    open_now = [n for n, st in fw.esp.sockets.items() if st]
    check("no connection left open", not open_now, f"open: {open_now}")
    check("the leaked ones are counted", fw._reclaimed == 3, f"reclaimed {fw._reclaimed}")
    check("/status reports it", "connections_reclaimed=3" in call(fw, "/status"))


def test_trigger_details():
    section("Trigger polarity, debounce, retrigger, follow mode")
    fw = load()
    call(fw, "/config", debounce_ms=50)
    fw.cue_in.value = False
    fw.poll_trigger()
    advance(0.020)
    fw.poll_trigger()
    check("20 ms < 50 ms debounce: no fire", not fw.cue_active())
    advance(0.040)
    fw.poll_trigger()
    check("60 ms: fires", fw.cue_active())

    fw = load()
    fw.cue_in.value = True                      # idle for active-low
    fw.poll_trigger()
    call(fw, "/config", active_low=0)           # flipping polarity must not look like an edge
    fw.poll_trigger()
    advance(0.020)
    fw.poll_trigger()
    check("flipping polarity does not fire a spurious cue", not fw.cue_active())
    check("pull direction followed the setting", fw.cue_in.pull == "down", fw.cue_in.pull)
    # The pin was already HIGH when the polarity flipped, so under active-high it is already
    # "asserted" and there is no new edge -- that is the resync working. Go LOW, then HIGH.
    fw.cue_in.value = False
    fw.poll_trigger()
    advance(0.020)
    fw.poll_trigger()
    check("active-high: LOW is now idle", not fw.cue_active())
    fw.cue_in.value = True
    fw.poll_trigger()
    advance(0.020)
    fw.poll_trigger()
    check("active-high: fires on HIGH", fw.cue_active())

    fw = load()
    trigger_on(fw)
    deadline = fw._cue_until_ns
    trigger_off(fw)
    trigger_on(fw)
    check("retrigger=0: a second edge does not restart the cue", fw._cue_until_ns == deadline)

    fw = load()
    call(fw, "/config", mode="follow", duration=0.5)
    trigger_on(fw)
    advance(3.0)
    fw.cue_service()
    check("follow mode ignores duration while the line is held", fw.cue_active())
    trigger_off(fw)
    check("and stops on release", not fw.cue_active())

    fw = load()
    call(fw, "/config", enabled=0)
    trigger_on(fw)
    check("enabled=0 disarms the wire", not fw.cue_active())
    call(fw, "/cue")
    check("but /cue still works", fw.cue_active())


def test_patterns():
    section("Patterns render distinctly")
    fw = load()
    for pattern in fw.PATTERNS:
        call(fw, "/off")
        call(fw, "/config", r=0, g=0, b=0, w=200, pattern=pattern, segments=6,
             duration=5, period=1.0)
        call(fw, "/cue")            # fire directly: this test is about rendering, and driving
                                    # the wire here would need an edge per iteration
        # Every pattern must be lit at phase 0: a cue has to be visible the instant it fires.
        check(f"{pattern}: lit at phase 0 (crisp onset)",
              any(fw.pixels[i] != (0, 0, 0, 0) for i in range(60)))
        frames = []
        for _ in range(12):
            advance(0.08)
            fw.cue_service()
            frames.append(tuple(fw.pixels[i] for i in range(0, 60, 6)))
        distinct = len(set(frames))
        # Sample the lit count at a known ON phase; after an arbitrary number of frames the
        # two-state patterns may be in their off half.
        fw.cue_stop()
        call(fw, "/cue")
        lit = sum(1 for i in range(60) if fw.pixels[i] != (0, 0, 0, 0))
        if pattern == "solid":
            check("solid: never changes", distinct == 1, f"{distinct} distinct frames")
        elif pattern == "flash":
            check("flash: two states", distinct == 2, f"{distinct} distinct frames")
        elif pattern == "breathe":
            check("breathe: many levels", distinct > 3, f"{distinct} distinct frames")
        elif pattern == "chase":
            check("chase: a moving arc", 0 < lit <= fw.CHASE_LEN and distinct > 3,
                  f"{lit} lit, {distinct} frames")
        elif pattern == "segment":
            blocks = 0
            for i in range(60):
                on = fw.pixels[i] != (0, 0, 0, 0)
                prev = fw.pixels[i - 1] != (0, 0, 0, 0)
                if on and not prev:
                    blocks += 1
            check("segment: 6 evenly spaced blocks", blocks == 6 and 0 < lit < 60,
                  f"{blocks} blocks, {lit} of 60 lit")
        fw.cue_stop()


def test_cue_is_non_destructive():
    section("A cue restores whatever the ring was showing")
    fw = load()
    call(fw, "/set_color", r=10, g=20, b=30, w=40)
    call(fw, "/config", duration=0.5, pattern="flash", r=0, g=0, b=0, w=255)
    trigger_on(fw)
    check("the cue overrides the ring", fw.pixels[0] == (0, 0, 0, 255))
    advance(0.6)
    fw.cue_service()
    check("the previous colour comes back", fw.pixels[0] == (10, 20, 30, 40), fw.pixels[0])
    trigger_on(fw)
    call(fw, "/set_color", r=1, g=2, b=3, w=4)
    check("a manual command cancels the cue and wins",
          not fw.cue_active() and fw.pixels[0] == (1, 2, 3, 4))


def test_file_server_is_read_only():
    section("File access is read-only and refuses the credential")
    fw = load()
    fw._FS_ROOT = HERE + "/"                    # on the board, "/" IS the CIRCUITPY drive
    listing = call(fw, "/fs")
    check("lists code.py", "code.py" in listing)
    check("serves code.py", "POWER" in call(fw, "/fs/get", path="code.py"))
    check("refuses settings.toml", "credential" in call(fw, "/fs/get", path="settings.toml"))
    check("refuses traversal", "not allowed" in call(fw, "/fs/get", path="../../etc/passwd"))
    check("refuses absolute paths", "not allowed" in call(fw, "/fs/get", path="/etc/passwd"))
    check("refuses binaries", "text files" in call(fw, "/fs/get", path="lib/neopixel.mpy"))
    check("no write route exists",
          not any(r.startswith(("/fs/put", "/fs/upload", "/fs/write")) for r in fw.server.routes))


def test_led_test():
    section("/led_test walks every LED through red, green, blue, white, one at a time")
    fw = load()
    red, green, blue, white = (255, 0, 0, 0), (0, 255, 0, 0), (0, 0, 255, 0), (0, 0, 0, 255)

    def lit():
        return [(i, fw.pixels[i]) for i in range(60) if fw.pixels[i] != (0, 0, 0, 0)]

    t0 = CLOCK["ns"]
    call(fw, "/led_test", step=0.5)
    check("the handler returns at once (nothing sleeps)", CLOCK["ns"] == t0)
    check("starts on pixel 0, red, everything else dark", lit() == [(0, red)], lit())
    status = call(fw, "/status")
    check("/status reports the pixel and colour",
          "led_test_pixel=0" in status and "led_test_colour=red" in status)
    advance(0.3)
    fw.led_test_service()
    check("each colour holds for `step`", lit() == [(0, red)], lit())

    seen = [(0, red)]
    advance(0.2)                                # finish the first 0.5 s step
    for _ in range(60 * 4 - 1):
        fw.led_test_service()
        now = lit()
        if len(now) != 1:
            break
        seen.append(now[0])
        advance(0.5)
    check("exactly one LED lit at every step", len(seen) == 240, f"{len(seen)} single-LED steps")
    check("every LED shows red, green, blue, white, in order",
          seen == [(i, c) for i in range(60) for c in (red, green, blue, white)])
    fw.led_test_service()
    check("ends dark and idle after the last LED", not fw.led_test_active() and lit() == [], lit())
    check("/status goes back to idle", "led_test_pixel=-1" in call(fw, "/status"))

    call(fw, "/led_test", **{"from": 47, "to": 45, "step": 99})
    check("from/to in either order", lit() == [(45, red)], lit())
    check("step is clamped to 5 s", fw._lt_step_ns == 5_000_000_000, fw._lt_step_ns)

    call(fw, "/led_test", **{"from": 46, "to": 46, "step": 0.1, "loop": 1})
    cycle = []
    for _ in range(8):
        cycle.append(lit()[0])
        advance(0.1)
        fw.led_test_service()
    check("loop=1 keeps cycling one LED", cycle == [(46, c) for c in (red, green, blue, white)] * 2,
          cycle)
    call(fw, "/off")
    check("/off stops it and clears the ring", not fw.led_test_active() and lit() == [])

    call(fw, "/led_test")
    call(fw, "/set_color", w=9)
    advance(1.0)
    fw.led_test_service()
    check("/set_color stops it and wins", not fw.led_test_active() and fw.pixels[59] == (0, 0, 0, 9))
    call(fw, "/led_test")
    call(fw, "/segments", factor=2, colors="1,2,3.4,5,6")
    check("/segments stops it", not fw.led_test_active())

    call(fw, "/off")
    call(fw, "/config", r=0, g=0, b=0, w=255, pattern="solid", duration=0.5)
    call(fw, "/led_test", **{"from": 10, "to": 10, "loop": 1})
    trigger_on(fw)
    check("a wire cue stops the test and runs", fw.cue_active() and not fw.led_test_active())
    advance(0.6)
    fw.cue_service()
    fw.led_test_service()
    check("the ring is dark after the cue, not left on a test pixel", lit() == [], lit())
    trigger_off(fw)


def serial(fw, data):
    """Deliver bytes on the serial link, run one service pass, return what the board wrote."""
    fw.uart.feed(data)
    fw.serial_service()
    return fw.uart.take()


def test_serial_link():
    section("Serial link — commands from the ROS computer over RS-422")
    fw = load()
    check("UART opened on TX D0 / RX D8",
          fw.serial_state == "up" and (fw.uart.tx, fw.uart.rx) == ("D0", "D8"),
          f"{fw.serial_state} {getattr(fw.uart, 'tx', None)}/{getattr(fw.uart, 'rx', None)}")
    check("115200 baud", fw.uart.baudrate == 115200)
    check("PING -> PONG", serial(fw, b"PING\n") == b"PONG\n")
    check("lower case and CRLF are accepted", serial(fw, b"ping\r\n") == b"PONG\n")

    call(fw, "/config", r=0, g=0, b=0, w=255, duration=1.0, pattern="solid")
    shows_at_ack = []
    fw.uart.on_write = lambda: shows_at_ack.append(fw.pixels.shows)
    shows_before = fw.pixels.shows
    reply = serial(fw, b"CUE\n")
    fw.uart.on_write = None
    check("CUE fires the configured cue", fw.cue_active() and fw._cue_color == (0, 0, 0, 255))
    check("and answers ACK CUE 1", reply == b"ACK CUE 1\n", reply)
    check("the ack goes out only after the ring was shown",
          shows_at_ack and shows_at_ack[0] > shows_before, f"{shows_before} -> {shows_at_ack}")
    advance(1.1)
    fw.cue_service()
    check("and the board's timer ends it", not fw.cue_active())

    reply = serial(fw, b"CUE 255 0 0 0\n")
    check("CUE r g b w fires in that colour", fw._cue_color == (255, 0, 0, 0), fw._cue_color)
    check("counts on", reply == b"ACK CUE 2\n", reply)
    check("and leaves the settings' colour alone",
          (fw.cfg["r"], fw.cfg["g"], fw.cfg["b"], fw.cfg["w"]) == (0, 0, 0, 255))
    check("CUE while a cue runs restarts it, like /cue", serial(fw, b"CUE\n") == b"ACK CUE 3\n")

    check("OFF stops it", serial(fw, b"OFF\n") == b"ACK OFF\n" and not fw.cue_active())
    check("and the ring is dark", all(fw.pixels[i] == (0, 0, 0, 0) for i in range(60)))

    seg = b"SEG 4 255,255,255,255.0,0,0,0.0,255,0,0.0,0,0,0\n"
    check("SEG draws arcs like /segments", serial(fw, seg) == b"ACK SEG\n"
          and fw.pixels[0] == (255, 255, 255, 255) and fw.pixels[15] == (0, 0, 0, 0)
          and fw.pixels[30] == (0, 255, 0, 0) and fw.pixels[59] == (0, 0, 0, 0))
    after_serial = [fw.pixels[i] for i in range(60)]
    call(fw, "/segments", factor=4, colors="255,255,255,255.0,0,0,0.0,255,0,0.0,0,0,0")
    check("and draws exactly what /segments draws", after_serial == [fw.pixels[i] for i in range(60)])
    serial(fw, b"CUE\n")
    serial(fw, b"SEG 4 0,0,255,0\n")
    check("SEG stops a running cue", not fw.cue_active() and fw.pixels[0] == (0, 0, 255, 0))
    for bad in (b"SEG\n", b"SEG x 1,2,3\n", b"SEG 0 1,2,3\n", b"SEG 4\n"):
        reply = serial(fw, bad)
        check(f"ERR for {bad.strip().decode()!r}", reply.startswith(b"ERR"), reply)

    check("a command split across reads is joined",
          serial(fw, b"PI") == b"" and serial(fw, b"NG\n") == b"PONG\n")
    check("two commands in one read both run", serial(fw, b"PING\nPING\n") == b"PONG\nPONG\n")
    check("a blank line gets no reply", serial(fw, b"\n") == b"")

    for bad, why in ((b"CUE 1 2\n", "wrong count"), (b"CUE 300 0 0 0\n", "out of range"),
                     (b"CUE a b c d\n", "not numbers"), (b"HELLO\n", "unknown command")):
        reply = serial(fw, bad)
        check(f"ERR for {why}, and no cue", reply.startswith(b"ERR") and not fw.cue_active(), reply)

    reply = serial(fw, b"X" * 300)
    check("a runaway line is dropped with an error", reply == b"ERR line too long\n", reply)
    check("and the link still works after it", serial(fw, b"PING\n") == b"PONG\n")
    check("/status reports the link", "serial=up" in call(fw, "/status")
          and "serial_fired=4" in call(fw, "/status"))

    busio = sys.modules["busio"]
    busio.UART_FAILS = True
    try:
        fw = load()
    finally:
        busio.UART_FAILS = False
    check("no UART: the board still boots", fw.uart is None and fw.serial_state == "unavailable")
    fw.serial_service()
    trigger_on(fw)
    check("and the wire trigger still works", fw.cue_active())
    check("/status says so", "serial=unavailable" in call(fw, "/status"))


def test_serial_get_matches_wifi():
    section("Serial GET runs the same board functions as Wi-Fi")

    def get(fw, path):
        reply = serial(fw, ("GET " + path + "\n").encode()).decode()
        return reply

    def as_text(reply):
        assert reply.startswith("OK "), reply
        return reply[3:].rstrip("\n").replace("\t", "\n") + "\n"

    a, b = load(), load()
    for route, params, query in (
            ("/config", {"r": 0, "g": 255, "b": 0, "w": 0, "pattern": "segment", "duration": 1.2},
             "r=0&g=255&b=0&w=0&pattern=segment&duration=1.2"),
            ("/set_color", {"r": 10, "g": 20, "b": 30, "w": 40}, "r=10&g=20&b=30&w=40"),
            ("/segments", {"factor": 4, "colors": "0,255,0,0.0,0,0,0"}, "factor=4&colors=0%2C255%2C0%2C0.0%2C0%2C0%2C0"),
            ("/arcs", {"arcs": "52,15,0,255,0,0.20,5,255,0,255"}, "arcs=52%2C15%2C0%2C255%2C0%2C0.20%2C5%2C255%2C0%2C255"),
            ("/off", {}, ""),
            ("/cue", {}, ""),
            ("/led_test", {"from": 3, "to": 5, "step": 0.5}, "from=3&to=5&step=0.5")):
        wifi = call(a, route, **params)
        reply = get(b, route + ("?" + query if query else ""))
        check(f"GET {route} answers like Wi-Fi", as_text(reply) == wifi, repr(reply[:60]))
        check(f"GET {route} leaves the ring the same", [a.pixels[i] for i in range(60)] == [b.pixels[i] for i in range(60)])
    check("the settings changed the same way", a.cfg == b.cfg)
    status = as_text(get(b, "/status"))
    check("GET /status is the status text", "serial=up" in status and "led_test_pixel=3" in status)
    check("+ and %XX are decoded", b._unquote("a+b%2Cc") == "a b,c")
    for bad in ("/fs", "/fs/get?path=code.py", "/nope"):
        reply = get(b, bad)
        check(f"GET {bad} refused", reply.startswith("ERR"), reply)
    check("GET with no path refused", serial(b, b"GET\n").startswith(b"ERR"))


def test_haptics_and_fsr():
    section("Haptics and the force sensor — HAP / FSR on the serial link")
    fw = load()
    check("the driver is set up for an ERM, in real-time mode, at 0",
          fw.haptic_state == "up" and fw.drv.erm and fw.drv.mode == 5 and fw.drv.realtime_value == 0)
    check("I2C on SCL / SDA", fw.drv.i2c == ("i2c", "SCL", "SDA"))
    check("HAP 50 -> ACK HAP 50", serial(fw, b"HAP 50\n") == b"ACK HAP 50\n")
    check("and drives half strength (64 of 127)", fw.drv.realtime_value == 64, fw.drv.realtime_value)
    check("HAP 100 is the full 127", serial(fw, b"HAP 100\n") == b"ACK HAP 100\n" and fw.drv.realtime_value == 127)
    advance(0.4)
    fw.haptic_service()
    check("still running before the timeout", fw.haptic_pct == 100)
    serial(fw, b"HAP 100\n")
    advance(0.4)
    fw.haptic_service()
    check("a refresh keeps it running", fw.haptic_pct == 100)
    advance(0.2)
    fw.haptic_service()
    check("not refreshed for 0.5 s: back to 0 (the watchdog)", fw.haptic_pct == 0 and fw.drv.realtime_value == 0)
    serial(fw, b"HAP 30\n")
    check("HAP 0 stops it at once", serial(fw, b"HAP 0\n") == b"ACK HAP 0\n" and fw.drv.realtime_value == 0)
    for bad in (b"HAP\n", b"HAP 101\n", b"HAP -1\n", b"HAP x\n", b"HAP 1 2\n"):
        reply = serial(fw, bad)
        check(f"ERR for {bad.strip().decode()!r}", reply.startswith(b"ERR"), reply)
    check("a cue does not touch the motor", serial(fw, b"HAP 40\n") and serial(fw, b"CUE\n") == b"ACK CUE 1\n"
          and fw.haptic_pct == 40)
    check("nor does OFF (the ring only)", serial(fw, b"OFF\n") == b"ACK OFF\n" and fw.haptic_pct == 40)
    serial(fw, b"HAP 0\n")

    check("no stream before FSR", (fw.fsr_service(), fw.uart.take())[1] == b"")
    check("FSR 100 -> ACK FSR 100", serial(fw, b"FSR 100\n") == b"ACK FSR 100\n")
    fw.fsr.value = 12345
    serial(fw, b"HAP 60\n")
    lines = []
    for _ in range(10):
        fw.fsr_service()
        lines += fw.uart.take().decode().splitlines()
        advance(0.010)
    check("one sample per 10 ms", len(lines) == 10, len(lines))
    parts = [ln.split() for ln in lines]
    check("each is S <t_ms> <raw> <hap>", all(p[0] == "S" and len(p) == 4 for p in parts), lines[:2])
    check("raw is the ADC value, hap the strength at that sample",
          all(p[2] == "12345" and p[3] == "60" for p in parts))
    ts = [int(p[1]) for p in parts]
    check("t_ms steps by 10", all(b - a == 10 for a, b in zip(ts, ts[1:])), ts)
    advance(0.035)                                      # a 35 ms stall (a blocking ring update)
    fw.fsr_service()
    late = fw.uart.take().decode().split()
    fw.fsr_service()
    check("late: one sample now, no burst to catch up", late and fw.uart.take() == b"")
    advance(0.010)
    fw.fsr_service()
    nxt = fw.uart.take().decode().split()
    check("and the next 10 ms later", nxt and int(nxt[1]) - int(late[1]) == 10, (late, nxt))
    check("FSR 0 stops the stream", serial(fw, b"FSR 0\n") == b"ACK FSR 0\n"
          and (advance(0.02), fw.fsr_service(), fw.uart.take())[2] == b"")
    for bad in (b"FSR\n", b"FSR 201\n", b"FSR -5\n", b"FSR q\n"):
        reply = serial(fw, bad)
        check(f"ERR for {bad.strip().decode()!r}", reply.startswith(b"ERR"), reply)
    serial(fw, b"FSR 50\n")
    advance(0.0)
    fw.fsr_service()
    fw.uart.take()
    fw.uart.feed(b"PING\n")
    fw.serial_service()
    advance(0.020)
    fw.fsr_service()
    out = fw.uart.take().decode().splitlines()
    check("replies and samples share the link, line by line", out[0] == "PONG" and out[1].startswith("S "), out)
    st = call(fw, "/status")
    check("/status reports both", "haptic=up" in st and "fsr=up" in st and "fsr_rate=50" in st and "fsr_raw=12345" in st)

    drv_mod = sys.modules["adafruit_drv2605"]
    analogio = sys.modules["analogio"]
    drv_mod.FAILS, analogio.FAILS = True, True
    try:
        fw = load()
    finally:
        drv_mod.FAILS, analogio.FAILS = False, False
    check("no driver, no ADC: the board still boots", fw.drv is None and fw.fsr is None)
    check("HAP and FSR say why", serial(fw, b"HAP 10\n").startswith(b"ERR HAP: no haptic driver")
          and serial(fw, b"FSR 100\n").startswith(b"ERR FSR: no force sensor"))
    check("FSR 0 is still fine", serial(fw, b"FSR 0\n") == b"ACK FSR 0\n")
    check("and the cue link works", serial(fw, b"CUE\n") == b"ACK CUE 1\n")


def test_arcs():
    section("Arcs anywhere on the ring (/arcs, ARC)")
    fw = load()

    def ring(f):
        return [f.pixels[i] for i in range(60)]

    green, magenta = (0, 255, 0, 0), (255, 0, 255, 0)
    check("/arcs answers", call(fw, "/arcs", arcs="52,15,0,255,0,0") == "Arcs updated\n")
    lit = [i for i, c in enumerate(ring(fw)) if c != (0, 0, 0, 0)]
    check("an arc across pixel 59 wraps to pixel 0", lit == list(range(0, 7)) + list(range(52, 60)), lit)
    check("in its colour", all(fw.pixels[i] == green for i in lit))

    call(fw, "/arcs", arcs="0,30,0,255,0,0.10,5,255,0,255")
    check("a later arc paints over an earlier one", fw.pixels[9] == green and fw.pixels[10] == magenta
          and fw.pixels[14] == magenta and fw.pixels[15] == green and fw.pixels[30] == (0, 0, 0, 0))
    call(fw, "/arcs", arcs="7,1,1,2,3")
    check("RGB is padded to RGBW, and the rest of the ring goes dark",
          fw.pixels[7] == (1, 2, 3, 0) and sum(c != (0, 0, 0, 0) for c in ring(fw)) == 1)
    call(fw, "/arcs", arcs="0,60,0,0,0,9")
    check("one arc of 60 is the whole ring", all(c == (0, 0, 0, 9) for c in ring(fw)))
    call(fw, "/arcs")
    check("no arcs: the ring is dark", all(c == (0, 0, 0, 0) for c in ring(fw)))

    amber = (5, 1, 0, 0)                        # amber at brightness 0.02: (255, 96, 0) x 0.02, whole steps
    for k in (60, 50, 40, 30, 20, 10, 1):
        call(fw, "/arcs", arcs="0,60,5,1,0,0,{}".format(k))
        lit = [i for i, c in enumerate(ring(fw)) if c != (0, 0, 0, 0)]
        gaps = {(lit[(j + 1) % len(lit)] - lit[j]) % 60 for j in range(len(lit))} if len(lit) > 1 else set()
        check(f"k={k}: {k} pixels lit, each the full amber, evenly spaced",
              len(lit) == k and all(fw.pixels[i] == amber for i in lit) and (k == 1 or max(gaps) - min(gaps) <= 1),
              (lit, gaps))
    call(fw, "/arcs", arcs="45,15,0,255,0,0,5")
    check("k pixels of a short arc stay inside it", [i for i, c in enumerate(ring(fw)) if c != (0, 0, 0, 0)]
          == [46, 49, 52, 55, 58])
    before = ring(fw)
    for bad in ("60,5,1,1,1", "0,0,1,1,1", "0,61,1,1,1", "0,5,256,0,0", "0,5,1,1", "0,5,a,1,1",
                "0,5,1,1,1.70,1,1,1,1", "0,5,1,1,1,0,0", "0,5,1,1,1,0,6", "0,5,1,1,1,0,1,1"):
        reply = call(fw, "/arcs", arcs=bad)
        check(f"/arcs refuses {bad!r}, and the ring is unchanged", reply.startswith("ERR") and ring(fw) == before,
              reply)

    a, b = load(), load()
    call(a, "/arcs", arcs="52,15,0,255,0,0.20,5,255,0,255,0")
    check("ARC answers", serial(b, b"ARC 52,15,0,255,0,0 20,5,255,0,255,0\n") == b"ACK ARC\n")
    check("and draws exactly what /arcs draws", ring(a) == ring(b))
    serial(b, b"CUE\n")
    serial(b, b"ARC 0,15,0,0,255,0\n")
    check("ARC stops a running cue", not b.cue_active() and b.pixels[0] == (0, 0, 255, 0))
    reply = serial(b, b"ARC 0,99,1,1,1\n")
    check("a refused ARC names its command", reply.startswith(b"ERR ARC "), reply)
    check("a four-arc ARC fits in a line",
          len(b"ARC " + b" ".join(b"45,15,255,255,255,255" for _ in range(4))) < b.SERIAL_MAX_LINE)
    check("SEG still works after ARC", serial(b, b"SEG 4 0,0,0,7\n") == b"ACK SEG\n" and b.pixels[0] == (0, 0, 0, 7))


def test_surface_is_the_documented_one():
    section("The API surface is the documented one")
    fw = load()
    check("routes", sorted(fw.server.routes) ==
          ["/arcs", "/config", "/cue", "/fs", "/fs/get", "/led_test", "/off", "/segments", "/set_color",
           "/status"],
          sorted(fw.server.routes))
    body = call(fw, "/status")
    for field in ("trigger_pin_raw", "trigger_asserted", "trigger_debounced", "wire_fired",
                  "serial", "serial_fired", "haptic", "haptic_pct", "fsr", "fsr_rate", "fsr_raw",
                  "cue_active", "uptime_s", "nvm", "led_test_pixel", "led_test_colour"):
        check(f"/status reports {field}", field + "=" in body)
    # names that must not exist in the firmware: arming, stored profiles, a brightness cap and a
    # Wi-Fi mode switch are all deliberately absent from the design
    for absent in ("armed", "arm_seq", "profiles", "N_PROFILES", "_decode_select",
                   "MAX_BRIGHTNESS", "wifi_mode"):
        check(f"absent by design: {absent}", not hasattr(fw, absent))


def main():
    print("Cue ring firmware — offline tests")
    print(f"  {FIRMWARE}")
    for test in (
        test_access_point_only,
        test_trigger_is_on_off_with_a_timer,
        test_colour_is_used_exactly_as_set,
        test_brightness_is_uncapped_but_clamped,
        test_settings_compose,
        test_persistence,
        test_flash_wear,
        test_survives_missing_nvm,
        test_wire_survives_wifi_failure,
        test_no_socket_leak,
        test_trigger_details,
        test_patterns,
        test_cue_is_non_destructive,
        test_file_server_is_read_only,
        test_led_test,
        test_serial_link,
        test_serial_get_matches_wifi,
        test_arcs,
        test_haptics_and_fsr,
        test_surface_is_the_documented_one,
    ):
        NVM.nvm[:] = bytearray(256)             # each test starts from a blank board
        test()

    passed = sum(RESULTS)
    print("\n" + "=" * 62)
    print(f"{passed}/{len(RESULTS)} passed")
    return 0 if passed == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
