# End-effector cue ring — Metro M4 AirLift (CircuitPython)
#
# Drives the 60-LED RGBW NeoPixel ring on the apple-pluck end effector.
#
# ---------------------------------------------------------------------------------------------
# HOW IT WORKS
# ---------------------------------------------------------------------------------------------
# A CUE.               The board runs its configured cue for its configured duration, then stops.
#                      On and off with a timer. That is the whole behaviour.
#
# It arrives on either path; the ROS computer's `visual_cue.trigger` picks which:
#   SERIAL             The RS-422 link from the ROS computer, on the UART (TX D0, RX D8). One text
#                      command per line: CUE fires the cue and answers ACK CUE once the ring is
#                      lit. The same link carries the haptics (HAP) and the force sensor (FSR).
#   WI-FI              GET /cue on the board's own access point.
#
# SETTINGS (the API).  The board hosts its OWN Wi-Fi access point. Join it from a laptop or phone
#                      and set what the cue looks like -- colour, brightness, pattern, segments,
#                      duration, rate -- with /config. `save=1` keeps it across reboots.
#
# Each cue says WHEN (and optionally which colour); the board -- already configured by hand --
# decides the rest.
#
# A contact-closure input on D2 (CUE_PIN) remains from before the serial link. Nothing is wired
# to it; its pull-up keeps it idle.
#
# See README.md.

import os
import math
import time
import board
import busio
import struct
import analogio
import neopixel
from digitalio import DigitalInOut, Direction, Pull
from adafruit_esp32spi import adafruit_esp32spi
import adafruit_esp32spi.adafruit_esp32spi_socketpool as socketpool
from adafruit_httpserver import Server, Request, Response

# ---------------------------------------------------------------------------
# Physical facts -- these describe the wiring, not a preference
# ---------------------------------------------------------------------------
ORDER = neopixel.GRBW
PHYSICAL_LEDS = 60
LED_PIN = board.D5              # -> Pixel Shifter (3.3 V -> 5 V) -> ring DIN
CUE_PIN = board.D2              # contact-closure input, not wired (pins 9/10 carry the serial link)
UART_TX = board.D0              # -> MikroE RS485 3 Click RX (data into the click)
UART_RX = board.D8              # <- MikroE RS485 3 Click TX (data out of the click)
UART_BAUD = 115200
FSR_PIN = board.A2              # <- FSR divider: 3V3 -> FSR -> A2 -> 10 kohm -> GND (README, "Haptics and force sensor")
# The DRV2605L haptic driver is on the I2C bus (board.SCL / board.SDA), powered from the Metro's 3V3.

# ---------------------------------------------------------------------------
# !!! POWER --- READ BEFORE RAISING `brightness` !!!
# ---------------------------------------------------------------------------
# `brightness` (0.0-1.0, set over /config) scales the ring's current draw very nearly linearly.
# It is NOT capped in firmware: you are responsible for keeping it inside what the hardware can
# actually deliver. At brightness = 1.0, 60 SK6812 RGBW LEDs draw roughly:
#
#     w=255 only            60 x ~20 mA  ~= 1.2 A     <- the white channel is the cheap one
#     r=g=b=255, w=0        60 x ~60 mA  ~= 3.6 A
#     r=g=b=w=255           60 x ~80 mA  ~= 4.8 A     <- absolute worst case
#
# Multiply by `brightness` for the actual draw. Before raising it, check ALL of:
#
#   * the Tobsun 24 V->5 V converter's current rating (and its derating when warm);
#   * the 5 V wiring gauge down the flange bore -- several amps through thin wire means
#     voltage drop, heat, and colour shift at the far end of the ring;
#   * that 5 V is injected at ALL FOUR quarter-ring joints. Feeding 60 LEDs through one arc's
#     traces browns out the far end and overheats the near end;
#   * the temperature inside the closed casing box. The effector is handled by an animal, so
#     surface temperature is a subject-safety limit, not just an electronics one;
#   * how bright a cue actually needs to be. A cue is a signal, not illumination -- the ring is
#     centimetres from the subject's face, so the lowest brightness that reads reliably is the
#     right one.
#
# NEVER feed the ring from the Metro's own 5 V pin: it comes off the board regulator and cannot
# source anything like these currents.
#
# The default of 0.2 is a deliberately conservative starting point (~0.24 A on the default
# white-channel cue), not a measured limit for your build.

FRAME_MS = 33                   # ~30 fps for the continuous patterns
CHASE_LEN = max(1, PHYSICAL_LEDS // 8)
PATTERNS = ("flash", "solid", "breathe", "chase", "segment")
MODES = ("pulse", "follow")
OFF = (0, 0, 0, 0)

# ---------------------------------------------------------------------------
# Settings -- the cue's appearance and the board's behaviour, in one place
# ---------------------------------------------------------------------------
# Every field is independent and settable over /config; send any subset and the rest is
# unchanged. This is the whole configurable surface of the board.
DEFAULTS = {
    # --- what the cue looks like ---
    "r": 0, "g": 0, "b": 0, "w": 255,   # colour; w is the dedicated white channel
    "pattern": "flash",                 # flash | solid | breathe | chase | segment
    "segments": 4,                      # lit blocks, for the "segment" pattern
    "duration": 2.0,                    # seconds the cue runs after a trigger
    "period": 0.5,                      # seconds per full cycle -> 2 Hz

    # --- how the board behaves ---
    "brightness": 0.2,                  # 0..1 -- scales the whole ring. READ THE POWER NOTE
                                        # ABOVE before raising this.
    "mode": "pulse",                    # pulse : the trigger starts a cue of `duration`
                                        # follow: the cue runs while the line is held
    "active_low": True,                 # shorting X76 1-2 pulls the pin to GND;
                                        # the pull-up then makes "idle" = HIGH, so an
                                        # unplugged connector reads as "no cue"
    "debounce_ms": 5,
    "retrigger": False,                 # True = a new edge restarts an in-flight cue
    "enabled": True,                    # False = ignore the wire entirely
}
cfg = dict(DEFAULTS)

# ---------------------------------------------------------------------------
# Pixels
# ---------------------------------------------------------------------------
# auto_write=False -> writes are buffered until an explicit pixels.show().
# pixel_order is the WIRE order; colours are always passed as (R, G, B, W).
pixels = neopixel.NeoPixel(
    LED_PIN, PHYSICAL_LEDS, brightness=cfg["brightness"],
    auto_write=False, pixel_order=ORDER,
)
pixels.fill(OFF)
pixels.show()

# Boot indicator: two short dim flashes, before anything that can fail or hang, so you can
# confirm from outside a closed effector that the board came up and the ring is wired.
for _ in range(2):
    pixels.fill((0, 0, 0, 40))
    pixels.show()
    time.sleep(0.12)
    pixels.fill(OFF)
    pixels.show()
    time.sleep(0.12)

# ---------------------------------------------------------------------------
# Persistence -- microcontroller.nvm
# ---------------------------------------------------------------------------
# NVM is used INSTEAD of a config file because writing to the filesystem would require
# storage.remount() in boot.py, which makes CIRCUITPY read-only to the host computer -- see
# README. NVM has neither that cost nor that risk. Not every build exposes it, so every access
# is guarded: without NVM the board still works, settings just revert to defaults on reset.
_NVM_MAGIC = 0xC9
_NVM_VER = 5
_NVM_FMT = "<BB" "BBBB" "BBBB" "HHB"
# magic, ver | r, g, b, w | brightness, flags, debounce, segments | dur_cs, per_cs, pattern
# The round trip quantises: brightness is one byte (~0.4% steps) and duration/period are
# centiseconds (10 ms steps). Far finer than anything that matters here, but a value read back
# after a save will not be bit-identical to what you sent.
_NVM_LEN = struct.calcsize(_NVM_FMT) + 1        # +1 checksum

nvm_writes = 0                  # actual flash writes this power-up; reported by /status so a
                                # script that saves too eagerly is visible rather than silent

# microcontroller.nvm is present on this board (confirmed: /status reports nvm=available), and on
# every current CircuitPython build for it. The fallback below is NOT hedging about that -- it is
# there because this runs at MODULE SCOPE, before the trigger is set up. If `nvm` were ever None,
# an unguarded `_nvm[0:16]` would raise here and code.py would stop before poll_trigger() exists,
# so the board would fire no cue at all. Falling back to a RAM buffer costs two lines and means
# the save/load functions below have no conditionals in them at all: they always work, and the
# only difference is whether the values outlive a reboot.
try:
    import microcontroller
    _nvm = microcontroller.nvm
    _nvm_is_flash = _nvm is not None and len(_nvm) >= _NVM_LEN
except Exception:
    _nvm_is_flash = False
if not _nvm_is_flash:
    _nvm = bytearray(_NVM_LEN)  # settings still work; they just do not survive a power cycle


def _nvm_pack():
    flags = ((1 if cfg["enabled"] else 0)
             | (2 if cfg["active_low"] else 0)
             | (4 if cfg["retrigger"] else 0)
             | (8 if cfg["mode"] == "follow" else 0))
    blob = struct.pack(
        _NVM_FMT, _NVM_MAGIC, _NVM_VER,
        cfg["r"], cfg["g"], cfg["b"], cfg["w"],
        int(cfg["brightness"] * 255), flags, cfg["debounce_ms"], cfg["segments"],
        min(int(cfg["duration"] * 100), 65535), min(int(cfg["period"] * 100), 65535),
        PATTERNS.index(cfg["pattern"]),
    )
    return blob + bytes([sum(blob) & 0xFF])


def nvm_save():
    """Persist the settings.

    A write to microcontroller.nvm is an erase+program of a flash row, and the SAMD51's flash is
    rated for a finite number of those (~25k cycles; check your datasheet). Two things keep that
    a non-issue:

      * saving is NEVER automatic -- this is called only from /config?save=1;
      * an identical save costs nothing. Re-saving the same settings, or a script that calls
        save=1 in a loop, compares equal here and returns without touching flash.

    So the cycle count only advances when the stored settings actually change.
    """
    global nvm_writes
    blob = _nvm_pack()
    if bytes(_nvm[0:_NVM_LEN]) == blob:
        return True                     # already stored -- no erase, no wear
    _nvm[0:_NVM_LEN] = blob
    nvm_writes += 1
    return True


def nvm_load():
    """Overlay the saved settings onto cfg. True only if a valid record was found."""
    blob = bytes(_nvm[0:_NVM_LEN])
    if blob[0] != _NVM_MAGIC or blob[1] != _NVM_VER:
        return False
    if (sum(blob[:-1]) & 0xFF) != blob[-1]:
        return False
    (_, _, r, g, b, w, bright, flags, deb, seg,
     dur, per, pat) = struct.unpack(_NVM_FMT, blob[:-1])
    if pat >= len(PATTERNS):
        return False                    # reject the WHOLE record rather than load half of it
    cfg.update({
        "r": r, "g": g, "b": b, "w": w,
        "brightness": min(bright / 255.0, 1.0),
        "pattern": PATTERNS[pat], "segments": max(1, min(seg, PHYSICAL_LEDS // 2)),
        "duration": max(dur / 100.0, 0.05), "period": max(per / 100.0, 0.02),
        "debounce_ms": max(deb, 1),
        "enabled": bool(flags & 1), "active_low": bool(flags & 2),
        "retrigger": bool(flags & 4), "mode": "follow" if flags & 8 else "pulse",
    })
    return True


def nvm_clear():
    global nvm_writes
    if _nvm[0] == 0:
        return True                     # already invalid -- do not wear flash to re-zero it
    _nvm[0:1] = b"\x00"                 # wiping the magic byte invalidates the record
    nvm_writes += 1
    return True


_nvm_loaded = nvm_load()
pixels.brightness = cfg["brightness"]

# ---------------------------------------------------------------------------
# Cue engine -- non-blocking
# ---------------------------------------------------------------------------
# Driven from the main loop by cue_service(); no handler ever sleeps. That is what lets a cue
# animate while the HTTP server stays responsive, and why the wire trigger's latency is the
# debounce time regardless of network traffic.
_cue_until_ns = 0                       # 0 = idle; -1 = run until stopped ("follow" mode)
_cue_start_ns = 0
_cue_period_ns = 1
_cue_color = OFF
_cue_pattern = "flash"
_cue_segments = 4
_cue_frame_ns = 0
_cue_step = -1
_cue_restore = None                     # ring contents to put back when the cue ends


def cue_active():
    return _cue_until_ns != 0


def _snapshot():
    return [pixels[i] for i in range(PHYSICAL_LEDS)]


def _restore(snap):
    for i in range(PHYSICAL_LEDS):
        pixels[i] = snap[i]
    pixels.show()


def _scaled(c, k):
    return (int(c[0] * k), int(c[1] * k), int(c[2] * k), int(c[3] * k))


def _render(phase):
    """Draw one frame. phase is 0.0-1.0 through the current cycle."""
    if _cue_pattern == "solid":
        pixels.fill(_cue_color)
    elif _cue_pattern == "breathe":
        # Starts at FULL and dips, rather than starting dark and fading up. A cue has to be
        # visible the instant it fires; a rise-first breathe would delay perceived onset by half
        # a period (0.6 s at the default rate), which is exactly the thing the wire is precise
        # about. Every pattern is lit at phase 0 for the same reason.
        pixels.fill(_scaled(_cue_color, 0.5 + 0.5 * math.cos(2 * math.pi * phase)))
    elif _cue_pattern == "chase":
        pixels.fill(OFF)
        head = int(phase * PHYSICAL_LEDS)
        for i in range(CHASE_LEN):
            pixels[(head + i) % PHYSICAL_LEDS] = _cue_color
    elif _cue_pattern == "segment":
        # N lit blocks evenly spaced around the ring, flashing together. Visually distinct from
        # a full-ring flash at a glance, which is the point of having it at all.
        pixels.fill(OFF)
        if phase < 0.5:
            n = max(1, _cue_segments)
            block = max(1, PHYSICAL_LEDS // (2 * n))
            for k in range(n):
                start = (k * PHYSICAL_LEDS) // n
                for j in range(block):
                    pixels[(start + j) % PHYSICAL_LEDS] = _cue_color
    else:                                       # "flash"
        pixels.fill(_cue_color if phase < 0.5 else OFF)
    pixels.show()


def cue_start(spec, follow=False):
    """Run a cue spec. follow=True means 'until cue_stop()', ignoring the spec's duration."""
    global _cue_until_ns, _cue_start_ns, _cue_period_ns, _cue_color
    global _cue_pattern, _cue_segments, _cue_frame_ns, _cue_step, _cue_restore
    led_test_stop()                     # a cue always wins over the LED test; stopping it first
                                        # also keeps a test frame out of the snapshot below
    now = time.monotonic_ns()
    if not cue_active():
        _cue_restore = _snapshot()      # snapshot the pre-cue ring, never a cue frame
    # The colour is used exactly as set. Scaling happens once, in pixels.brightness, so the
    # values you configure are the values that come back from /status -- no rounding surprises.
    _cue_color = (spec["r"], spec["g"], spec["b"], spec["w"])
    _cue_segments = max(1, min(int(spec["segments"]), PHYSICAL_LEDS // 2))
    _cue_pattern = spec["pattern"] if spec["pattern"] in PATTERNS else "flash"
    _cue_period_ns = max(int(spec["period"] * 1_000_000_000), 20_000_000)    # floor 20 ms
    _cue_until_ns = -1 if follow else now + int(max(spec["duration"], 0.01) * 1_000_000_000)
    _cue_start_ns = now
    _cue_frame_ns = now
    _cue_step = 0
    _render(0.0)


def cue_stop(restore=True):
    global _cue_until_ns, _cue_restore, _cue_step
    if not cue_active():
        return
    _cue_until_ns = 0
    _cue_step = -1
    if restore and _cue_restore is not None:
        _restore(_cue_restore)
    _cue_restore = None


def cue_service():
    """Advance the animation. Call every pass of the main loop."""
    global _cue_frame_ns, _cue_step
    if not cue_active():
        return
    now = time.monotonic_ns()
    if _cue_until_ns > 0 and now >= _cue_until_ns:
        cue_stop()
        return
    if _cue_pattern == "solid":
        return                                  # nothing to animate
    phase = ((now - _cue_start_ns) % _cue_period_ns) / _cue_period_ns
    if _cue_pattern == "flash" or _cue_pattern == "segment":
        step = 0 if phase < 0.5 else 1          # two states -- redraw on the boundary only
        if step == _cue_step:
            return
        _cue_step = step
    else:                                       # breathe / chase -- fixed frame rate
        if now - _cue_frame_ns < FRAME_MS * 1_000_000:
            return
        _cue_frame_ns = now
    _render(phase)


# ---------------------------------------------------------------------------
# LED test -- walk every pixel through red, green, blue, white   (/led_test)
# ---------------------------------------------------------------------------
# One pixel lit at a time, each colour held for `step` seconds, everything else dark. It is the
# right tool for a ring that is partly dark, for two reasons:
#
#   * it draws ONE LED's current, so a pixel that stays dark here is not the supply sagging under
#     load -- it is a data joint, a dead LED, or an arc with no 5 V/GND of its own;
#   * /status reports led_test_pixel while it runs, so the index where the ring goes dark is a
#     number you read, not a count you make by eye.
#
# Non-blocking like the cue engine: led_test_service() steps it from the main loop. Anything else
# that drives the ring -- a cue, /off, /set_color, /segments -- stops it.
LED_TEST_COLOURS = (("red", (255, 0, 0, 0)), ("green", (0, 255, 0, 0)),
                    ("blue", (0, 0, 255, 0)), ("white", (0, 0, 0, 255)))
_lt_pixel = -1                          # -1 = idle
_lt_colour = 0                          # index into LED_TEST_COLOURS
_lt_first = 0
_lt_last = PHYSICAL_LEDS - 1
_lt_step_ns = 250_000_000
_lt_next_ns = 0
_lt_loop = False


def led_test_active():
    return _lt_pixel >= 0


def _lt_draw():
    pixels.fill(OFF)
    pixels[_lt_pixel] = LED_TEST_COLOURS[_lt_colour][1]
    pixels.show()
    print("led_test: pixel {} {}".format(_lt_pixel, LED_TEST_COLOURS[_lt_colour][0]))


def led_test_start(first, last, step_s, loop):
    global _lt_pixel, _lt_colour, _lt_first, _lt_last, _lt_step_ns, _lt_next_ns, _lt_loop
    cue_stop(restore=False)
    _lt_first, _lt_last, _lt_loop = first, last, loop
    _lt_step_ns = int(step_s * 1_000_000_000)
    _lt_pixel, _lt_colour = first, 0
    _lt_next_ns = time.monotonic_ns() + _lt_step_ns
    _lt_draw()


def led_test_stop(clear=True):
    global _lt_pixel
    if _lt_pixel < 0:
        return
    _lt_pixel = -1
    if clear:
        pixels.fill(OFF)
        pixels.show()


def led_test_service():
    """Advance the LED test. Call every pass of the main loop."""
    global _lt_pixel, _lt_colour, _lt_next_ns
    if _lt_pixel < 0:
        return
    now = time.monotonic_ns()
    if now < _lt_next_ns:
        return
    _lt_next_ns = now + _lt_step_ns     # timed from now: a slow pass cannot queue a burst of steps
    _lt_colour += 1
    if _lt_colour == len(LED_TEST_COLOURS):
        _lt_colour = 0
        _lt_pixel += 1
        if _lt_pixel > _lt_last:
            if not _lt_loop:
                led_test_stop()
                print("led_test: done")
                return
            _lt_pixel = _lt_first
    _lt_draw()


# ---------------------------------------------------------------------------
# Hardwired trigger -- debounced edge detection
# ---------------------------------------------------------------------------
cue_in = DigitalInOut(CUE_PIN)
cue_in.direction = Direction.INPUT

_trig_state = False                     # debounced logical level ("asserted")
_trig_raw = False
_trig_since_ns = 0
fired = 0                               # wire-triggered cue count, echoed by /status


def trigger_asserted():
    return (not cue_in.value) if cfg["active_low"] else cue_in.value


def apply_polarity():
    """(Re)configure the input pull and resync the debouncer.

    Called at boot and whenever active_low changes over HTTP -- resyncing matters, otherwise
    flipping the polarity would look like an edge and fire a spurious cue.
    """
    global _trig_state, _trig_raw, _trig_since_ns
    cue_in.pull = Pull.UP if cfg["active_low"] else Pull.DOWN
    _trig_state = _trig_raw = trigger_asserted()
    _trig_since_ns = time.monotonic_ns()


def poll_trigger():
    global _trig_state, _trig_raw, _trig_since_ns, fired
    raw = trigger_asserted()
    now = time.monotonic_ns()

    if raw != _trig_raw:                        # level changed -- restart the debounce window
        _trig_raw = raw
        _trig_since_ns = now
        return
    if raw == _trig_state:
        return
    if now - _trig_since_ns < cfg["debounce_ms"] * 1_000_000:
        return

    _trig_state = raw                           # debounced edge
    if not cfg["enabled"]:
        return
    if raw:
        follow = cfg["mode"] == "follow"
        if follow or cfg["retrigger"] or not cue_active():
            fired += 1
            cue_start(cfg, follow=follow)       # on, then off after `duration`. That is all the
                                                # wire does -- it carries no colour, only timing.
    elif cfg["mode"] == "follow":
        cue_stop()


apply_polarity()
print("Cue input on {} (active {}), mode={}, nvm={}".format(
    CUE_PIN, "low" if cfg["active_low"] else "high", cfg["mode"],
    "restored" if _nvm_loaded else ("available" if _nvm else "UNAVAILABLE")))

# ---------------------------------------------------------------------------
# Serial link -- RS-422 from the ROS computer   (UART: TX = D0, RX = D8)
# ---------------------------------------------------------------------------
# The RS-422 pairs through the media flange land on a MikroE RS485 3 Click, whose UART side is
# wired to D0 (board TX) and D8 (board RX). This is the wired control path from ROS, and the
# channel the pressure sensor and haptics will share: each new function is one more entry in
# SERIAL_COMMANDS.
#
# One ASCII command per line, '\n'-terminated (a trailing '\r' is ignored); one reply line each:
#
#   CUE             run the configured cue                         -> ACK CUE <n>
#   CUE r g b w     run it in this colour; settings unchanged      -> ACK CUE <n>
#   OFF             stop any cue and LED test, ring dark           -> ACK OFF
#   SEG f colors    static arcs, exactly as /segments?factor=f&colors=colors -> ACK SEG
#   ARC s,n,r,g,b,w[,k] ...  static arcs anywhere, one argument each, exactly as
#                   /arcs?arcs=s,n,r,g,b,w.s,n,...: n pixels from pixel s   -> ACK ARC
#   PING            link check                                     -> PONG
#   HAP pct         haptic strength 0-100 %, held HAPTIC_TIMEOUT_S -> ACK HAP <pct>
#   FSR rate        stream force samples at rate/s (0 stops)       -> ACK FSR <rate>, then S lines
#   GET /route?q    any board route the Wi-Fi API has (not /fs)    -> OK <its text, lines joined by tabs>
#                   e.g. GET /status, GET /config?r=0&g=255&b=0&w=0, GET /led_test?from=0&to=59
#                   -- the same function the HTTP route runs, so every test works on either path
#   anything else                                                  -> ERR <reason>
#
# CUE behaves like /cue: it always fires, restarting a cue already running. ACK CUE is written
# AFTER cue_start() has called pixels.show(), so the ack's arrival on the computer marks the moment
# the ring lit, plus about 1 ms on the wire at 115200 baud.
#
# Like Wi-Fi, a failure here is not fatal: if the UART cannot be opened, the board carries on
# with the D2 trigger and the access point.
SERIAL_MAX_LINE = 256           # longer than any command (a 4-arc SEG or ARC is ~70-80); a line past this is dropped
uart = None
serial_state = "unavailable"
serial_fired = 0                # serial-triggered cue count, echoed by /status
_serial_buf = b""

try:
    uart = busio.UART(UART_TX, UART_RX, baudrate=UART_BAUD, timeout=0)
    serial_state = "up"
    print("Serial link on TX {} / RX {} at {} baud".format(UART_TX, UART_RX, UART_BAUD))
except Exception as e:
    print("Serial link unavailable: {}".format(e))


def _serial_reply(text):
    try:
        uart.write((text + "\n").encode())
    except Exception as e:
        print("Serial write failed: {}".format(e))


def _serial_cue(args):
    global serial_fired
    spec = cfg
    if args:
        if len(args) != 4:
            return "ERR CUE takes no values or exactly 4 (r g b w)"
        try:
            rgbw = [int(a) for a in args]
        except ValueError:
            return "ERR colour values must be integers"
        if min(rgbw) < 0 or max(rgbw) > 255:
            return "ERR colour values must be 0-255"
        spec = dict(cfg)                # a copy: this cue's colour never touches the settings
        spec.update({"r": rgbw[0], "g": rgbw[1], "b": rgbw[2], "w": rgbw[3]})
    cue_start(spec)                     # the ring is lit when this returns
    serial_fired += 1
    return "ACK CUE {}".format(serial_fired)


def _serial_off(args):
    cue_stop(restore=False)
    led_test_stop(clear=False)
    pixels.fill(OFF)
    pixels.show()
    return "ACK OFF"


def _serial_seg(args):
    if len(args) != 2:
        return "ERR SEG takes a factor and a colour list"
    try:
        factor = int(args[0])
    except ValueError:
        return "ERR SEG factor must be an integer"
    if not 1 <= factor <= PHYSICAL_LEDS:
        return "ERR SEG factor must be 1-{}".format(PHYSICAL_LEDS)
    draw_segments(factor, args[1])      # defined with the /segments route below; same drawing
    return "ACK SEG"


def _serial_arc(args):
    bad = draw_arcs(args)               # defined with the /arcs route below; same drawing
    return "ERR ARC " + bad if bad else "ACK ARC"


def _serial_ping(args):
    return "PONG"


SERIAL_ROUTES = ("/config", "/cue", "/status", "/set_color", "/segments", "/arcs", "/off", "/led_test")


def _unquote(text):
    """Decode a URL query component: '+' is a space, %XX a byte."""
    text = text.replace("+", " ")
    out, i = bytearray(), 0
    while i < len(text):
        if text[i] == "%" and i + 2 < len(text):
            try:
                out.append(int(text[i + 1:i + 3], 16))
                i += 3
                continue
            except ValueError:
                pass
        out.extend(text[i].encode())
        i += 1
    return out.decode()


def _serial_get(args):
    """Run a board route exactly as Wi-Fi would. /fs is left out: a file read would stall the loop."""
    if len(args) != 1:
        return "ERR GET takes one path, e.g. GET /status"
    path, _, query = args[0].partition("?")
    if path not in SERIAL_ROUTES:
        return "ERR GET: no route {} (routes: {})".format(path, " ".join(SERIAL_ROUTES))
    params = {}
    for part in query.split("&"):
        if part:
            key, _, value = part.partition("=")
            params[_unquote(key)] = _unquote(value)
    text = dict(ROUTES)[path](_SerialRequest(params))    # ROUTES is defined with the HTTP routes below
    return "OK " + "\t".join(text.rstrip("\n").split("\n"))


# ---------------------------------------------------------------------------
# Haptics and the force sensor -- the apple's ERM motor and FSR, both on the serial link
# ---------------------------------------------------------------------------
# HAPTICS. A coin ERM motor in the apple, driven by a DRV2605L in real-time playback: the ROS computer
# sends the strength it wants (HAP 0-100 %), the driver holds it until the next HAP. It never runs
# unattended: a HAP that is not refreshed within HAPTIC_TIMEOUT_S falls back to 0, so a dead link,
# a crashed experiment or an unplugged adapter can never leave the motor buzzing. ROS refreshes it
# several times a second while guiding.
#
# THE FORCE SENSOR. An FSR in the apple, read on A2 through a divider from the same 3V3 the ADC uses
# (so a dip on that rail -- the motor starting -- moves the divider and the reference together). FSR
# <rate> starts a stream of samples, one line each, sent between replies:
#
#     S <t_ms> <raw> <hap>     t_ms = the board's clock [ms] at the sample, raw = AnalogIn.value
#                              (0-65535), hap = the haptic strength [%] driven AT that sample
#
# so every sample says whether the motor was running when it was taken: a buzz leaking into the
# force reading can be measured and masked offline.
HAPTIC_TIMEOUT_S = 0.5          # a HAP not refreshed within this falls back to 0
FSR_RATE_MAX = 200              # samples/s; at 100/s the stream is ~2 kB/s of the link's ~11.5 kB/s
RTP_FULL = 127                  # the DRV2605L's real-time value at 100 % (signed format, ERM forward)

drv = None
haptic_state = "unavailable"
haptic_pct = 0
_haptic_deadline_ns = 0
try:
    import adafruit_drv2605     # lib/adafruit_drv2605.mpy, from the CircuitPython library bundle
    drv = adafruit_drv2605.DRV2605(busio.I2C(board.SCL, board.SDA))
    drv.use_ERM()
    drv.realtime_value = 0
    drv.mode = adafruit_drv2605.MODE_REALTIME
    haptic_state = "up"
    print("Haptic driver (DRV2605L) up, real-time mode")
except Exception as e:
    drv = None
    print("Haptics unavailable: {}".format(e))

fsr = None
fsr_state = "unavailable"
fsr_rate = 0                    # samples/s while streaming; 0 = not streaming
_fsr_period_ns = 0
_fsr_next_ns = 0
try:
    fsr = analogio.AnalogIn(FSR_PIN)
    fsr_state = "up"
except Exception as e:
    print("Force sensor input unavailable: {}".format(e))


def haptic_set(pct):
    """Drive the motor at pct % (0 = off). Never raises: the cue and the link must outlive a driver fault."""
    global haptic_pct
    haptic_pct = pct
    if drv is None:
        return
    try:
        drv.realtime_value = (pct * RTP_FULL + 50) // 100
    except Exception as e:
        print("Haptic write failed: {}".format(e))


def haptic_service():
    """The watchdog: a HAP not refreshed in time falls back to 0. Call every pass of the main loop."""
    if haptic_pct and time.monotonic_ns() >= _haptic_deadline_ns:
        haptic_set(0)


def _serial_hap(args):
    global _haptic_deadline_ns
    if len(args) != 1:
        return "ERR HAP takes one strength, 0-100 (%)"
    try:
        pct = int(args[0])
    except ValueError:
        return "ERR HAP strength must be an integer"
    if not 0 <= pct <= 100:
        return "ERR HAP strength must be 0-100"
    if drv is None:
        return "ERR HAP: no haptic driver ({})".format(haptic_state)
    _haptic_deadline_ns = time.monotonic_ns() + int(HAPTIC_TIMEOUT_S * 1e9)
    haptic_set(pct)
    return "ACK HAP {}".format(pct)


def _serial_fsr(args):
    global fsr_rate, _fsr_period_ns, _fsr_next_ns
    if len(args) != 1:
        return "ERR FSR takes one rate, 0-{} (samples/s; 0 stops)".format(FSR_RATE_MAX)
    try:
        rate = int(args[0])
    except ValueError:
        return "ERR FSR rate must be an integer"
    if not 0 <= rate <= FSR_RATE_MAX:
        return "ERR FSR rate must be 0-{}".format(FSR_RATE_MAX)
    if fsr is None and rate:
        return "ERR FSR: no force sensor input ({})".format(fsr_state)
    fsr_rate = rate
    _fsr_period_ns = 1000000000 // rate if rate else 0
    _fsr_next_ns = time.monotonic_ns()
    return "ACK FSR {}".format(rate)


def fsr_service():
    """Take and send a sample when one is due. Late (a blocking ring update): take it now, and keep
    the next one on the grid rather than bursting to catch up -- t_ms says when each was taken."""
    global _fsr_next_ns
    if not fsr_rate or uart is None:
        return
    now = time.monotonic_ns()
    if now < _fsr_next_ns:
        return
    _fsr_next_ns += _fsr_period_ns
    if _fsr_next_ns <= now:
        _fsr_next_ns = now + _fsr_period_ns
    try:
        raw = fsr.value
    except Exception as e:
        print("Force sensor read failed: {}".format(e))
        return
    _serial_reply("S {} {} {}".format(now // 1000000, raw, haptic_pct))


SERIAL_COMMANDS = {
    "CUE": _serial_cue,
    "OFF": _serial_off,
    "SEG": _serial_seg,
    "ARC": _serial_arc,
    "PING": _serial_ping,
    "GET": _serial_get,
    "HAP": _serial_hap,
    "FSR": _serial_fsr,
}


def serial_handle(line):
    """Run one command line and return the reply text (None for a blank line)."""
    parts = line.split()
    if not parts:
        return None
    handler = SERIAL_COMMANDS.get(parts[0].upper())
    if handler is None:
        return "ERR unknown command: " + parts[0]
    return handler(parts[1:])


def serial_service():
    """Read whatever has arrived and run every complete line. Call every pass of the main loop."""
    global _serial_buf
    if uart is None:
        return
    waiting = uart.in_waiting
    if not waiting:
        return
    data = uart.read(waiting)
    if not data:
        return
    _serial_buf += data
    while b"\n" in _serial_buf:
        raw, _serial_buf = _serial_buf.split(b"\n", 1)
        try:
            line = raw.decode().strip()
        except Exception:
            _serial_reply("ERR not text")
            continue
        reply = serial_handle(line)
        if reply:
            _serial_reply(reply)
    if len(_serial_buf) > SERIAL_MAX_LINE:
        _serial_buf = b""               # no newline in sight: drop it rather than grow forever
        _serial_reply("ERR line too long")


# ---------------------------------------------------------------------------
# HTTP route handlers
# ---------------------------------------------------------------------------
# Defined unconditionally, registered further down only if the Wi-Fi stack came up. Nothing
# here sleeps -- every handler returns immediately and lets the main loop do the animation.

class _SerialRequest:
    """A serial GET, shaped like the HTTP Request the route handlers read: only .query_params.get."""

    def __init__(self, params):
        self.query_params = self
        self._params = params

    def get(self, name, default=None):
        return self._params.get(name, default)


def _reply(request, text):
    """A route handler's answer: the text itself for a serial GET, an HTTP Response otherwise."""
    return text if isinstance(request, _SerialRequest) else Response(request, text)


def _int(request, name, default, lo=0, hi=255):
    """Query param as int, clamped. Bad input falls back to the default, never raises."""
    try:
        return min(hi, max(lo, int(request.query_params.get(name, default))))
    except (TypeError, ValueError):
        return default


def _float(request, name, default, lo, hi):
    try:
        return min(hi, max(lo, float(request.query_params.get(name, default))))
    except (TypeError, ValueError):
        return default


def _bool(request, name, default):
    v = request.query_params.get(name)
    if v is None:
        return default
    return v.strip().lower() in ("1", "true", "yes", "on")


def _choice(request, name, default, allowed):
    v = request.query_params.get(name)
    return v if v in allowed else default


def _given(request, *names):
    """True if any of these query params was actually supplied."""
    return any(request.query_params.get(n) is not None for n in names)


CUE_FIELDS = ("r", "g", "b", "w", "pattern", "segments", "duration", "period")
BOARD_FIELDS = ("brightness", "mode", "active_low", "debounce_ms", "retrigger", "enabled")


def cfg_text(note=""):
    return ((note + "\n") if note else "") + (
        "# cue\nr={r}\ng={g}\nb={b}\nw={w}\n"
        "pattern={pattern}\nsegments={segments}\nduration={duration}\nperiod={period}\n"
        "# board\nbrightness={brightness}\nmode={mode}\nactive_low={active_low}\n"
        "debounce_ms={debounce_ms}\nretrigger={retrigger}\nenabled={enabled}\n"
    ).format(**cfg) + "nvm={}\n".format("available" if _nvm_is_flash else "RAM ONLY (not persistent)")


# --- /config : read or change EVERYTHING -------------------------------------
# The whole configurable surface of the board, in one place. Send any subset of the fields;
# the rest is unchanged. This is how you set what a cue looks like -- join the board's access
# point from a laptop or phone and call it.
#
#   http://192.168.4.1/config
#   http://192.168.4.1/config?r=0&g=255&b=0&w=0&pattern=segment&segments=6
#   http://192.168.4.1/config?duration=1.2&period=0.3
#   http://192.168.4.1/config?save=1        keep it across reboots
#   http://192.168.4.1/config?reset=1       back to the defaults in this file
def configure(request: Request):
    note = ""
    if _bool(request, "reset", False):
        cfg.clear()
        cfg.update(DEFAULTS)
        nvm_clear()
        pixels.brightness = cfg["brightness"]
        apply_polarity()
        return _reply(request, cfg_text("reset to defaults, NVM cleared"))

    if _given(request, *CUE_FIELDS):
        cfg["r"] = _int(request, "r", cfg["r"])
        cfg["g"] = _int(request, "g", cfg["g"])
        cfg["b"] = _int(request, "b", cfg["b"])
        cfg["w"] = _int(request, "w", cfg["w"])
        cfg["pattern"] = _choice(request, "pattern", cfg["pattern"], PATTERNS)
        cfg["segments"] = _int(request, "segments", cfg["segments"], 1, PHYSICAL_LEDS // 2)
        cfg["duration"] = _float(request, "duration", cfg["duration"], 0.05, 300.0)
        cfg["period"] = _float(request, "period", cfg["period"], 0.02, 10.0)

    if _given(request, *BOARD_FIELDS):
        was_active_low = cfg["active_low"]
        # Not capped -- see the POWER note at the top of this file. Raising this is the
        # operator's decision, and it is the one setting that can damage hardware.
        cfg["brightness"] = _float(request, "brightness", cfg["brightness"], 0.0, 1.0)
        cfg["mode"] = _choice(request, "mode", cfg["mode"], MODES)
        cfg["debounce_ms"] = _int(request, "debounce_ms", cfg["debounce_ms"], 1, 200)
        cfg["active_low"] = _bool(request, "active_low", cfg["active_low"])
        cfg["retrigger"] = _bool(request, "retrigger", cfg["retrigger"])
        cfg["enabled"] = _bool(request, "enabled", cfg["enabled"])
        pixels.brightness = cfg["brightness"]
        pixels.show()
        if cfg["active_low"] != was_active_low:
            apply_polarity()

    if _bool(request, "save", False):
        nvm_save()
        note = "saved to NVM" if _nvm_is_flash else "saved to RAM ONLY -- no NVM on this build"
    return _reply(request, cfg_text(note))


# --- /cue : run the configured cue now, without the wire ---------------------
# What the trigger does, on demand -- for checking a setting looks right before you walk away.
#   http://192.168.4.1/cue
def fire_cue(request: Request):
    cue_start(cfg)
    return _reply(request, "firing the configured cue ({}s)\n".format(cfg["duration"]))


# --- /set_color : solid colour on the whole ring ----------------------------
def set_color(request: Request):
    cue_stop(restore=False)             # a manual command wins over an in-flight cue
    led_test_stop(clear=False)          # ...and over the LED test
    color = (_int(request, "r", 0), _int(request, "g", 0),
             _int(request, "b", 0), _int(request, "w", 0))
    pixels.fill(color)
    pixels.show()
    return _reply(request, "Set to {}\n".format(color))


# --- /segments : static arcs (not a timed cue -- use pattern=segment for that)
#   http://<board>/segments?factor=4&colors=255,0,0,0.0,255,0,0.0,0,255,0.0,0,0,255
def set_multi_segments(request: Request):
    draw_segments(_int(request, "factor", 1, 1, PHYSICAL_LEDS), request.query_params.get("colors", ""))
    return _reply(request, "Segments updated\n")


def draw_segments(factor, colors_str):
    """Static arcs, shared by /segments and the serial SEG command: `factor` equal arcs, coloured in
    order by colors_str ("r,g,b[,w].r,g,b[,w]..."). Stops any cue or LED test first."""
    cue_stop(restore=False)
    led_test_stop(clear=False)
    factor = max(1, min(int(factor), PHYSICAL_LEDS))
    pixels.fill(OFF)
    if colors_str:
        seg_size = PHYSICAL_LEDS // factor      # truncates: a factor that does not divide 60
                                                # leaves the remaining pixels dark
        for i, part in enumerate(colors_str.split(".")):
            if i >= factor:
                break
            try:
                c = [int(v) for v in part.split(",")]
                if len(c) == 3:                 # auto-pad RGB -> RGBW
                    c.append(0)
                for p in range(i * seg_size, (i + 1) * seg_size):
                    pixels[p] = (c[0], c[1], c[2], c[3])
            except Exception as e:
                print("Segment error:", e)
                continue
    pixels.show()


# --- /arcs : static arcs anywhere on the ring --------------------------------
# Each arc is "s,n,r,g,b[,w[,k]]": n pixels (1-60) from pixel s (0-59), counting up in data order and
# wrapping past pixel 59 to pixel 0, in that colour. k (1-n, default n) lights only k of those pixels,
# spread evenly: a FAINTER cue that keeps its hue. At a low brightness (0.02) a colour has only a few
# whole steps per channel, so dimming it by intensity turns amber red, then off; dimming it by how many
# pixels light keeps every lit pixel the full colour. Arcs are separated by "." here and by spaces in
# the serial ARC command. The rest of the ring is dark; where two arcs overlap the later one shows.
# The board knows pixels only: which pixels face which direction is worked out on the ROS computer
# (sinthlab_bringup/helpers/ring_map.py), so an arc can sit anywhere, whatever A7 is at the start.
#   http://<board>/arcs?arcs=52,15,0,255,0,0              pixels 52-59 and 0-6 green
#   http://<board>/arcs?arcs=0,8,255,0,255,0.30,8,0,255,0,0
#   http://<board>/arcs?arcs=0,60,255,96,0,0,20           amber on 20 pixels, every third one
def set_arcs(request: Request):
    raw = request.query_params.get("arcs", "")
    bad = draw_arcs(raw.split(".") if raw else [])
    return _reply(request, "ERR " + bad + "\n" if bad else "Arcs updated\n")


def parse_arcs(specs):
    """[(first, count, (r, g, b, w), lit), ...] from ["s,n,r,g,b[,w[,k]]", ...], or the reason one is refused (a str)."""
    arcs = []
    for spec in specs:
        try:
            v = [int(x) for x in spec.split(",")]
        except ValueError:
            return "arc {!r}: values must be integers".format(spec)
        if len(v) == 5:                     # auto-pad RGB -> RGBW
            v.append(0)
        if len(v) == 6:                     # every pixel of the arc lights
            v.append(v[1])
        if len(v) != 7:
            return "arc {!r}: takes s,n,r,g,b or s,n,r,g,b,w or s,n,r,g,b,w,k".format(spec)
        if not 0 <= v[0] < PHYSICAL_LEDS:
            return "arc {!r}: first pixel must be 0-{}".format(spec, PHYSICAL_LEDS - 1)
        if not 1 <= v[1] <= PHYSICAL_LEDS:
            return "arc {!r}: length must be 1-{}".format(spec, PHYSICAL_LEDS)
        if min(v[2:6]) < 0 or max(v[2:6]) > 255:
            return "arc {!r}: colour values must be 0-255".format(spec)
        if not 1 <= v[6] <= v[1]:
            return "arc {!r}: pixels lit must be 1 to the arc's length".format(spec)
        arcs.append((v[0], v[1], tuple(v[2:6]), v[6]))
    return arcs


def draw_arcs(specs):
    """Static arcs, shared by /arcs and the serial ARC command. Returns None once drawn, or the reason the
    request was refused; a refused request changes nothing on the ring. Stops any cue or LED test first."""
    arcs = parse_arcs(specs)
    if isinstance(arcs, str):
        return arcs
    cue_stop(restore=False)
    led_test_stop(clear=False)
    pixels.fill(OFF)
    for first, count, colour, lit in arcs:
        for i in range(lit):                # lit of count, evenly: the centre of each of lit equal parts
            pixels[(first + (2 * i + 1) * count // (2 * lit)) % PHYSICAL_LEDS] = colour
    pixels.show()
    return None


# --- /off : clear the ring and cancel any running cue -----------------------
def set_off(request: Request):
    cue_stop(restore=False)
    led_test_stop(clear=False)
    pixels.fill(OFF)
    pixels.show()
    return _reply(request, "NeoPixels are now OFF\n")


# --- /led_test : light each LED red, green, blue, white, one at a time -------
# Finds where a partly-dark ring stops. Watch the ring and read led_test_pixel from /status when
# it goes dark: that index is the fault. The ring is 4 arcs of 15 -- pixels 0-14, 15-29, 30-44,
# 45-59, in data order. /off stops the test.
#   http://192.168.4.1/led_test                         all 60, 0.25 s per colour (~1 minute)
#   http://192.168.4.1/led_test?from=43&to=48&step=1    slowly, across the joint into the last arc
#   http://192.168.4.1/led_test?from=46&to=46&loop=1    hold one LED cycling while you probe it
def led_test(request: Request):
    first = _int(request, "from", 0, 0, PHYSICAL_LEDS - 1)
    last = _int(request, "to", PHYSICAL_LEDS - 1, 0, PHYSICAL_LEDS - 1)
    if last < first:
        first, last = last, first
    step = _float(request, "step", 0.25, 0.05, 5.0)
    loop = _bool(request, "loop", False)
    led_test_start(first, last, step, loop)
    return _reply(request, (
        "LED test: pixels {}-{}, red/green/blue/white, {} s each{}\n"
        "watch the ring; /status shows led_test_pixel; /off stops it\n"
    ).format(first, last, step, ", looping" if loop else ""))


# --- /status : what is the board doing? First stop when a cue "does not work"
def status(request: Request):
    return _reply(request, cfg_text() + (
        "# state\nleds={}\npatterns={}\nip={}\n"
        "cue_active={}\nwire_fired={}\nserial={}\nserial_fired={}\nnvm_writes={}\n"
        "trigger_pin_raw={}\ntrigger_asserted={}\ntrigger_debounced={}\n"
        "led_test_pixel={}\nled_test_colour={}\n"
        "haptic={}\nhaptic_pct={}\nfsr={}\nfsr_rate={}\nfsr_raw={}\n"
        "nvm_restored_at_boot={}\nuptime_s={:.1f}\nconnections_reclaimed={}\n"
    ).format(
        PHYSICAL_LEDS, ",".join(PATTERNS), wifi_ip,
        cue_active(), fired, serial_state, serial_fired, nvm_writes,
        cue_in.value, trigger_asserted(), _trig_state,
        _lt_pixel, LED_TEST_COLOURS[_lt_colour][0] if led_test_active() else "-",
        haptic_state, haptic_pct, fsr_state, fsr_rate, fsr.value if fsr is not None else "-",
        _nvm_loaded, time.monotonic_ns() / 1e9, _reclaimed,
    ))


# ---------------------------------------------------------------------------
# Read-only file access
# ---------------------------------------------------------------------------
# Deliberately READ-ONLY. Serving files needs nothing special; WRITING them would require
# storage.remount() in boot.py, which makes CIRCUITPY read-only to the host computer and puts a
# boot-time failure between you and a working board. See README.
# settings.toml is refused: it holds the Wi-Fi credential.
_FS_ROOT = "/"                  # the CIRCUITPY drive root; every call below is explicitly
                                # anchored rather than depending on the interpreter's cwd
_FS_DENY = ("settings.toml",)
_FS_ALLOW_EXT = (".py", ".txt", ".json", ".toml")


def _fs_reject(path):
    if not path:
        return "no path given"
    if ".." in path or path.startswith("/"):
        return "path not allowed"
    if path.rsplit("/", 1)[-1] in _FS_DENY:
        return "refused: that file holds the WiFi credential"
    if not path.endswith(_FS_ALLOW_EXT):
        return "only text files ({}) can be read back".format(", ".join(_FS_ALLOW_EXT))
    return None


def _walk(rel, out, depth=0):
    try:
        entries = sorted(os.listdir(_FS_ROOT + rel))
    except OSError:
        return
    for e in entries:
        if e.startswith("."):
            continue
        full = (rel + "/" + e) if rel else e
        try:
            st = os.stat(_FS_ROOT + full)
        except OSError:
            continue
        if st[0] & 0x4000:                      # directory
            out.append("{}/".format(full))
            if depth < 2:
                _walk(full, out, depth + 1)
        else:
            out.append("{:<40s} {:>7d}".format(full, st[6]))


def fs_list(request: Request):
    out = []
    _walk("", out)
    return _reply(request, "\n".join(out) + "\n")


def fs_get(request: Request):
    path = request.query_params.get("path", "")
    why = _fs_reject(path)
    if why:
        return _reply(request, why + "\n")
    try:
        with open(_FS_ROOT + path, "r") as f:
            return _reply(request, f.read())
    except OSError as e:
        return _reply(request, "cannot read {}: {}\n".format(path, e))


ROUTES = (
    ("/config", configure),
    ("/cue", fire_cue),
    ("/status", status),
    ("/set_color", set_color),
    ("/segments", set_multi_segments),
    ("/arcs", set_arcs),
    ("/off", set_off),
    ("/led_test", led_test),
    ("/fs", fs_list),
    ("/fs/get", fs_get),
)

# ---------------------------------------------------------------------------
# Wi-Fi access point + HTTP server  (settings only -- failure here is NOT fatal)
# ---------------------------------------------------------------------------
# The board hosts its OWN network. Join it from a laptop or phone to change what the cue looks
# like, or to fire cues over Wi-Fi when the ROS computer's visual_cue.trigger is "wifi"; nothing
# else routes to it.
#
# Wrapped so that a dead ESP32, a missing settings.toml, or a rejected password cannot stop the
# board servicing the serial link. If this block fails the loop below still runs, using the settings
# restored from NVM (or the defaults in this file).
wifi_ip = "-"
server = None
esp = None
# The ESP32 has only a few sockets, and adafruit_httpserver leaves a connection OPEN when a request
# ends in ECONNRESET / EAGAIN (e.g. the client gave up and hung up first). Each such request leaks a
# socket; after a few trials none are left, and the board stops answering HTTP while still answering
# ping. So every connection the server accepts is tracked, and closed after its poll() unless the
# server already closed it. connections_reclaimed in /status counts the ones that would have leaked.
_accepted = []
_reclaimed = 0


def _track_accepts(sock):
    accept = sock.accept

    def tracked():
        conn, addr = accept()
        _accepted.append(conn)
        return conn, addr

    sock.accept = tracked


def close_accepted():
    global _reclaimed
    while _accepted:
        conn = _accepted.pop()
        try:
            if esp.socket_status(conn._socknum) != adafruit_esp32spi.SOCKET_CLOSED:
                conn.close()
                _reclaimed += 1
        except Exception as e:
            print("Closing a leftover connection failed: {}".format(e))


try:
    esp32_cs = DigitalInOut(board.ESP_CS)
    esp32_ready = DigitalInOut(board.ESP_BUSY)
    esp32_reset = DigitalInOut(board.ESP_RESET)
    spi = busio.SPI(board.SCK, board.MOSI, board.MISO)
    esp = adafruit_esp32spi.ESP_SPIcontrol(spi, esp32_cs, esp32_ready, esp32_reset)

    if esp.status == adafruit_esp32spi.WL_IDLE_STATUS:
        print("ESP32 found and in idle mode")
    print("Firmware vers.", esp.firmware_version)
    print("MAC addr:", ":".join("%02X" % byte for byte in esp.MAC_address))

    ssid = os.getenv("CIRCUITPY_WIFI_SSID")
    password = os.getenv("CIRCUITPY_WIFI_PASSWORD")
    if not ssid or not password:
        raise RuntimeError(
            "CIRCUITPY_WIFI_SSID / CIRCUITPY_WIFI_PASSWORD missing from settings.toml "
            "(values must be QUOTED strings; a WPA2 password must be 8-63 chars)")
    esp.create_AP(ssid, password, 1)

    wifi_ip = str(esp.pretty_ip(esp.ip_address))        # the AP gateway: 192.168.4.1
    pool = socketpool.SocketPool(esp)
    server = Server(pool, debug=True)
    for path, handler in ROUTES:
        server.route(path, methods=["GET"])(handler)
    server.start(wifi_ip, port=80)
    try:
        _track_accepts(server._sock)
    except Exception as e:          # a library change must not take the Wi-Fi down with it
        print("Connection tracking unavailable ({}); sockets may leak.".format(e))
    print("Access point '{}' up, settings at http://{}".format(ssid, wifi_ip))
except Exception as e:
    server = None
    print("WiFi/HTTP unavailable: {}".format(e))
    print("Continuing with the serial link only (settings from NVM/defaults, not changeable until fixed).")

# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
# poll_trigger() and serial_service() run FIRST, so the wire and the serial link are serviced
# even while HTTP traffic is arriving. server.poll() is non-blocking and no route handler sleeps,
# so a pass through this loop is short and trigger latency stays at roughly the debounce time.
while True:
    try:
        poll_trigger()
        serial_service()
        haptic_service()        # the watchdog: an un-refreshed HAP falls back to 0
        fsr_service()           # a force sample when one is due
        cue_service()
        led_test_service()      # idle unless /led_test is running
        if server is not None:
            try:
                server.poll()
            finally:
                close_accepted()        # never leak a socket, however the request ended
    except Exception as e:
        print("Error: {}".format(e))
        time.sleep(0.05)        # a persistent fault must not spin the console at full speed
