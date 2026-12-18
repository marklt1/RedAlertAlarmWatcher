# MicroPython program for Raspberry Pi Pico W (Pico 2 W)
# Red Alert Alarm Watcher: MAX9814 microphone, SH1106 I2C OLED, WiFi, web UI, e-mail alerts.
# Listens for the sound of a smoke / CO / gas alarm (a loud, pure ~2-4.5 kHz tone with the
# typical beep pattern) and e-mails you when one is heard.
#
# Wiring:  MAX9814 OUT -> GP26 (ADC0, pin 31)   VDD -> 3V3(OUT) (pin 36)   GND -> AGND (pin 33)
#          Gain pin: leave open = 60 dB (GND = 50 dB, VDD = 40 dB).  AR pin: leave open.
#          OLED SDA -> GP0, SCL -> GP1, VCC -> 3V3, GND -> GND
#          Setup button: one leg -> GP14 (pin 19), other leg -> GND (pin 18, right next to it). No resistor needed (internal pull-up).
#          Button: tap = reboot.  Hold ~5 seconds (or hold while powering up / resetting) = setup mode: the Pico starts the
#          "AlarmWatch_Setup" WiFi access point and serves a
#          WiFi setup page at http://192.168.4.1 (join that WiFi with a phone; the page normally pops up by itself).

import time
import network
import socket
import ujson as json
from machine import Pin, I2C
import machine
import os
import sys
import gc
import math
import array
import ntptime
import framebuf
import ubinascii
import errno
import struct
import micropython
try:
    import uctypes
except ImportError:
    uctypes = None   # the heap maps need it; everything else works without
try:
    import ssl
except ImportError:
    ssl = None  # firmware built without TLS: only plain (non-TLS) SMTP will work

# Config --------------------------------------------------------------------
I2C_SDA = 0  # GP0
I2C_SCL = 1  # GP1
MIC_PIN = 26  # GP26 = ADC0 <- MAX9814 OUT
OLED_ADDR = 0x3C          # SH1106 OLED; 0x3D is used automatically when only that address answers
BUTTON_PIN = 14           # GP14 (pin 19) <- pushbutton to GND; hold at power-up to enter WiFi setup mode
SETUP_HOLD_MS = 1500      # the button must stay down this long at startup
SETUP_PRESS_MS = 5000     # while running, holding the button this long enters setup mode (a shorter press just reboots)
SETUP_FLAG_FILE = "setup.flag"   # tells the next boot to enter setup mode
SETUP_AP_SSID = "AlarmWatch_Setup"
SETUP_AP_PASSWORD = ""  # "" = open access point (typical for setup portals); otherwise at least 8 characters
SETUP_TIMEOUT_S = 600     # setup mode reboots into normal mode after this long without saving
WIFI_FILE = "wifi.json"   # Primary and backup WiFi networks saved from the setup page
WIFI_NETWORK_COUNT = 4
WIFI_SSID = "YourWiFINameHere"  # Optional fallback, tried after networks from wifi.json
WIFI_PASSWORD = "PasswordHere"  # Replace both placeholders; an empty password is allowed for open networks

# Audio analysis
SAMPLE_RATE = 16000              # Hz (ADC hardware timed)
FRAME_N = 256                    # samples per analysis frame (16 ms, 62.5 Hz bins)
BAND_LOW_HZ = 500                # tones are searched for between these frequencies (learned alarms can use all of it)
BAND_HIGH_HZ = 5000
BUILTIN_LOW_HZ = 2000            # the built-in smoke / CO / steady-tone detection only looks at tones in this range
BUILTIN_HIGH_HZ = 4500
MIN_RMS = 12                     # ignore frames quieter than this (ADC counts, 12-bit)
IDLE_FLOOR_FACTORS = (1.2, 1.5, 2.0)   # ...and, once the room's idle level is known, frames quieter than this many times that level (a pure tone no louder than the room itself is not an alarm); one value per Sensitivity setting (High / Medium / Low); MIN_RMS stays the lowest the floor goes
LEVEL_GATE_FRAC = 0.45           # loudness-gated learned tones (car horns): a beep is any sound louder than the quiet level + this fraction of the way up to the beep level
LEVEL_FREQ_FRAC = 0.7            # ...whose strongest tone is within this fraction of the tone's pitch of it (a horn's strongest bin jumps to an overtone while it swells)
DIST_REL_DEFAULT = 150           # distant alarm detection: a beep is any sound at least this percentage of the room's idle level...
DIST_MIN_MARGIN = 3              # ...and at least this many counts above it (the idle level flickers by a count or two)
DIST_MERGE_MS = 250              # ...and a faint sound dipping below that for up to this long is still one beep (it hovers near the gate)
FAINT_TOL_MAX = 150              # a faint alarm (it reads only a little above the room, or its tone is not clean) is only recognized with a pitch window this tight (+- Hz): a wide one also matches television, voices and music
FAINT_LEVEL = 40                 # ...faint = its beeps read below this level, or with a tone strength below FAINT_STRENGTH
FAINT_STRENGTH = 0.5
FAINT_MIN_BEEPS = 6              # ...and learning needs at least this many beeps of it (3 for faint alarm detection, whose beeps are long)
DIST_LEARN_RATIO = 1.4           # learning: beeps this much louder than the quiet frames are taken as a faint alarm when they are not loud enough for a loudness-gated tone
IDLE_FILE = "idle.json"          # the room's idle level (the quietest level heard so far), so that it is known right after a reboot
SENS_OPTIONS = ((0, "High - picks up weaker / noisier alarms", 0.22),
                (1, "Medium", 0.32),
                (2, "Low - fewer false alarms", 0.45))   # (id, label, minimum tone fraction of the frame energy)
CYCLES_OPTIONS = (3, 4, 5, 6)    # complete beep cycles needed to confirm a smoke / CO alarm
CONT_OPTIONS = ((0, "Off"), (10, "10 seconds"), (20, "20 seconds"), (30, "30 seconds"), (60, "1 minute"))
LATCH_OPTIONS = ((60, "1 minute"), (300, "5 minutes"), (900, "15 minutes"), (3600, "1 hour"),
                 (86400, "1 day"), (604800, "1 week"), (0, "Never (until dismissed)"))   # how long "alarm was heard" stays up

# Beep pattern timing (ms)
MIN_SEG_MS = 40                  # shorter tone bursts are ignored
MERGE_GAP_MS = 30                # gaps up to this are glitches inside one beep
DROPOUT_MS = 70                  # learned alarms: a dropout up to this long (two lost frames; and well under the alarm's own gap) inside a beep is part of that beep
FREQ_TOL_HZ = 300                # beeps of one alarm stay within this of each other
STALL_NOTE_MS = 300              # not listening for longer than this can damage a group of beeps (see Detector._stalled)
ECHO_GAP_MS = 150                # a fragment this soon after a beep...
ECHO_MAX_MS = 150                # ...at most this long...
ECHO_LEVEL = 0.1                 # ...and weaker than this fraction of that beep's level is its echo and is ignored
GROUP_GAP_MS = 900               # beeps closer than this belong to the same group
MAX_PAUSE_MS = 12000             # longest pause between two groups of the same alarm
HISTORY_MS = 45000               # how long beeps are remembered
CLEAR_S = 20                     # alarm is "stopped" after this long without the tone
CONFIRM_MIN_MS = 1000            # a built-in pattern alarm is only raised once the tone is heard again this long after the pattern matched...
CONFIRM_MAX_MS = 15000           # ...and within this long; otherwise it was a one-off burst and is dropped
PAUSE_RANGE_MS = {"CO alarm": (2500, 7000), "Smoke alarm": (900, MAX_PAUSE_MS)}   # allowed pause between two groups

# Clock / alarm log
TZ_STD_OFFSET_H = -5             # Local standard-time offset from UTC (-5 = US Eastern)
USE_US_DST = True                # Apply US daylight saving time rules
NTP_RETRY_S = 60                 # Retry interval while the clock is not yet synced
NTP_RESYNC_S = 6 * 3600          # Re-sync interval once synced
ALARM_LOG_FILE = "alarm_log.csv"
ALARM_LOG_MAX_BYTES = 8000       # Oldest entries are trimmed beyond this size
ALARM_DETAIL_FILE = "alarm_detail.txt"   # how each alarm was recognized (one text record per alarm, written once when it starts and once when it ends)
ALARM_DETAIL_MAX_BYTES = 32000   # about 60 alarms; the oldest quarter is dropped beyond this
ALARM_DETAIL_BEEPS = 20          # beeps listed per alarm
WIFI_REBOOT_TIMEOUT_S = 60       # Reboot if WiFi/IP isn't obtained within this long
WIFI_RETRY_S = 15                # Wait between reconnect attempts after a connection loss
WDT_TIMEOUT_MS = 8000            # Hardware watchdog (max is ~8388 ms)
NET_CHECK_S = 15                 # How often to verify the router and the web server are reachable
NET_CHECK_TIMEOUT_S = 0.7        # Per-connection timeout for those checks (the Pico cannot listen while waiting; keep the total under the watchdog)
NET_IDLE_S = 180                 # The router is only probed when nothing has worked over the network (page served, Home Assistant, clock sync, e-mail) for this long
NET_IDLE_CHECK_S = 60            # ...and then at most this often (every NET_CHECK_S while it is not answering)
GATEWAY_PORTS = (80, 443, 53)    # TCP ports tried on the router (a refused connection still proves it is reachable)
GATEWAY_REBOOT_TIMEOUT_S = 120   # Reboot if a previously reachable router stays unreachable this long
MAX_UPLOAD_BYTES = 400000        # the program is written to flash as it arrives (not held in RAM)
MAX_BOOT_BYTES = 20000           # boot.py / the loader are small; anything bigger is surely the wrong file
MAX_JSON_UPLOAD_BYTES = 16000    # configuration files must fit in memory for JSON validation
APP_FILE = "app.py"              # this program (the source file has the same name); boot.py does the initialization and main.py (the loader) runs this file
HOUSE_MS = 100                   # housekeeping (web server, e-mail, WiFi) runs this often between audio frames
FRAME_MS = FRAME_N * 1000 // SAMPLE_RATE
CLIP_SECONDS = 5                 # length of the sound clip attached to alarm emails (8 kHz, 16-bit mono WAV, ~16 KB per second)
CLIP_RATE = 8000                 # clip sample rate (Hz); lower = less memory
CLIP_OVERSAMPLE = 6              # the ADC runs at CLIP_RATE x this and each group is averaged (acts as an anti-alias filter)
CLIP_CHUNK = 1024                # clip samples recorded per gap-free piece (128 ms)
CLIP_MAX_GAIN = 8                # quiet clips are boosted at most this many times
MEM_RESERVE = 70000              # bytes of free heap kept for the web server / TLS e-mail; the sound clip and learn analysis buffers give way first
TLS_RESERVE_BYTES = 48000        # one block held back for the TLS handshake of e-mail alerts (see tls_reserve_release)
TLS_MIN_BYTES = 24000            # handshakes worked with blocks of 24 KB, 36 KB and 48 KB, but not with 16 KB (less than one 16 KB record buffer); below this (or none) the block counts as lost
CLIP_BLOCK_BYTES = 16384         # the sound clip is recorded into this many separate blocks of this size, held for good
CLIP_BLOCKS = 5                  # (5 x 16 KB = 5 seconds); separate small blocks are easy to find again, one 80 KB block is not

# A TLS handshake needs several large blocks at once (about 16 KB each plus the certificate chain) and fails with ENOMEM
# on a fragmented heap even when plenty of memory is free. So one big block is taken first thing at start-up and handed
# back just before each handshake (the handshake then finds it free and contiguous), and taken again afterwards.
# Compiling this large file leaves the heap in pieces (the parse tree is freed between the compiled functions), so by the time
# the code runs no big block is left to take. boot.py (the Pico runs it first) therefore takes the block BEFORE this file is
# compiled and leaves it in _tls_boot (boot.py, main.py - the loader - and this program share one global namespace); it is adopted here.
def _adopt_boot_block():
    # (In a function: the garbage collector takes every word on the stack for a possible pointer, and a copy of the block's address
    # left in the stack frame of the program itself - which lives as long as the program - would keep the block allocated for good.)
    global tls_reserve, _tls_boot
    tls_reserve = globals().get("_tls_boot")
    _tls_boot = None

tls_reserve = None
_adopt_boot_block()
clip_blocks = globals().get("_clip_blocks") or []   # boot.py takes these first as well
_clip_blocks = None
tls_n_res = tls_n_free = 0               # numbers for the "out of memory" message (plain ints: nothing is allocated in the freed block)
tls_old_addr = tls_old_len = 0           # where the block handed to the last handshake was (for the heap maps; plain ints as well)
smtp_stage = ""
tls_try_ms = 0
tls_boot_size = 0                # size of the block obtained at start-up (0 = none, so a heap that is small anyway never triggers a heal reboot)
tls_bad_since = None
TLS_HEAL_S = 120                 # reboot to defragment the heap when the TLS block has been lost / shrunk this long while idle

def _scrub(n):
    a = b = c = d = 0
    if n:
        _scrub(n - 1)

def scrub_stack():
    # The garbage collector treats every word on the stack as a possible pointer - also stale ones left behind by functions that
    # have already returned - and a block that is "pointed to" stays allocated. Calling a few levels deep first overwrites that
    # dead stack memory, so call this just before gc.collect() when a big block has to come free (debug log: after an e-mail
    # session the old TLS block was still occupied, and the "largest free block" after handing it over was 8 KB).
    try:
        _scrub(12)
    except RuntimeError:   # not enough stack for it: skip
        pass

def _tls_take(top, floor):
    # Takes the biggest block between top and floor (in steps of 1 KB) that the heap can hand out right now, and keeps it in
    # tls_reserve (a block held before is dropped). Garbage collection is switched off, so a failed try costs nothing. Nothing
    # may be allocated before the block itself - not even a tuple of sizes: it would land at the lowest free address, inside the
    # memory that was just freed, and split it.
    # (Debug log: a few small objects at the edges of the old 48 KB region left 47.7 KB free, and the old steps 48 -> 36 -> 24 KB
    # then gave a block of 36 KB; the 12 KB left over was filled with small objects at once and the block never recovered.)
    global tls_reserve
    size = top
    gc.disable()
    try:
        while size >= floor:
            try:
                tls_reserve = bytearray(size)
                return True
            except MemoryError:
                size -= 1024
    finally:
        gc.enable()
    return False

def tls_reserve_alloc(fallback=0):
    if _tls_size():
        return
    top = tls_boot_size or TLS_RESERVE_BYTES   # later attempts ask for what was obtained at start-up
    gc.collect()
    if not _tls_take(top, 16000) and 0 < fallback < 16000:
        _tls_take(fallback, fallback)

def tls_reserve_grow():
    # Called right after a garbage collection, before anything else has been allocated: when the memory of an earlier, bigger block
    # has just come free (the debug log maps show it does, some seconds after an e-mail) it is taken at once - a moment later the
    # listening loop's small objects would have been allocated in it. The smaller block that was held becomes garbage.
    cur = _tls_size()
    top = tls_boot_size or TLS_RESERVE_BYTES
    if cur < top:
        _tls_take(top, cur + 1024)

def _tls_note():
    # (A function of its own: a copy of the block's address left in the stack frame of a function that goes on to collect garbage
    # would keep the block alive.)
    global tls_n_res, tls_old_len, tls_old_addr
    tls_n_res = 0 if tls_reserve is None else len(tls_reserve)
    tls_old_len = tls_n_res
    tls_old_addr = uctypes.addressof(tls_reserve) if uctypes is not None and tls_reserve is not None else 0

def _tls_size():
    return 0 if tls_reserve is None else len(tls_reserve)

def _tls_addr():
    return uctypes.addressof(tls_reserve) if uctypes is not None and tls_reserve is not None else 0

def _tls_drop():
    global tls_reserve
    tls_reserve = None

def tls_reserve_release():
    # Nothing that outlives the handshake may be created here: it would sit inside the freed block and split it
    global tls_n_free
    _tls_note()
    _tls_drop()
    scrub_stack()
    gc.collect()
    tls_n_free = gc.mem_free()

def tls_info_text():
    return "reserve {} bytes, free {} bytes before the handshake".format(tls_n_res, tls_n_free)

def tls_reserve_upgrade():
    # The block came back smaller than at start-up after an e-mail. Called from the quiet main loop: give it up and try for a
    # bigger one again (garbage collection from here, with no e-mail frames on the stack, can free what it missed before)
    old = _tls_size()
    _tls_drop()
    scrub_stack()
    gc.collect()
    tls_reserve_alloc(old)
    scrub_stack()
    dbg("TLS block upgrade attempt: {} -> {} bytes", old, _tls_size())

def tls_degraded():
    # The held-back block was lost or came back much smaller than at start-up: long-lived objects created while it was
    # handed out (status strings etc.) now sit inside it and the heap is too fragmented for a TLS handshake. Only a reboot fixes that.
    if not tls_boot_size:
        return False
    n = _tls_size()
    return n == 0 or n < min(TLS_MIN_BYTES, tls_boot_size * 3 // 4)

# The sound clip is recorded into CLIP_BLOCKS separate blocks (taken at start-up and never given back, so they cannot be
# lost to fragmentation), written to a file in flash, and sent to the web page / e-mail from there. The TLS block above is
# separate: it is handed back for every handshake and taken again afterwards, which only works for a modest size.
CLIP_N = CLIP_SECONDS * CLIP_RATE
CLIP_MIN_SECONDS = 2
CLIP_FILE = "clip.wav"
clip_raw = None                  # working buffer for the ADC (CLIP_CHUNK x CLIP_OVERSAMPLE samples)
clip_off_why = ""

def clip_alloc():
    global clip_raw, clip_off_why
    clip_raw = None
    clip_off_why = ""
    gc.collect()
    try:
        raw = array.array("H", [0] * CLIP_CHUNK)
        try:
            for _ in range(CLIP_OVERSAMPLE - 1):
                raw.extend(array.array("H", [0] * CLIP_CHUNK))
        except AttributeError:   # firmware without array.extend
            raw = array.array("H", [0] * (CLIP_CHUNK * CLIP_OVERSAMPLE))
        clip_raw = raw
    except Exception as e:
        clip_off_why = "the working buffer could not be allocated ({}; free memory {} bytes)".format(e, gc.mem_free())
        print("Sound clip buffer:", clip_off_why)

CLIP_BLOCK_CHUNKS = CLIP_BLOCK_BYTES // (CLIP_CHUNK * 2)   # recorded pieces that fit in one block

def clip_blocks_alloc():
    while len(clip_blocks) < CLIP_BLOCKS:
        try:
            gc.collect()
            clip_blocks.append(bytearray(CLIP_BLOCK_BYTES))
        except MemoryError:
            break

clip_alloc()
clip_blocks_alloc()
tls_reserve_alloc()
scrub_stack()
tls_boot_size = _tls_size()
gc.collect()
print("Sound clips:", "on" if clip_raw is not None else "off", "- clip blocks:", len(clip_blocks), "- TLS reserve:",
      _tls_size(), "- free memory now:", gc.mem_free())

# Persistent settings -----------------------------------------------------------
def load_json(fname, cfg):
    try:
        with open(fname) as f:
            d = json.loads(f.read())
        for k in cfg:
            if k in d:
                cfg[k] = d[k]
    except Exception:
        pass

def save_json(fname, cfg, what):
    try:
        with open(fname, "w") as f:
            f.write(json.dumps(cfg))
        return True
    except Exception as e:
        print("Could not save {}: {}".format(what, e))
        return False

# Firmware file info (persisted): for each uploaded file its date on the PC (YYYY-MM-DD HH:MM:SS)
FW_INFO_FILE = "fwinfo.json"
fw_info = {"app.py": "", "main.py": "", "boot.py": ""}
load_json(FW_INFO_FILE, fw_info)

# Detection options (persisted, set from the web page)
DETECT_FILE = "detect.json"
detect_cfg = {"sens": 1, "cycles": 2, "other": True, "cont_s": 30, "latch_s": 3600}
load_json(DETECT_FILE, detect_cfg)
if detect_cfg["sens"] not in (0, 1, 2):
    detect_cfg["sens"] = 1
if detect_cfg["cycles"] not in CYCLES_OPTIONS:
    detect_cfg["cycles"] = 2
if detect_cfg["cont_s"] not in dict(CONT_OPTIONS):
    detect_cfg["cont_s"] = 30
if detect_cfg["latch_s"] not in dict(LATCH_OPTIONS):
    detect_cfg["latch_s"] = 3600

# OLED options (persisted, set from the web page): upside-down flip and detailed/summary view
OLED_FILE = "oled.json"
oled_cfg = {"flip": False, "summary": False}
load_json(OLED_FILE, oled_cfg)
oled_cfg.pop("chip", None)    # no longer used (older oled.json files may still have these)
oled_cfg.pop("shift", None)   # no longer used (older oled.json files may still have it)

# Learned alarm tones (persisted, learned / edited on the web page, downloadable with the other settings)
TONES_FILE = "tones.json"
MAX_TONES = 16
LEARN_S = 30                     # how long the Learn button listens (time to walk to the alarm, then a few full cycles)
LEARN_STEADY_S = 4               # a tone this long without a break is learned as a steady tone (e.g. a leak detector's 10 s tone)
LONE_TONE_MS = 1500              # a single tone at least this long (nothing else heard) is also learned as a steady tone
WARBLE_MIN_MS = 1000             # a wavy tone (e.g. a leak detector's) reaches the detector as many short beeps at irregular gaps; a burst of them this long or longer, then a pause, is learned as one long beep
LEARN_BLIND_MS = 80              # while learning, audio frames further apart than this mean the Pico was not listening in between
TONE_TYPES = (("smoke", "Smoke alarm", "SMOKE"), ("co", "Carbon monoxide (CO) alarm", "CO"),
              ("gas", "Gas alarm", "GAS"), ("fire", "Fire alarm", "FIRE"),
              ("water", "Water / flood alarm", "WATER"), ("car", "Car alarm", "CAR"), ("other", "Other alert", "ALERT"))
TYPE_TAGS = {t[0]: t[2] for t in TONE_TYPES}
tones = []   # each: name, type, freq (Hz), tol (+- Hz), count (beeps per group, 0 = steady tone), beep / gap / pause (ms), cycles, lvl (0 = beeps are judged by tone purity; else by loudness), dist (beeps are judged against the room's idle level) with rel (percent of it), on

def level_gated(d):
    # True when the beeps of a learned tone are heard by loudness (a fixed level, or distant alarm detection) instead of tone purity
    return d["dist"] or d["lvl"]

def clean_tone(d):
    # Returns a validated copy of a learned-tone definition; raises ValueError describing the problem
    name = "".join(c for c in str(d.get("name", "")) if 32 <= ord(c) < 127 and c not in '<>,"').strip()[:32]
    if not name:
        raise ValueError("a name is required")
    typ = d.get("type", "other")
    if typ not in TYPE_TAGS:
        raise ValueError("unknown alert type")

    def num(key, lo, hi, default=None):
        try:
            v = int(d.get(key, default))
        except (TypeError, ValueError):
            raise ValueError("'{}' is missing or not a number".format(key))
        if not lo <= v <= hi:
            raise ValueError("'{}' must be {} to {}".format(key, lo, hi))
        return v
    return {"name": name, "type": typ, "freq": num("freq", 300, 6000), "tol": num("tol", 50, 600, 150),
            "count": num("count", 0, 8), "beep": num("beep", 20, 12000), "gap": num("gap", 0, 6000, 0),
            "pause": num("pause", 0, 120000, 0), "pause2": num("pause2", 0, 120000, 0),
            "cycles": num("cycles", 1, 10, 2), "lvl": num("lvl", 0, 4000, 0), "dist": bool(d.get("dist", False)),
            "rel": num("rel", 110, 1000, DIST_REL_DEFAULT), "on": bool(d.get("on", True))}

def load_tones():
    try:
        with open(TONES_FILE) as f:
            lst = json.loads(f.read()).get("tones", [])
        for d in lst[:MAX_TONES]:
            try:
                tones.append(clean_tone(d))
            except ValueError:
                pass
    except Exception:
        pass

def save_tones():
    save_json(TONES_FILE, {"tones": tones}, "learned tones")

load_tones()

# Email / SMTP alert settings (persisted, edited at the bottom of the web page; same file format as the sump watcher)
EMAIL_FILE = "email.json"
EMAIL_RETRY_S = 60               # Gap before a failed send is tried again
EMAIL_GAP_S = 10                 # Gap after a successful send before the next e-mail (alarm start / stop) goes out
EMAIL_MAX_TRIES = 5              # Give up on one alarm change after this many failures
SMTP_TIMEOUT_S = 6               # Per-operation socket timeout (must stay under the watchdog)
email_cfg = {"enabled": False, "host": "", "port": 587, "tls": True, "user": "", "password": "",
             "to": "", "repeat": 0, "clip": True, "tag": True}   # tag: Gmail recipients get this device's ID added (name+id@gmail.com)
EMAIL_CHECK_S = 3600             # how often the SMTP server is tested while it answers (a TCP connection and its greeting; nothing is sent); the first test is made at start-up
EMAIL_CHECK_TIMEOUT_S = 30       # how long a test waits for the server's greeting (it can be slow); the Pico keeps listening while it waits
EMAIL_CONNECT_TIMEOUT_S = 5      # how long opening the connection may take (the Pico cannot listen meanwhile, and the watchdog allows 8 s)
EMAIL_CHECK_TRIES = 3            # tests in a row that must fail before the server is called unreachable...
EMAIL_CHECK_RETRY_S = 60         # ...with this long between them
EMAIL_CHECK_FAIL_S = 300         # once it is called unreachable it is tested this often (one test is enough to clear the warning)
EMAIL_REBOOT_S = 7200            # a server that stays unreachable this long restarts the Pico (a restart restores a stuck network connection)...
EMAIL_REBOOT_MAX_S = 86400       # ...and each restart that did not help doubles the wait before the next one, up to this
EMAIL_NET_FILE = "emailnet.json"
EMAIL_REPEAT_OPTIONS = ((0, "Never"), (5, "5 minutes"), (15, "15 minutes"), (30, "30 minutes"), (60, "1 hour"))
email_status = "Not sent yet"
email_error = ""                 # Reason for the most recent failure; shown at the top of the page until a send succeeds
email_notified = False           # Alarm state the recipients were last told about
email_alarm_owed = False         # An alarm started and its "alarm" e-mail is not sent yet (stays set even if that alarm is over before it goes out)
EMAIL_PENDING_FILE = "email_pending.flag"   # written before a memory-defragmenting restart while an e-mail was still owed ("alarm" or "clear")
email_last_ms = None             # When the last alarm email (or repeat) was sent or abandoned
email_next_ms = None
email_fails = 0
load_json(EMAIL_FILE, email_cfg)
try:
    with open(EMAIL_PENDING_FILE) as f:
        _pending = f.read().strip()
    os.remove(EMAIL_PENDING_FILE)
    if _pending == "alarm":
        email_alarm_owed = True   # the restart came before the alarm e-mail could be sent: send it now
    else:
        email_notified = True     # the alarm was announced but its "alarm stopped" e-mail was not sent: send it now
except OSError:
    pass

# Device location (persisted, edited on the Device card of the web page): tells several Red Alert Alarm Watchers apart in Home Assistant and e-mails
DEVICE_FILE = "device.json"
LOCATION_MAX = 32
device_cfg = {"location": ""}

def clean_location(s):
    return "".join(c for c in str(s) if 32 <= ord(c) < 127 and c not in '<>,"').strip()[:LOCATION_MAX]

load_json(DEVICE_FILE, device_cfg)
device_cfg["location"] = clean_location(device_cfg["location"])

# Home Assistant settings (persisted, edited on the web page; same file format as the sump watcher)
HA_FILE = "ha.json"
HA_RETRY_S = 15                  # Retry delay after a failed push
HA_TIMEOUT_S = 3                 # Socket timeout per request (must stay well under the watchdog)
ha_cfg = {"enabled": False, "host": "", "port": 8123, "token": "", "prefix": "alarm_watcher", "interval": 60}
ha_status = "Not sent yet"
ha_last_ms = None
ha_last_alarm = None
load_json(HA_FILE, ha_cfg)

boot_ms = time.ticks_ms()

# Monotonic millisecond clock that does not wrap (ticks_ms wraps every ~12 days)
_mono = 0
_last_tick = time.ticks_ms()

def mono():
    global _mono, _last_tick
    t = time.ticks_ms()
    _mono += time.ticks_diff(t, _last_tick)
    _last_tick = t
    return _mono

# Debug log -----------------------------------------------------------------
# Switched on from the web page (Debug card). Events are kept in RAM, saved to DEBUG_LOG_FILE every few seconds while new
# lines arrive (so they survive a restart) and are shown / downloaded / cleared from the page. Each line starts with the
# uptime in seconds.
# The text is kept in ONE block of memory, taken here at start-up and used as a ring (the newest text overwrites the oldest). A list
# of a few hundred separate line strings, added and dropped all the time and busiest when the room is loud, left small long-lived
# objects scattered through the whole heap: no free block of even 1.5 KB was left (the web page failed with "MemoryError ...
# allocating 1585 bytes" while 84 KB was free).
DEBUG_FILE = "debug.json"
DEBUG_LOG_FILE = "debug.log"
DEBUG_MAX_BYTES = 12000          # the oldest text is overwritten beyond this
DEBUG_SAVE_S = 15
debug_cfg = {"on": False, "heap": False}   # heap: also take the heap maps around e-mails (profiling; slows them and uses memory)
load_json(DEBUG_FILE, debug_cfg)
dbg_buf = None
_dbg_size = DEBUG_MAX_BYTES
while dbg_buf is None and _dbg_size >= 2000:
    try:
        dbg_buf = bytearray(_dbg_size)
    except MemoryError:
        _dbg_size //= 2
dbg_pos = 0                      # where the next byte is written
dbg_full = False                 # the ring has wrapped round: all of dbg_buf holds text
dbg_dirty = False
dbg_saved_ms = time.ticks_ms()
dbg_cand = ""
dbg_wait = False
dbg_wifi = True

dbg_slice_ok = True              # False once copying a slice into the ring failed (a firmware without slice assignment): bytes are copied one by one

def dbg_copy(pos, b):
    global dbg_slice_ok
    if dbg_slice_ok:
        try:
            dbg_buf[pos:pos + len(b)] = b
            return
        except Exception:
            dbg_slice_ok = False
    for i in range(len(b)):
        dbg_buf[pos + i] = b[i]

def dbg_put(b):
    # Writes bytes into the ring, wrapping round at the end
    global dbg_pos, dbg_full
    size = len(dbg_buf)
    n = len(b)
    if n > size:
        b = b[n - size:]
        n = size
    k = size - dbg_pos
    if n < k:
        dbg_copy(dbg_pos, b)
        dbg_pos += n
    else:
        dbg_copy(dbg_pos, b[:k])
        dbg_copy(0, b[k:])
        dbg_pos = n - k
        dbg_full = True

def dbg_span():
    # (a1, b1, a2, b2): the text in dbg_buf, oldest first. When the ring has wrapped, the text runs from dbg_pos to the end and on from
    # 0 to dbg_pos; it starts after the first newline, since the oldest line is cut in the middle. (A bytearray has no find().)
    if not dbg_full:
        return 0, dbg_pos, 0, 0
    size = len(dbg_buf)
    a = dbg_pos
    while a < size and dbg_buf[a] != 10:
        a += 1
    return (a + 1 if a < size else size), size, 0, dbg_pos

def dbg_pieces(step=300):
    # The text of the log, oldest first, as pieces of at most `step` bytes (memoryviews of the ring: nothing is copied)
    if dbg_buf is None:
        return
    mv = memoryview(dbg_buf)
    a1, b1, a2, b2 = dbg_span()
    for a, b in ((a1, b1), (a2, b2)):
        while a < b:
            e = a + step if a + step < b else b
            yield mv[a:e]
            a = e

def dbg_size():
    return len(dbg_buf) if dbg_full else dbg_pos

def dbg(fmt, *args):
    # Adds one line to the debug log when recording is on (nothing is formatted otherwise)
    global dbg_dirty
    if not debug_cfg["on"] or dbg_buf is None:
        return
    try:
        line = "{:.2f} {}\n".format(mono() / 1000, fmt.format(*args) if args else fmt)
    except Exception as e:
        line = "{:.2f} (debug line could not be formatted: {})\n".format(mono() / 1000, e)
    dbg_put(line.encode())
    dbg_dirty = True

def dbg_save(force=False):
    global dbg_dirty, dbg_saved_ms
    if not dbg_dirty:
        return
    now = time.ticks_ms()
    if not force and time.ticks_diff(now, dbg_saved_ms) < DEBUG_SAVE_S * 1000:
        return
    dbg_saved_ms = now
    dbg_dirty = False
    try:
        with open(DEBUG_LOG_FILE, "wb") as f:
            for piece in dbg_pieces(512):
                f.write(piece)
    except Exception as e:
        print("Could not save the debug log:", e)

def dbg_clear():
    global dbg_pos, dbg_full, dbg_dirty
    dbg_pos = 0
    dbg_full = False
    dbg_dirty = False
    try:
        os.remove(DEBUG_LOG_FILE)
    except OSError:
        pass

# Heap profiling -----------------------------------------------------------------
# With the debug log recording, the heap is examined around every alarm / stopped / repeat e-mail: a heap map (what sits where) is
# saved to flash before the session, right after it and 20 s later (heap_<kind>_<when>.txt, they survive a restart and are
# downloaded from the Debug card), and a summary line goes into the debug log: the biggest runs of free memory.
heap_free_seen = 0               # free memory just before the last heap probe
heap_tag = ""                    # kind of the e-mail being sent ("" = none)
heap_later_ms = None             # when the "20 s after the e-mail" snapshot is due
heap_later_tag = ""

PROBE_BYTES = 512                # the free heap is examined in pieces of this size

def _probe_fill(where):
    # (A function of its own, so that the list holding the pieces is gone when it returns.)
    held = [None] * 1024
    n = 0
    try:
        while n < 1024:
            b = bytearray(PROBE_BYTES)
            held[n] = b
            where[n] = uctypes.addressof(b)
            n += 1
    except MemoryError:
        pass
    return n

def heap_probe():
    # Takes all the free heap in PROBE_BYTES pieces, notes where each one lies (uctypes.addressof) and gives them all back.
    # Pieces right next to each other form a free run; the gaps between the runs are memory in use. Returns the sorted
    # addresses, or None when uctypes is missing. Only allocates and frees memory (no terminal tricks), and the table is made
    # beforehand so that nothing is needed while the heap is full.
    global heap_free_seen
    if uctypes is None:
        return None
    gc.collect()
    heap_free_seen = gc.mem_free()
    where = array.array("I", [0] * 1024)
    n = _probe_fill(where)
    scrub_stack()
    gc.collect()
    return sorted(where[:n])

def heap_runs(addrs):
    # [(start, length)] of the runs of pieces that lie next to each other
    runs = []
    start = last = addrs[0]
    for a in addrs[1:]:
        if a - last > PROBE_BYTES + 48:   # (a piece's object header can sit between two pieces)
            runs.append((start, last + PROBE_BYTES - start))
            start = a
        last = a
    runs.append((start, last + PROBE_BYTES - start))
    return runs

def heap_objects_in(f, lo, hi):
    # Writes the global objects, and the items of the lists / tuples / dicts held by the globals, that lie in the address range lo..hi
    g = globals()
    found = 0
    for name in list(g.keys()):
        v = g[name]
        hits = []
        if lo <= id(v) < hi:
            hits.append((id(v), name, v))
        if isinstance(v, (list, tuple)) and len(v) < 400:
            for i, x in enumerate(v):
                if lo <= id(x) < hi:
                    hits.append((id(x), "{}[{}]".format(name, i), x))
        elif isinstance(v, dict) and len(v) < 100:
            for k, x in v.items():
                if lo <= id(x) < hi:
                    hits.append((id(x), "{}[{}]".format(name, repr(k)), x))
        for a, nm, x in hits:
            if found < 80:
                f.write("{:08X} {} {}\r\n".format(a, nm, type(x).__name__))
            found += 1
    f.write("# {} objects found{}\r\n".format(found, "" if found < 80 else " (80 listed)"))

def heap_map_save(path, note, collect=False):
    # Saves a map of the free heap to a file and returns a one-line summary of it. The picture has one character per 1 KB:
    # "." free, ":" partly free, "#" in use (or outside the free area). Below it come the free runs and the sizes of the gaps between
    # them, and the known big buffers with their addresses (to tell what a gap is). A big free block is a long run of dots.
    if collect:
        gc.collect()
    addrs = heap_probe()
    total = gc.mem_alloc() + gc.mem_free()
    head = "# {}\r\n# uptime {} s; TLS block {} bytes; heap {} bytes, {} free before the probe\r\n".format(
        note, mono() // 1000, _tls_size(), total, heap_free_seen)
    if not addrs:
        with open(path, "w") as f:
            f.write(head + "# no free memory could be examined (uctypes missing or heap full)\r\n")
        return "heap could not be examined"
    runs = heap_runs(addrs)
    big = sorted((r[1] for r in runs), reverse=True)
    summary = "free in {} runs of at least {} bytes, largest: {}".format(
        len(runs), PROBE_BYTES, " ".join("{:.1f}K".format(x / 1024) for x in big[:8]))
    base = addrs[0] & ~1023
    nk = (runs[-1][0] + runs[-1][1] - 1 - base) // 1024 + 1
    cov = array.array("H", [0] * nk)
    for s, l in runs:
        e = s + l
        k = (s - base) // 1024
        while k < nk and base + k * 1024 < e:
            lo = max(s, base + k * 1024)
            hi = min(e, base + k * 1024 + 1024)
            cov[k] += hi - lo
            k += 1
    with open(path, "w") as f:
        f.write(head)
        f.write("# {}\r\n".format(summary))
        f.write("# picture: one character = 1 KB, starting at the address on the left; . free, : partly free, # in use or outside the free area\r\n")
        for i in range(0, nk, 64):
            f.write("{:08X} ".format(base + i * 1024) + "".join("." if c >= 920 else ":" if c >= 100 else "#" for c in cov[i:i + 64]) + "\r\n")
        f.write("# free runs in address order: start, bytes free, bytes in use before it\r\n")
        prev = None
        for s, l in runs:
            f.write("{:08X} {:7d} {}\r\n".format(s, l, "-" if prev is None else s - prev))
            prev = s + l
        f.write("# big buffers (address, size, name): what the gaps between the runs are made of\r\n")
        known = []
        if _tls_size():
            known.append((_tls_addr(), _tls_size(), "TLS block"))
        for i, blk in enumerate(clip_blocks):
            known.append((uctypes.addressof(blk), len(blk), "sound clip block {}".format(i)))
        if clip_raw is not None:
            known.append((uctypes.addressof(clip_raw), len(clip_raw) * 2, "sound clip working buffer"))
        for nm, arr in (("learn times", learn_ft), ("learn levels", learn_fr), ("learn strengths", learn_fq), ("learn freqs", learn_ff)):
            if arr is not None:
                known.append((uctypes.addressof(arr), len(arr) * 2, nm))
        for a, l, nm in sorted(known):
            f.write("{:08X} {:7d} {}\r\n".format(a, l, nm))
        if tls_old_len:
            f.write("# the block handed to the last TLS handshake was at {:08X}-{:08X}; objects held by the program's globals that lie in it now:\r\n".format(
                tls_old_addr, tls_old_addr + tls_old_len))
            heap_objects_in(f, tls_old_addr, tls_old_addr + tls_old_len)
    return summary

def heap_snapshot(tag, when):
    if not debug_cfg["on"] or not debug_cfg["heap"] or not tag:
        return
    try:
        dbg("HEAP {} e-mail, {}: {}", tag, when, heap_map_save("heap_{}_{}.txt".format(tag, when), "heap map: {} e-mail, {}".format(tag, when)))
    except Exception as e:
        dbg("heap snapshot failed: {}", e)
    scrub_stack()   # the probe's pieces were still allocated when it returned: give them back from here
    gc.collect()

def heap_files():
    try:
        return sorted(n for n in os.listdir() if n.startswith("heap_") and n.endswith(".txt"))
    except OSError:
        return []

try:   # text saved before the last restart
    if dbg_buf is not None:
        with open(DEBUG_LOG_FILE, "rb") as f:
            while True:
                _chunk = f.read(256)
                if not _chunk:
                    break
                dbg_put(_chunk)
        _chunk = None
except OSError:
    pass

# Helpers -------------------------------------------------------------------
def pad(text, width):
    # manual padding (no str.ljust)
    if text is None:
        text = ""
    text = str(text)
    if len(text) >= width:
        return text[:width]
    return text + " " * (width - len(text))

def esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("'", "&#39;").replace('"', "&quot;")

def url_decode(s):
    parts = s.replace("+", " ").split("%")
    out = bytearray(parts[0].encode())
    for p in parts[1:]:
        try:
            out.append(int(p[:2], 16))
            out.extend(p[2:].encode())
        except ValueError:
            out.extend(("%" + p).encode())
    return out.decode()

def query(path):
    q = {}
    if "?" in path:
        for pair in path.split("?", 1)[1].split("&"):
            k, _, v = pair.partition("=")
            q[k] = url_decode(v)
    return q

# OLED -------------------------------------------------------------------------
def _rev8(b):
    r = 0
    for _ in range(8):
        r = (r << 1) | (b & 1)
        b >>= 1
    return r

_REV = bytes(_rev8(i) for i in range(256))  # bit-reversal table used by the 180 degree flip

class Oled(framebuf.FrameBuffer):
    # Minimal SH1106 I2C driver (128x64) in page mode;
    # the SH1106 RAM is 132 wide with the visible area starting at column 2.
    def __init__(self, width, height, i2c, addr=0x3C):
        self.flip = False
        self.width = width
        self.height = height
        self.pages = height // 8
        self.i2c = i2c
        self.addr = addr
        self.col_offset = 2   # visible area starts at RAM column 2
        self.buffer = bytearray(self.pages * width)
        super().__init__(self.buffer, width, height, framebuf.MONO_VLSB)
        self.init_display()

    def write_cmd(self, cmd):
        self.i2c.writeto(self.addr, bytes([0x80, cmd]))

    def init_display(self):
        cmds = [0xAE, 0xD5, 0x80, 0xA8, self.height - 1, 0xD3, 0x00, 0x40]
        cmds += [0xAD, 0x8B]   # DC-DC converter on
        cmds += [0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF,
                 0xD9, 0x1F, 0xDB, 0x40, 0xA4, 0xA6]
        for cmd in cmds:
            self.write_cmd(cmd)
        self.fill(0)
        self.show()
        self.write_cmd(0xAF)  # display on

    def invert(self, invert):
        self.write_cmd(0xA7 if invert else 0xA6)

    def set_flip(self, flip):
        # Rotate the image 180 degrees in software so the column offset stays valid
        self.flip = bool(flip)

    def show(self):
        w = self.width
        # The SH1106 has 132 columns of display memory. The unused ones on each side are rewritten as blank every time,
        # otherwise whatever was in them at power-up shows as garbage at the screen edge.
        padl = bytes(self.col_offset)
        padr = bytes(132 - w - self.col_offset)
        lo = 0x00
        hi = 0x10
        try:
            for page in range(self.pages):
                self.i2c.writeto(self.addr, bytes((0x00, 0xB0 | page, lo, hi)))
                if self.flip:
                    src = (self.pages - 1 - page) * w
                    row = bytearray(w)
                    for i in range(w):
                        row[i] = _REV[self.buffer[src + w - 1 - i]]
                    self.i2c.writeto(self.addr, b"\x40" + padl + row + padr)
                else:
                    self.i2c.writeto(self.addr, b"\x40" + padl + self.buffer[page * w:(page + 1) * w] + padr)
        except OSError:
            pass  # display unplugged / bus glitch: keep listening

wdt = None  # started in main()

def feed_wdt():
    if wdt:
        wdt.feed()

# The built-in 8x8 font draws a zero with a slash, which is hard to tell from an 8 on a small OLED: draw a plain oval zero instead
_ZERO = framebuf.FrameBuffer(bytearray(b"\x3c\x66\x66\x66\x66\x66\x3c\x00"), 8, 8, framebuf.MONO_HLSB)   # 6 wide, 2-pixel sides

def oled_char(fb, ch, x, y):
    if ch == "0":
        fb.blit(_ZERO, x, y)
    else:
        fb.text(ch, x, y, 1)

# 16x8 text grid on a 128x64 OLED (8x8 characters)
class OledTextGrid:
    def __init__(self, i2c, width=128, height=64):
        self.display = Oled(width, height, i2c, OLED_ADDR)
        self.char_w = 8
        self.char_h = 8
        self.cols = width // self.char_w
        self.rows = height // self.char_h
        self.buf = [[" "] * self.cols for _ in range(self.rows)]
        self.big_text = None
        self.dirty = False
        self.inverted = False
        self.display.set_flip(oled_cfg["flip"])
        self.display.fill(0)
        self.display.show()
    def invert(self, on):
        if on != self.inverted:
            self.inverted = on
            try:
                self.display.invert(on)
            except OSError:
                pass
    def draw_big(self, text, first_row, scale_y=5):
        # Large centred text (8x8 font stretched) filling the rows from first_row to the bottom
        if text == self.big_text:
            return
        self.big_text = text
        d = self.display
        top = first_row * self.char_h
        area_h = d.height - top
        d.fill_rect(0, top, d.width, area_h, 0)
        for r in range(first_row, self.rows):
            self.buf[r] = [" "] * self.cols
        sx = max(1, min(5, d.width // (8 * len(text))))
        sy = max(1, min(scale_y, area_h // 8))
        x0 = (d.width - 8 * sx * len(text)) // 2
        y0 = top + (area_h - 8 * sy) // 2
        glyph = framebuf.FrameBuffer(bytearray(8), 8, 8, framebuf.MONO_HLSB)
        for i, ch in enumerate(text):
            glyph.fill(0)
            oled_char(glyph, ch, 0, 0)
            # 10x10 bitmap with a blank border so neighbour lookups never go out of range
            g = [[0] * 10 for _ in range(10)]
            for gy in range(8):
                for gx in range(8):
                    g[gy + 1][gx + 1] = 1 if glyph.pixel(gx, gy) else 0
            for gy in range(8):
                for gx in range(8):
                    bx = x0 + (i * 8 + gx) * sx
                    by = y0 + gy * sy
                    if g[gy + 1][gx + 1]:
                        d.fill_rect(bx, by, sx, sy, 1)
            # Smoothing pass after all blocks are filled: fill staircase gaps, round outer corners
            for gy in range(8):
                for gx in range(8):
                    bx = x0 + (i * 8 + gx) * sx
                    by = y0 + gy * sy
                    self._smooth_block(g, gx + 1, gy + 1, bx, by, sx, sy)
            feed_wdt()
        d.show()
        self.dirty = False
        feed_wdt()
    def _tri(self, bx, by, sx, sy, top, left, frac, color):
        # Right triangle in one corner of a block; frac=1 reaches the block's far edges
        for v in range(sy):
            n = int(sx * (frac - (v + 0.5) / sy) + 0.5)
            if n <= 0:
                break
            y = by + v if top else by + sy - 1 - v
            self.display.fill_rect(bx if left else bx + sx - n, y, n, 1, color)
    def _smooth_block(self, g, x, y, bx, by, sx, sy):
        # Corner order: (dx, dy, top, left); (dx, dy) points at the two neighbours' side
        for dx, dy, top, left in ((-1, -1, True, True), (1, -1, True, False),
                                  (-1, 1, False, True), (1, 1, False, False)):
            horiz = g[y][x + dx]
            vert = g[y + dy][x]
            diag = g[y + dy][x + dx]
            if g[y][x]:
                if not (horiz or vert or diag):
                    self._tri(bx, by, sx, sy, top, left, 0.6, 0)  # round a convex corner
            elif horiz and vert and not diag:
                self._tri(bx, by, sx, sy, top, left, 1.0, 1)  # bridge a diagonal step
    def set_flip(self, flip):
        self.display.set_flip(flip)
        self.display.show()
    def write_line(self, r, text, show=True):
        # Redraw only changed cells; push to the panel now, or later with flush() when show=False
        if r < 0 or r >= self.rows:
            return
        for c, ch in enumerate(text[:self.cols]):
            if self.buf[r][c] == ch:
                continue
            self.buf[r][c] = ch
            x = c * self.char_w
            y = r * self.char_h
            self.display.fill_rect(x, y, self.char_w, self.char_h, 0)
            oled_char(self.display, ch, x, y)
            self.dirty = True
        if show:
            self.flush()
    def flush(self):
        if self.dirty:
            self.dirty = False
            self.display.show()
            feed_wdt()
    def clear(self):
        self.display.fill(0)
        self.display.show()
        self.buf = [[" "] * self.cols for _ in range(self.rows)]
        self.big_text = None
        self.dirty = False

class NullDisplay:
    # Stands in when no display answers on the I2C bus, so the watcher still works without one
    def __init__(self, cols=16, rows=8):
        self.cols = cols
        self.rows = rows
    def invert(self, on): pass
    def draw_big(self, text, first_row, scale_y=5): pass
    def set_flip(self, flip): pass
    def write_line(self, r, text, show=True): pass
    def flush(self): pass
    def clear(self): pass

i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=400000)
i2c_found = i2c.scan()
print("I2C scan:", [hex(a) for a in i2c_found])
if 0x3D in i2c_found and OLED_ADDR not in i2c_found:
    OLED_ADDR = 0x3D
display_info = "none found"
try:
    display = OledTextGrid(i2c)
    display_info = "OLED SH1106 at 0x{:02X}".format(OLED_ADDR)
except Exception as e:
    print("Display not available:", e)
    display = NullDisplay()
print("Display:", display_info)


# Audio capture and analysis ---------------------------------------------------------
# The ADC is run by its own hardware timer (exact sample rate) and read through its FIFO.
# Interrupts are off while a 16 ms frame is captured so the samples are perfectly evenly spaced.
def _chip_is_rp2350():
    try:
        return "RP2350" in os.uname().machine
    except Exception:
        return False

ADC_BASE = 0x400A0000 if _chip_is_rp2350() else 0x4004C000
ADC_DIV = 48000000 // SAMPLE_RATE - 1   # ADC clock is 48 MHz; one sample every 1 + DIV cycles

@micropython.viper
def v_capture(buf, n: int, base: int, div: int) -> int:
    # Returns 0 = ok, 1 = FIFO overflowed (samples lost), -1 = ADC never delivered data
    b = ptr16(buf)
    a = ptr32(base)
    old = int(a[0])
    cs = old - (old & 0xF00C)            # keep the other bits (temperature sensor), clear AINSEL / START_*
    a[0] = cs | 1                        # ADC enabled, input 0 (GP26), not running
    a[2] = 0xC01                         # FIFO enabled, clear old OVER / UNDER flags
    guard = 0
    while guard < 64:                    # empty the FIFO
        if (int(a[2]) & 0x100) != 0:
            break
        junk = int(a[3])
        guard += 1
    a[4] = div << 8
    a[0] = cs | 9                        # enabled + free running
    i = 0
    skip = 2                             # first conversions after switching input are discarded
    guard = 0
    while i < n:
        if guard >= 200000:
            break
        if (int(a[2]) & 0x100) == 0:
            v = int(a[3]) & 0xFFF
            guard = 0
            if skip > 0:
                skip -= 1
            else:
                b[i] = v
                i += 1
        else:
            guard += 1
    over = (int(a[2]) >> 11) & 1
    a[0] = cs | 1                        # stop
    a[4] = 0
    guard = 0
    while guard < 64:
        if (int(a[2]) & 0x100) != 0:
            break
        junk = int(a[3])
        guard += 1
    a[2] = 0                             # FIFO off again so one-shot reads (chip temperature) still work
    a[0] = old - (old & 0xC)
    if i < n:
        return -1
    return over

@micropython.native
def n_capture(buf, n, rd):
    # Fallback when the register-level capture does not work: plain read_u16() calls
    i = 0
    while i < n:
        buf[i] = rd() >> 4
        i += 1

@micropython.viper
def v_sum(buf, n: int) -> int:
    b = ptr16(buf)
    s = 0
    i = 0
    while i < n:
        s += int(b[i])
        i += 1
    return s

@micropython.viper
def v_peak(buf, n: int, mean: int) -> int:
    b = ptr16(buf)
    m = 0
    i = 0
    while i < n:
        d = int(b[i]) - mean
        if d < 0:
            d = -d
        if d > m:
            m = d
        i += 1
    return m

@micropython.viper
def v_scale(buf, out, n: int, mean: int, shift: int) -> int:
    # Removes the DC level, scales to about +-255 and stores x + 512; returns the sum of squares
    b = ptr16(buf)
    o = ptr16(out)
    ss = 0
    i = 0
    while i < n:
        d = (int(b[i]) - mean) >> shift
        ss += d * d
        o[i] = d + 512
        i += 1
    return ss

@micropython.viper
def v_goertzel(x, n: int, cf, nb: int, pw):
    # Fixed-point Goertzel filter bank. cf holds 2*cos(w)*4096 + 8192; pw receives the tone power / 256
    xp = ptr16(x)
    cp = ptr32(cf)
    pp = ptr32(pw)
    k = 0
    while k < nb:
        c = int(cp[k]) - 8192
        s1 = 0
        s2 = 0
        i = 0
        while i < n:
            s0 = int(xp[i]) - 512 + ((c * s1) >> 12) - s2
            s2 = s1
            s1 = s0
            i += 1
        p1 = s1 >> 4
        p2 = s2 >> 4
        p = p1 * p1 + p2 * p2 - (((c * p1) >> 12) * p2)
        if p < 0:
            p = 0
        pp[k] = p
        k += 1

@micropython.viper
def v_decim(raw, dst, off: int, n_out: int, k: int, dc: int, gk: int):
    # Averages groups of k raw 12-bit samples into signed 16-bit samples (DC removed, x16 gain; gk = 4096 / k)
    r = ptr16(raw)
    d = ptr16(dst)
    i = 0
    while i < n_out:
        s = 0
        j = 0
        base = i * k
        while j < k:
            s += int(r[base + j])
            j += 1
        x = ((s - dc) * gk) >> 8
        if x > 32767:
            x = 32767
        if x < -32768:
            x = -32768
        d[off + i] = x & 0xFFFF
        i += 1

@micropython.viper
def v_peak16(buf, n: int) -> int:
    p = ptr16(buf)
    m = 0
    i = 0
    while i < n:
        x = int(p[i])
        if x >= 32768:
            x -= 65536
        if x < 0:
            x = -x
        if x > m:
            m = x
        i += 1
    return m

@micropython.viper
def v_gain16(buf, n: int, g: int):
    # Multiplies signed 16-bit samples by g / 16
    p = ptr16(buf)
    i = 0
    while i < n:
        x = int(p[i])
        if x >= 32768:
            x -= 65536
        x = (x * g) >> 4
        if x > 32767:
            x = 32767
        if x < -32768:
            x = -32768
        p[i] = x & 0xFFFF
        i += 1

class Mic:
    def __init__(self):
        self.adc = machine.ADC(Pin(MIC_PIN))
        self.raw = array.array("H", [0] * FRAME_N)
        self.scaled = array.array("H", [0] * FRAME_N)
        self.use_hw = True
        self.fs = SAMPLE_RATE
        self.method = "not started"
        self.cap_us = 0
        self.lost_frames = 0
        # results of the last analysed frame
        self.mean = 0
        self.rms = 0.0
        self.frac = 0.0
        self.freq = 0.0
        self.build_bins()

    def build_bins(self):
        # One Goertzel bin per FFT bin between BAND_LOW_HZ and BAND_HIGH_HZ
        n = FRAME_N
        self.kmin = int(BAND_LOW_HZ * n / self.fs + 0.999)
        kmax = int(BAND_HIGH_HZ * n / self.fs)
        self.nb = kmax - self.kmin + 1
        self.cf = array.array("i", [int(round(2 * math.cos(2 * math.pi * (self.kmin + k) / n) * 4096)) + 8192
                                    for k in range(self.nb)])
        self.pw = array.array("i", [0] * self.nb)

    def start(self):
        # Pick the capture method: ADC registers if a test capture looks right, otherwise read_u16()
        ok = False
        try:
            good = 0
            for _ in range(3):
                feed_wdt()
                if self.capture():
                    expect = FRAME_N * 1000000 // SAMPLE_RATE
                    if expect * 0.7 < self.cap_us < expect * 1.6:
                        good += 1
            ok = good >= 2
        except Exception as e:
            print("Hardware capture failed:", e)
        if ok:
            self.method = "ADC FIFO, {} Hz".format(SAMPLE_RATE)
        else:
            self.use_hw = False
            self.method = "read_u16 (fallback)"
            self.capture()
            self.capture()
            self.fs = int(FRAME_N * 1000000 / max(1, self.cap_us))
            self.build_bins()
            self.method = "read_u16 (fallback), {} Hz".format(self.fs)
        print("Mic:", self.method)

    def capture(self, buf=None, n=FRAME_N, div=None):
        if buf is None:
            buf = self.raw
        for _ in range(3):
            irq = machine.disable_irq()
            t0 = time.ticks_us()
            try:
                if self.use_hw:
                    r = v_capture(buf, n, ADC_BASE, ADC_DIV if div is None else div)
                else:
                    n_capture(buf, n, self.adc.read_u16)
                    r = 0
            finally:
                machine.enable_irq(irq)
            self.cap_us = time.ticks_diff(time.ticks_us(), t0)
            if r == 0:
                return True
            self.lost_frames += 1
        return False

    def analyze(self):
        n = FRAME_N
        mean = v_sum(self.raw, n) // n
        peak = v_peak(self.raw, n, mean)
        shift = 0
        while (peak >> shift) > 255:
            shift += 1
        ss = v_scale(self.raw, self.scaled, n, mean, shift)
        self.mean = mean
        self.rms = math.sqrt(ss / n) * (1 << shift)
        if ss == 0:
            self.frac = 0.0
            self.freq = 0.0
            return
        v_goertzel(self.scaled, n, self.cf, self.nb, self.pw)
        pw = self.pw
        pmax = 0
        k = 0
        for i in range(self.nb):
            v = pw[i]
            if v > pmax:
                pmax = v
                k = i
        lo = pw[k - 1] if k > 0 else 0
        hi = pw[k + 1] if k < self.nb - 1 else 0
        tot = pmax + lo + hi
        # fraction of the whole frame's energy that sits in the strongest tone (1.0 = pure tone)
        frac = 512.0 * tot / (n * ss)
        self.frac = 1.0 if frac > 1.0 else frac
        self.freq = (self.kmin + k + ((hi - lo) / tot if tot else 0.0)) * self.fs / n

# Alarm detection: turns tone / no-tone frames into beeps and recognises the alarm patterns ------------
SHORT_NAMES = {"Smoke alarm": "SMOKE ALARM", "CO alarm": "CO ALARM",
               "Continuous alarm tone": "ALARM TONE", "Repeating alarm beeps": "ALARM BEEPS",
               "Test alarm (simulated)": "TEST ALARM"}
SIM_KIND = "Test alarm (simulated)"

def join_dropouts(segs, limit, cap=DROPOUT_MS):
    # A brief dropout in the middle of a beep (the tone fails the strength test for a few frames) splits it in two. Beeps of
    # the list that are no further apart than DROPOUT_MS (cap), or than limit (a fraction of the alarm's own gap, so that real
    # gaps are never closed), are joined into one beep. Returns a new list; the beeps handed in are not changed.
    limit = min(cap, limit)
    out = []
    for s in segs:
        p = out[-1] if out else None
        if p is not None and s[0] - p[1] <= limit:
            out[-1] = [p[0], s[1], (p[2] + s[2]) / 2] + list(p[3:])
        else:
            out.append(s)
    return out

class Detector:
    def __init__(self):
        self.segs = []        # finished beeps: [start_ms, end_ms, freq_hz, peak_rms, peak_tone_fraction, frames, start_cut, end_cut]
        self.cur = None       # beep in progress: [start_ms, end_ms, freq_sum, frames, peak_rms, peak_tone_fraction, start_cut]
        self.blind_ms = 0     # learning only: frames further apart than this are a pause in listening (0 = not tracked)
        self.last_t1 = None
        self.blinds = []      # learning only: stretches (start_ms, end_ms) in which the Pico was not listening
        # start_cut / end_cut (learning only): the beep's start / end fell into a pause in listening (or the learn window), so it is unknown
        self.last_tone = None
        self.changed = False
        self.kind = None      # alarm in progress
        self.freq = 0
        self.tag = "ALARM"    # short name of the alarm in progress (OLED / email)
        self.cand = ""        # text for the web page: pattern being matched
        self.tdef = None      # learned tone definition behind the alarm in progress (None for built-in rules)
        self._hit = None
        self.pend = None      # built-in pattern match waiting for the tone to repeat: [kind, freq, tag, t_matched, ms_heard_since]
        self.log = False      # write beeps / decisions to the debug log (only the main detector, not the learn one)
        self.stalls = []      # stretches (start_ms, end_ms) in which the Pico was not listening
        self.merge_ms = 0     # gaps up to this inside a beep are bridged (0 = MERGE_GAP_MS)
        self.subs = {}        # loudness-gated learned tones: id(tone definition) -> Detector that hears beeps by loudness (see feed_levels)

    def feed_levels(self, t0, t1, freq, rms, frac):
        # Learned tones with a level (lvl) are heard by loudness instead of tone purity: a horn's tone swells and fades, so the purity
        # test cuts its loud part into pieces and keeps the faint tails, while "loud near the pitch" gives clean beeps of a steady
        # length. Each such tone has its own little detector (sharing this one's list of stretches not listened to).
        want = 0
        for d in tones:
            if not d["on"] or not level_gated(d):
                continue
            want += 1
            s = self.subs.get(id(d))
            if s is None:
                s = self.subs[id(d)] = Detector()
                s.stalls = self.stalls
                if d["dist"]:
                    s.merge_ms = DIST_MERGE_MS
            off = abs(freq - d["freq"])
            if d["dist"]:
                lvl = dist_threshold(d)
                ftol = min(d["tol"], FAINT_TOL_MAX)
            else:
                lvl = d["lvl"]
                ftol = max(d["tol"], d["freq"] * LEVEL_FREQ_FRAC)
            tone = rms >= lvl and off <= ftol
            s.update(t0, t1, tone, freq if off <= d["tol"] else d["freq"], rms, frac)
            if tone and self.kind is not None and self.tdef is d:
                self.last_tone = t1
        if len(self.subs) > want:   # a tone was edited, switched off or deleted
            ids = set(id(d) for d in tones if d["on"] and level_gated(d))
            for k in [k for k in self.subs if k not in ids]:
                del self.subs[k]

    def _close(self, cut_end=False):
        c = self.cur
        self.cur = None
        if c is None or c[1] - c[0] < MIN_SEG_MS:
            return
        f = c[2] / c[3]
        if self.segs:
            p = self.segs[-1]
            if (c[0] - p[1] <= ECHO_GAP_MS and c[1] - c[0] < ECHO_MAX_MS and c[4] < p[3] * ECHO_LEVEL
                    and abs(f - p[2]) <= FREQ_TOL_HZ and not (c[6] or cut_end)):
                # a short, much weaker fragment of the same tone right after a strong beep is its decay / echo, not a beep
                # of its own (it would turn a group of 3 beeps into 4 and break the smoke pattern)
                if self.log:
                    dbg("echo ignored: {} ms, level {} right after a beep of level {}", c[1] - c[0], int(c[4]), int(p[3]))
                return
            if c[0] - p[1] <= (self.merge_ms or MERGE_GAP_MS) and abs(f - p[2]) <= FREQ_TOL_HZ:
                if self.log:
                    dbg("beep part joined to the previous beep (gap {} ms): now {} ms long", c[0] - p[1], c[1] - p[0])
                p[1] = c[1]
                p[3] = max(p[3], c[4])
                p[4] = max(p[4], c[5])
                p[5] += c[3]
                p[7] = cut_end
                return
        self.segs.append([c[0], c[1], f, c[4], c[5], c[3], c[6], cut_end])
        if self.log:
            dbg("beep: starts {:.2f} s, {} ms long, {} Hz, level {}, tone strength {}%", c[0] / 1000, c[1] - c[0], int(f), int(c[4]), int(c[5] * 100))
        if len(self.segs) > 150:
            del self.segs[0]
        self.changed = True

    def note_stall(self, a, b):
        # The Pico was not listening between a and b (ms)
        self.stalls.append((a, b))
        while len(self.stalls) > 12 or (len(self.stalls) > 1 and b - self.stalls[0][1] > HISTORY_MS):
            del self.stalls[0]

    def _stalled(self, g):
        # True when a stretch of not listening overlaps the beeps of group g
        a = g[0][0] - 300
        b = g[-1][1] + 300
        for s0, s1 in self.stalls:
            if s0 <= b and s1 >= a:
                return True
        return False

    def update(self, t0, t1, tone, freq, rms=0.0, frac=0.0):
        cut = False
        if self.blind_ms:
            # Learning: when the Pico was not listening between two frames, nothing is known about that stretch. A beep in
            # progress ends there with an unknown end (it must not be joined to a tone heard afterwards, which could be a
            # second beep), and a tone heard right after it (or at the very start) has an unknown start.
            if self.last_t1 is None:
                cut = True
            elif t0 - self.last_t1 > self.blind_ms:
                self.blinds.append((self.last_t1, t0))
                if len(self.blinds) > 200:
                    del self.blinds[0]
                self._close(True)
                cut = True
            self.last_t1 = t1
        if tone:
            p = self.pend
            if p is not None and t0 - p[3] >= CONFIRM_MIN_MS and abs(freq - p[1]) <= FREQ_TOL_HZ:
                p[4] += t1 - t0
            c = self.cur
            if c is not None and abs(freq - c[2] / c[3]) > FREQ_TOL_HZ:
                self._close()
                c = None
            if c is None:
                self.cur = [t0, t1, freq, 1, rms, frac, cut]
            else:
                c[1] = t1
                c[2] += freq
                c[3] += 1
                if rms > c[4]:
                    c[4] = rms
                if frac > c[5]:
                    c[5] = frac
            if self.kind is None or self._holds(freq):
                self.last_tone = t1
        elif self.cur is not None:
            self._close()
        while self.segs and t1 - self.segs[0][1] > HISTORY_MS:
            del self.segs[0]

    def _holds(self, freq):
        # While an alarm is in progress, only sound that still looks like that alarm keeps it going; other tones
        # (a hum, another device) must not hold it open. A beep pattern also has to keep its beep length, so a
        # long drone at the same pitch does not count.
        d = self.tdef
        if d is None:
            return abs(freq - self.freq) <= FREQ_TOL_HZ
        if abs(freq - d["freq"]) > d["tol"]:
            return False
        if level_gated(d):
            return False   # held by its own loudness detector (feed_levels)
        if d["count"] == 0:
            return True
        c = self.cur
        return c is not None and c[1] - c[0] <= d["beep"] + max(150, d["beep"] * 0.4)

    @staticmethod
    def group_kind(g):
        # 3 long beeps (about 0.5 s) = smoke alarm; 4 short beeps (about 0.1 s) = CO alarm
        n = len(g)
        if n != 3 and n != 4:
            return None
        co = n == 4
        dlo, dhi = (50, 280) if co else (300, 1200)
        glo, ghi = (50, 280) if co else (100, 900)
        for i in range(n):
            d = g[i][1] - g[i][0]
            if d < dlo or d > dhi:
                return None
            if i:
                gap = g[i][0] - g[i - 1][1]
                if gap < glo or gap > ghi:
                    return None
        return "CO alarm" if co else "Smoke alarm"

    @staticmethod
    def same_group(a, b):
        # Two groups of one alarm have the same pitch and beep length
        fa = sum(s[2] for s in a) / len(a)
        fb = sum(s[2] for s in b) / len(b)
        da = sum(s[1] - s[0] for s in a) / len(a)
        db = sum(s[1] - s[0] for s in b) / len(b)
        return abs(fa - fb) <= 200 and abs(da - db) <= max(60, max(da, db) * 0.35)

    def beeps_recent(self, now, window_ms=20000):
        return sum(1 for s in self.segs if now - s[1] <= window_ms)

    def _stall_between(self, a, b):
        # True when a stretch of not listening overlaps the time from a to b (ms)
        for s0, s1 in self.stalls:
            if s0 <= b and s1 >= a:
                return True
        return False

    def _stall_len(self, a, b):
        # Longest stretch of not listening (ms) that overlaps the time from a to b
        m = 0
        for s0, s1 in self.stalls:
            if s0 <= b and s1 >= a and s1 - s0 > m:
                m = s1 - s0
        return m

    def _match_tone(self, d, now):
        # Checks one learned alarm definition; returns the tone frequency when its pattern was just heard enough times
        f, tol, n = d["freq"], d["tol"], d["count"]
        src = self   # whose beeps are looked at: this detector's, or the loudness detector of a level-gated tone
        if level_gated(d):
            src = self.subs.get(id(d))
            if src is None:
                return None
        if n == 0:   # steady tone
            c = src.cur
            if c is not None and abs(c[2] / c[3] - f) <= tol and now - c[0] >= d["beep"]:
                return c[2] / c[3]
            return None
        if not src.changed:
            return None
        if src is not self:
            src.changed = False
        mine = [s for s in src.segs if abs(s[2] - f) <= tol]
        if n == 1 and d["beep"] >= WARBLE_MIN_MS and d["pause"]:
            # a wavy tone: its fragments (irregular gaps well under the pause) are one long beep
            segs = join_dropouts(mine, d["pause"] * 0.5, d["pause"])
        else:
            segs = join_dropouts(mine, (d["gap"] or d["pause"]) * 0.4)
        pause = d["pause"] or max(1200, d["gap"] * 3)   # 0 = a single burst was learned (e.g. a CO test): the pause between bursts is unknown
        tb = max(150, d["beep"] * 0.4)
        tg = max(100, d["gap"] * 0.5)
        tp = max(200, pause * 0.3) if n == 1 else max(600, pause * 0.35)
        tp2 = max(200, d["pause2"] * 0.3) if n == 1 else max(600, d["pause2"] * 0.35)
        groups = []
        if n == 1:
            groups = [[s] for s in segs]
        else:
            thr = (d["gap"] + pause) / 2
            for s in segs:
                if groups and s[0] - groups[-1][-1][1] <= thr:
                    groups[-1].append(s)
                else:
                    groups.append([s])
        # Like the built-in rules, a group that does not fit because the Pico was not listening while it sounded (web page,
        # e-mail...) still counts as a cycle - once in a chain - instead of starting the count again, and so does a whole
        # cycle that fell into such a stretch. Neither is used for the frequency.
        cnt = 0
        nxt = None
        nxt_hurt = False
        skipped = False
        fsum = 0
        fn = 0
        glen = n * d["beep"] + (n - 1) * d["gap"]
        for g in reversed(groups):   # trailing run of complete, correctly spaced groups
            ok = len(g) == n
            if ok:
                for i in range(n):
                    if abs(g[i][1] - g[i][0] - d["beep"]) > tb:
                        ok = False
                        break
                    if i and abs(g[i][0] - g[i - 1][1] - d["gap"]) > tg:
                        ok = False
                        break
            hurt = False
            if (not ok and nxt is not None and not skipped and len(g) <= n + 1
                    and g[-1][1] - g[0][0] <= glen + tb and self._stalled(g)):
                ok = hurt = True   # damaged by a pause in listening
            if ok and nxt is not None and d["pause"]:
                gp = nxt[0][0] - g[-1][1]
                fits = abs(gp - d["pause"]) <= tp or (d["pause2"] > 0 and abs(gp - d["pause2"]) <= tp2)
                if not fits and (hurt or nxt_hurt):
                    # a damaged group's edge beeps can be missing, which only makes the gap to it longer, by at most the time not listened
                    fits = d["pause"] - tp <= gp <= d["pause"] + tp + self._stall_len(g[0][0] - 300, nxt[-1][1] + 300)
                if not fits and not skipped and abs(gp - (2 * d["pause"] + glen)) <= tp * 2 and self._stall_between(g[-1][1], nxt[0][0]):
                    fits = True   # a whole cycle in between was never heard
                    skipped = True
                    cnt += 1
                ok = fits
            if not ok:
                break
            cnt += 1
            nxt = g
            nxt_hurt = hurt
            if hurt:
                skipped = True
            else:
                for s in g:
                    fsum += s[2]
                    fn += 1
        if cnt and not self.cand:
            self.cand = "{}: {} of {} cycles".format(d["name"], cnt, d["cycles"])
        if cnt >= d["cycles"]:
            return fsum / fn
        return None

    def _detect(self, now):
        # Learned alarms are checked first, then the built-in smoke / CO / steady-tone / regular-beep rules
        if self.changed:
            self.cand = ""
        for d in tones:
            if d["on"]:
                f = self._match_tone(d, now)
                if f:
                    self._hit = d
                    return d["name"], f, TYPE_TAGS[d["type"]]
        r = self._detect_builtin(now)
        if r:
            self._hit = None
            return r[0], r[1], SHORT_NAMES.get(r[0], "ALARM")
        return None

    def _detect_builtin(self, now):
        c = self.cur
        if (detect_cfg["cont_s"] and c is not None and now - c[0] >= detect_cfg["cont_s"] * 1000
                and BUILTIN_LOW_HZ <= c[2] / c[3] <= BUILTIN_HIGH_HZ):
            return "Continuous alarm tone", c[2] / c[3]
        if not self.changed:
            return None
        self.changed = False
        segs = [s for s in self.segs if BUILTIN_LOW_HZ <= s[2] <= BUILTIN_HIGH_HZ]
        groups = []
        for s in segs:
            if groups and s[0] - groups[-1][-1][1] <= GROUP_GAP_MS:
                groups[-1].append(s)
            else:
                groups.append([s])
        kinds = [self.group_kind(g) for g in groups]
        if self.log and groups:
            dbg("beep groups, last {}: {} (beeps per group / rule it fits)", min(5, len(groups)),
                " ".join("{}/{}".format(len(g), (k or "none")[:5]) for g, k in zip(groups[-5:], kinds[-5:])))
        if kinds and kinds[-1]:
            last = kinds[-1]
            cnt = 1
            ref = groups[-1]   # the last good group found so far
            i = len(groups) - 2
            plo, phi = PAUSE_RANGE_MS[last]
            span = phi
            skipped = False
            while i >= 0:
                g = groups[i]
                if kinds[i] == last and plo <= ref[0][0] - g[-1][1] <= span and self.same_group(g, ref):
                    cnt += 1
                    ref = g
                    span = phi
                elif not skipped and kinds[i] != last and self._stalled(g):
                    # a group that does not fit, but the Pico was busy and could not hear it properly (web page, e-mail...):
                    # it still counts as one cycle - once in a chain - instead of starting the count again
                    skipped = True
                    cnt += 1
                    span = phi * 2   # the pause to the next good group spans a whole cycle more
                    if self.log:
                        dbg("group of {} beeps counted as a cycle: the Pico was busy while it sounded", len(g))
                else:
                    break
                i -= 1
            need = detect_cfg["cycles"]
            if cnt >= need:
                g = groups[-1]
                return last, sum(s[2] for s in g) / len(g)
            if not self.cand:
                self.cand = "{} pattern: {} of {} cycles".format(last, cnt, need)
        if detect_cfg["other"]:
            rec = [s for s in segs if now - s[1] <= 20000]
            if len(rec) >= 8:
                iv = [rec[i][0] - rec[i - 1][0] for i in range(1, len(rec))]
                fr = [s[2] for s in rec]
                lo = min(iv)
                if lo >= 150 and max(iv) <= lo * 1.6 + 100 and max(fr) - min(fr) <= 400:
                    return "Repeating alarm beeps", sum(fr) / len(fr)
        return None

    def simulate(self, now):
        # Starts a test alarm; it ends CLEAR_S after the last tone, like a real one
        self.kind = SIM_KIND
        self.freq = 3100
        self.tag = SHORT_NAMES[SIM_KIND]
        self.last_tone = now

    def check(self, now):
        # 1 = alarm just detected, 2 = alarm just ended, 0 = nothing changed
        if self.kind is None:
            p = self.pend
            if p is not None:
                # A built-in pattern matched: it only counts as an alarm once the tone is heard again
                if p[4] >= MIN_SEG_MS:
                    self.pend = None
                    if self.log:
                        dbg("PATTERN confirmed: {} at {} Hz - the tone was heard again, alarm will be raised", p[0], int(p[1]))
                    self.kind, self.freq, self.tag = p[0], p[1], p[2]
                    self.tdef = None
                    self.last_tone = now
                    self.cand = ""
                    return 1
                if now - p[3] > CONFIRM_MAX_MS:
                    if self.log:
                        dbg("PATTERN dropped: {} was not heard again within {} s (beep history cleared)", p[0], CONFIRM_MAX_MS // 1000)
                    self.pend = None
                    self.segs = []
                    self.cand = ""
                return 0
            r = self._detect(now)
            if r:
                if self._hit is None and r[0] != "Continuous alarm tone":
                    self.pend = [r[0], r[1], r[2], now, 0]
                    if self.log:
                        dbg("PATTERN matched: {} at {} Hz - waiting for the tone to be heard again ({} to {} s later)",
                            r[0], int(r[1]), CONFIRM_MIN_MS // 1000, CONFIRM_MAX_MS // 1000)
                    self.cand = "{}: matched, waiting for it to repeat".format(SHORT_NAMES.get(r[0], r[0]))
                    return 0
                self.kind, self.freq, self.tag = r
                self.tdef = self._hit
                if self.log:
                    dbg("ALARM rule matched: {} at {} Hz{}", r[0], int(r[1]), " (learned tone)" if self._hit else "")
                self.last_tone = now
                self.cand = ""
                return 1
            return 0
        if now - self.last_tone >= CLEAR_S * 1000:
            if self.log:
                dbg("no alarm tone for {} s - the alarm is over", CLEAR_S)
            self.kind = None
            self.tdef = None
            self.segs = []
            self.cur = None
            for s in self.subs.values():
                s.segs = []
                s.cur = None
            return 2
        return 0

mic = Mic()
det = Detector()
det.log = True

# Learning a new alarm tone -------------------------------------------------------------
# While learning, the beeps heard for LEARN_S seconds are collected by a separate detector (alarm detection and
# emails are paused) and then reduced to: tone frequency, beeps per group, beep length, gap and pause.
learn_state = "idle"             # idle / running / done / failed
learn_end = 0
learn_det = None
learn_result = None
learn_msg = ""
GUESS_NOTE = "No complete group of beeps was heard, so the number of beeps per group is a best guess. "

def median(v):
    v = sorted(v)
    n = len(v)
    return v[n // 2] if n % 2 else (v[n // 2 - 1] + v[n // 2]) / 2

def gap_cut(sg, min_ratio, min_diff):
    # Position (in ms) of the first (smallest) clear jump in a sorted list of gaps, or None
    for i in range(1, len(sg)):
        if sg[i] >= min_ratio * max(sg[i - 1], 30) and sg[i] - sg[i - 1] >= min_diff:
            return (sg[i - 1] + sg[i]) / 2
    return None

def blind_info(blinds, a, b):
    # For the stretch from a to b (ms): the longest pause in listening inside it, and the longest stretch in it that was
    # listened to all the way through. (blinds are in time order)
    longest = 0
    seen = 0
    pos = a
    for s0, s1 in blinds:
        if s1 <= a:
            continue
        if s0 >= b:
            break
        if s0 > pos and s0 - pos > seen:
            seen = s0 - pos
        pos = max(pos, s1)
        d = min(s1, b) - max(s0, a)
        if d > longest:
            longest = d
    if b - pos > seen:
        seen = b - pos
    return longest, seen

def join_split_beeps(cl, blinds):
    # A pause in listening in the middle of a beep leaves two pieces: one ending and one starting in the pause. When the
    # pause is much shorter than the shortest gap seen between beeps, there was no room for a gap: it is one beep.
    gaps = [b[0] - a[1] for a, b in zip(cl, cl[1:]) if not (a[7] or b[6]) and blind_info(blinds, a[1], b[0])[0] == 0]
    if not gaps:
        return cl
    room = min(gaps) * 0.7
    out = []
    for s in cl:
        a = out[-1] if out else None
        if a is not None and a[7] and s[6] and s[0] - a[1] < room and blind_info(blinds, a[1], s[0])[0] > 0:
            out[-1] = [a[0], s[1], wmean([a, s]), max(a[3], s[3]), max(a[4], s[4]), a[5] + s[5], a[6], s[7]]
        else:
            out.append(s)
    return out

def wmean(segs):
    # Average frequency of the beeps, each counted by the number of audio frames it was heard in (= every frame averaged)
    n = sum(s[5] for s in segs)
    return sum(s[2] * s[5] for s in segs) / n

def analyze_tone(segs, blinds=()):
    # segs: beeps [start_ms, end_ms, freq_hz, level, strength, frames, start_cut, end_cut] from a Detector that noticed the
    # stretches in which the Pico was not listening (blinds). Returns (definition dict, note) or (None, reason it failed).
    # Silence before the alarm starts is ignored. Gaps come in up to three kinds: short (between beeps of a group),
    # the normal pause between groups and, if heard, a longer secondary pause that now and then replaces it.
    # A beep that starts or ends in a pause in listening is not used to measure beep lengths, and a gap with a pause in
    # listening inside is not trusted either (a beep could have sounded in it): the pattern is read from what was heard
    # completely. The frequency is simply the average of every frame of the tone, wherever it was heard.
    if not segs:
        return None, "No steady tone was heard. Make sure the alarm is sounding close to the microphone."
    best = None
    best_t = 0
    for s in segs:   # the tone that was heard for the longest total time wins
        t = sum(x[1] - x[0] for x in segs if abs(x[2] - s[2]) <= 150)
        if t > best_t:
            best_t = t
            best = s[2]
    cl = [s for s in segs if abs(s[2] - best) <= 150]
    f = wmean(cl)
    cl = [s for s in segs if abs(s[2] - f) <= 150]   # centred on the average now
    f = wmean(cl)
    freqs = [s[2] for s in cl]
    tol = min(400, max(100, int((max(freqs) - min(freqs)) / 2) + 80))
    f = int(f + 0.5)
    gaps = sorted(b[0] - x[1] for x, b in zip(cl, cl[1:]) if not (x[7] or b[6]) and blind_info(blinds, x[1], b[0])[0] == 0)
    if gaps:   # dropouts inside a beep: joined, unless they are not clearly shorter than the alarm's own gaps
        limit = min(DROPOUT_MS, median(gaps) * 0.4)
        out = []
        for s in cl:
            x = out[-1] if out else None
            if x is not None and not (x[7] or s[6]) and s[0] - x[1] <= limit and blind_info(blinds, x[1], s[0])[0] == 0:
                out[-1] = [x[0], s[1], wmean([x, s]), max(x[3], s[3]), max(x[4], s[4]), x[5] + s[5], x[6], s[7]]
            else:
                out.append(s)
        cl = out
    cl = join_split_beeps(cl, blinds)
    n = len(cl)
    chains = []   # [start, end, end_cut]: tone heard on both sides of a pause in listening, with no silence seen, is one tone
    for s in cl:
        c = chains[-1] if chains else None
        if c is not None and c[2] and s[6] and s[0] - c[1] <= 2000 and blind_info(blinds, c[1], s[0])[0] > 0:
            c[1] = s[1]
            c[2] = s[7]
        else:
            chains.append([s[0], s[1], s[7]])
    longest = max(c[1] - c[0] for c in chains)
    if longest >= LEARN_STEADY_S * 1000 or (len(chains) == 1 and longest >= LONE_TONE_MS):
        return {"freq": f, "tol": tol, "count": 0, "beep": int(min(longest * 0.6, 8000)), "gap": 0, "pause": 0,
                "pause2": 0, "cycles": 1}, ""
    whole = [s for s in cl if not s[6] and not s[7]]   # beeps heard from their start to their end
    if not whole:
        return None, "Every beep was cut off by a pause in listening, so no beep could be timed. Leave the web page alone while the Pico listens and try again."
    if n < 2:
        return None, "Only {} beep was heard at one tone. Keep the alarm sounding (a test button can be held or pressed again) and try again.".format(n)
    note = ""
    if len(whole) < n:
        note = "{} of the {} beeps were cut by pauses in listening and not used for timing. ".format(n - len(whole), n)
    durs = [s[1] - s[0] for s in whole]
    beep = int(median(durs))
    hide = min(durs) - 2 * MIN_SEG_MS   # a pause in listening shorter than this cannot hide a whole beep
    rel = []   # per pair of neighbouring beeps: (gap ms, how sure, longest stretch of it that was listened to)
    for i in range(1, n):
        a = cl[i - 1]
        b = cl[i]
        if a[7] and b[6]:
            rel.append((b[0] - a[1], "U", 0, 0))   # both beeps were cut: nothing is known about what is between them
        elif a[7] or b[6]:
            blind, seen = blind_info(blinds, a[1], b[0])
            rel.append((b[0] - a[1], "H", seen, blind))   # one beep was cut: there was silence next to the other one, so
            # they are two beeps, and the gap is at most this long
        else:
            blind, seen = blind_info(blinds, a[1], b[0])
            rel.append((b[0] - a[1], "E" if blind < hide or blind == 0 else "V", seen, blind))   # V: a beep could be hiding in it
    exact = [g[0] for g in rel if g[1] == "E"]
    if not exact:
        return None, "Pauses in listening hid every gap between the beeps, so the pattern could not be read. Leave the web page alone while the Pico listens and try again."
    cut = gap_cut(sorted(exact), 2.2, 300)
    if cut is None:   # no long pause seen completely; one can still be proven by a long stretch of silence seen inside a gap that holds a pause in listening
        top = max(exact)
        cut = max(top * 2.2, top + 300)
        if not [g for g in rel if g[1] in "VH" and g[2] >= cut]:
            cut = None
    kinds = []   # S = short gap, L = long pause, l = long pause with a pause in listening in it (a beep may be hiding next to it), ? = unknown
    for span, how, seen, blind in rel:
        if how == "E":
            kinds.append("L" if cut is not None and span >= cut else "S")
        elif how in "VH" and cut is not None and seen >= cut:
            kinds.append("l")
        elif how == "H" and cut is not None and span < cut and blind < hide:
            kinds.append("S")   # a short gap for certain (not measured, so it is not used for the gap length)
        else:
            kinds.append("?")
    usable = len(kinds) - kinds.count("?")
    if usable * 2 < n - 1:   # under half of the gaps could be used
        return None, "Pauses in listening hid too many of the gaps between the beeps ({} of {} could be used), so the pattern could not be read reliably. Leave the web page alone while the Pico listens and try again.".format(
            usable, n - 1)
    if cut is None:
        if n < 5:
            med = median(exact)
            if med >= 1500:   # beeps far apart (not a rapid burst): regular beeps; this is also how a burst whose beeps run together is heard
                return {"freq": f, "tol": tol, "count": 1, "beep": beep, "gap": 0, "pause": int(med),
                        "pause2": 0, "cycles": 2}, note
            # a single burst of beeps, e.g. one press of a CO alarm's test button; how often it repeats is unknown
            return {"freq": f, "tol": tol, "count": n, "beep": beep, "gap": int(med), "pause": 0,
                    "pause2": 0, "cycles": 2}, note
        # evenly spaced beeps (one per group), maybe with an occasional longer pause
        cut2 = gap_cut(sorted(exact), 1.5, 500)
        low = [g for g in exact if cut2 is None or g < cut2]
        high = [g for g in exact if cut2 is not None and g >= cut2]
        return {"freq": f, "tol": tol, "count": 1, "beep": beep, "gap": 0, "pause": int(median(low)),
                "pause2": int(median(high)) if high else 0, "cycles": 6}, note
    if n < 4:
        return None, "Only {} beeps at one tone were heard; at least 4 are needed for a repeating pattern. Keep the alarm sounding for a few more cycles and try again.".format(n)
    # Group sizes: beeps joined by short gaps seen completely form a run; it is a whole group only when a long pause was
    # seen completely before and after it (the first and last groups of the learn window may have been cut off by it). A
    # long pause with a pause in listening in it does not count: a beep of the group could have been lost in the pause.
    sizes = []
    size = 1
    run_max = 1
    left = False
    for k in kinds:
        if k == "S":
            size += 1
            continue
        if k == "L":
            if left:
                sizes.append(size)
            left = True
        else:   # no telling what is in it
            left = False
        if size > run_max:
            run_max = size
        size = 1
    if size > run_max:
        run_max = size
    if sizes:
        count = max(set(sizes), key=lambda z: (sizes.count(z), z))
    else:
        count = run_max   # no group was heard from its first to its last beep: the longest run of beeps heard is the best guess
        note += GUESS_NOTE
    if count > 8:
        # Far too many beeps in a row to be a counted group: a wavy tone that the detector hears in pieces. Learn each burst
        # (first to last piece, between two long pauses heard completely) as one long beep, then the pause.
        lens = []
        pauses = []
        first = 0
        left = False
        for i in range(1, n):
            k = kinds[i - 1]
            if k == "?" and rel[i - 1][0] < cut:
                k = "S"   # not heard, but too short to hold a long pause
            if k == "S":
                continue
            if k in "Ll":
                pauses.append(rel[i - 1][0])
            if left and k in "Ll" and not cl[first][6] and not cl[i - 1][7]:
                lens.append(cl[i - 1][1] - cl[first][0])
            left = k in "Ll"
            first = i
        if lens and median(lens) >= WARBLE_MIN_MS:
            pe = sorted(g[0] for k, g in zip(kinds, rel) if k == "L" and g[1] == "E") or sorted(pauses)
            return {"freq": f, "tol": tol, "count": 1, "beep": int(median(lens)), "gap": 0, "pause": int(median(pe)),
                    "pause2": 0, "cycles": 3}, note.replace(GUESS_NOTE, "") + "A wavy tone: heard as many short beeps, learned as one long beep. "
    if count < 2 or count > 8:
        return None, "The beep pattern was not regular enough to learn. Try again with the alarm closer to the microphone."
    shorts = [g[0] for k, g in zip(kinds, rel) if k == "S" and g[1] == "E"]
    longs = sorted(g[0] for k, g in zip(kinds, rel) if k == "L" and g[1] == "E")
    if not longs:
        longs = sorted(g[0] for k, g in zip(kinds, rel) if k == "l")   # only seen across pauses in listening
        note += "The pause between groups was only seen across a pause in listening, so it is approximate. "
    cut2 = gap_cut(longs, 1.5, 500) if len(longs) >= 2 else None
    pause = [g for g in longs if cut2 is None or g < cut2]
    pause2 = [g for g in longs if cut2 is not None and g >= cut2]
    return {"freq": f, "tol": tol, "count": count, "beep": beep,
            "gap": int(median(shorts)), "pause": int(median(pause)),
            "pause2": int(median(pause2)) if pause2 else 0, "cycles": 2}, note

def describe_tone(d):
    s = describe_tone_pattern(d)
    if d.get("dist"):
        return s + " (heard against the room's idle sound level: {}% of it or more)".format(d["rel"])
    return s + " (heard by loudness, level {} or more)".format(d["lvl"]) if d.get("lvl") else s

def describe_tone_pattern(d):
    if d["count"] == 0:
        return "Steady tone at {} Hz, heard for at least {:.1f} s".format(d["freq"], d["beep"] / 1000)
    extra = ", and now and then a longer {:.1f} s pause".format(d["pause2"] / 1000) if d["pause2"] else ""
    if d["count"] == 1 and d["beep"] >= WARBLE_MIN_MS and d["pause"]:
        return "A wavy tone at {} Hz, about {:.1f} s long, then a {:.1f} s pause".format(d["freq"], d["beep"] / 1000, d["pause"] / 1000)
    if d["count"] == 1:
        return "Regular beeps at {} Hz, {} ms long, every {:.1f} s{}".format(
            d["freq"], d["beep"], (d["beep"] + d["pause"]) / 1000, extra)
    if not d["pause"]:
        return "A burst of {} beeps at {} Hz ({} ms each, {} ms apart)".format(d["count"], d["freq"], d["beep"], d["gap"])
    return "{} beeps at {} Hz ({} ms each, {} ms apart), then a {:.1f} s pause{}".format(
        d["count"], d["freq"], d["beep"], d["gap"], d["pause"] / 1000, extra)

# Analysis report of the last learn run: every audio frame is recorded (time, level, tone strength, frequency) so the
# beeps the Pico heard can be checked afterwards (download from the learn page, or e-mailed when learning ends).
LEARN_REC_N = LEARN_S * 64       # frames kept (about the most the Pico can capture in LEARN_S seconds)
LEARN_EMAIL_AUTO = True          # e-mail the analysis after every learn run when e-mail alerts are enabled
learn_ft = learn_fr = learn_fq = learn_ff = learn_fl = learn_hist = None   # allocated after the sound clip buffer (see below)
learn_fn = 0
learn_fbase = 0
learn_segs = []
learn_blinds = []                # stretches (start_ms, end_ms) in which the Pico was not listening during the last learn run
learn_gate = ""                  # set when the last run was read by loudness (see learn_by_level): what counted as a tone
learn_note = ""
learn_email_pending = False
learn_email_status = ""

def learn_fragmented(segs):
    # True when the beeps heard by tone purity look chopped up: a good share of them are faint fragments next to the loud ones
    # (a swelling / fading tone like a car horn's: the loud middle fails the purity test while the faint tails pass it)
    if len(segs) < 6:
        return False
    top = max(s[3] for s in segs)
    return sum(1 for s in segs if s[3] < top * 0.5) * 7 >= len(segs)

def copy_segs(src):
    out = [None] * len(src)   # (one block of the exact size: a list built by appending grows by doubling, up to 1 KB for 150 beeps)
    for i in range(len(src)):
        out[i] = list(src[i])
    return out

def learn_by_level(beat_ms=0):
    # Second reading of the recorded frames for a sound that is loud against a quiet background but not a pure tone all the way
    # (a car horn swells and fades, and the MAX9814's gain follows it): a beep is every stretch louder than a level between the quiet
    # and the loud frames, near the pitch of the loud ones. Returns (definition with "lvl" set, remark) or (None, "") when the
    # recording has no such loud / quiet contrast. Replaces the recorded tone flags and the beep list with what it found, unless
    # beat_ms is given and the beeps found add up to less sound than that (the reading by tone purity explained as much).
    global learn_segs, learn_blinds, learn_gate
    n = learn_fn
    if learn_ft is None or learn_hist is None or n < 100:
        return None, ""
    # (the levels are counted, not sorted as a list of all the frames: a list of the whole recording is a block of several KB, which a
    # loud room's heap does not have - the analysis then failed with a MemoryError and the web page stopped answering)
    for v in range(2048):
        learn_hist[v] = 0
    for i in range(n):
        v = learn_fr[i]
        learn_hist[v if v < 2047 else 2047] += 1   # (levels are far below 2047 counts)
    floor = peak = None
    seen = 0
    for v in range(2048):
        seen += learn_hist[v]
        if floor is None and seen > n // 5:
            floor = v
        if seen > n * 9 // 10:
            peak = v
            break
    dist = False
    if peak < max(40, floor * 3):
        # not loud against the background: a faint alarm (another room, far away) is still a clear step above the room's idle level
        if peak < floor * DIST_LEARN_RATIO or peak - floor <= DIST_MIN_MARGIN:
            return None, ""
        dist = True
    lvl = int(floor + (peak - floor) * LEVEL_GATE_FRAC)
    if dist:
        lvl = max(lvl, int(floor) + DIST_MIN_MARGIN)
    hist = [0] * 130   # loud frames per 50 Hz band (a dict that grows is several blocks of 1 KB and more)
    first = [0] * 130   # where in the recording a band was first heard: of equal bands the earliest wins, as before
    loud_n = 0
    for i in range(n):
        if learn_fr[i] >= lvl:
            b = learn_ff[i] // 50
            if b > 127:
                b = 127
            if not hist[b]:
                first[b] = i
            hist[b] += 1
            loud_n += 1
    if not loud_n:
        return None, ""
    best = max((b for b in range(128) if hist[b]), key=lambda b: (hist[b] + (hist[b - 1] if b else 0) + hist[b + 1], -first[b]))
    ssum = scnt = 0
    for i in range(n):
        if learn_fr[i] >= lvl and abs(learn_ff[i] - best * 50 - 25) <= 100:
            ssum += learn_ff[i]
            scnt += 1
    if scnt < 5:
        return None, ""
    f0 = ssum / scnt
    ftol = FAINT_TOL_MAX if dist else max(150, f0 * LEVEL_FREQ_FRAC)
    if dist:
        # a faint sound is only taken for an alarm when its pitch stays put: a wandering one would be mixed up with voices and music
        loud = sum(1 for i in range(n) if learn_fr[i] >= lvl)
        steady = sum(1 for i in range(n) if learn_fr[i] >= lvl and abs(learn_ff[i] - f0) <= ftol)
        if steady * 10 < loud * 7:
            return None, ("This alarm was too faint to tell from other sounds: its pitch is not steady (only {}% of its sound is within +-{} Hz of "
                          "{} Hz), so television, voices and music would set it off. Learn it again with the alarm closer to the microphone.").format(
                steady * 100 // max(loud, 1), int(ftol), int(f0))
    d = Detector()
    d.blind_ms = LEARN_BLIND_MS
    if dist:
        d.merge_ms = DIST_MERGE_MS
    for i in range(n):
        f = learn_ff[i]
        off = abs(f - f0)
        tone = learn_fr[i] >= lvl and off <= ftol
        t0 = learn_ft[i] + learn_fbase
        d.update(t0, t0 + FRAME_MS, tone, f if off <= 150 else f0, learn_fr[i], learn_fq[i] / 1000)
    d._close(True)
    res, msg = analyze_tone(d.segs, d.blinds)
    if res is None or (beat_ms and sum(s[1] - s[0] for s in d.segs) < beat_ms):
        return None, ""
    for i in range(n):
        learn_fl[i] = 1 if (learn_fr[i] >= lvl and abs(learn_ff[i] - f0) <= ftol) else 0
    learn_segs = copy_segs(d.segs)
    learn_blinds = list(d.blinds)
    if dist:
        # kept as a percentage of the idle level, so that the tone follows the idle level of the room (a furnace running...)
        res["lvl"] = 0
        res["dist"] = True
        res["rel"] = max(110, min(1000, int(lvl * 100 / max(floor, 1))))
        learn_gate = "level >= {} (idle level about {}, alarm about {}: {}% of idle) and strongest tone within {} Hz of {} Hz".format(
            lvl, floor, peak, res["rel"], int(ftol), int(f0))
        return res, ("Heard as a faint alarm: its beeps are only a little louder than the room's idle sound, so they are not recognized "
                     "by tone purity. Faint alarm detection is switched on for it: a beep is any sound near its pitch that is {}% or more "
                     "of the room's idle level, which the Pico keeps track of. ".format(res["rel"]) + msg)
    res["lvl"] = lvl
    learn_gate = "level >= {} (quiet about {}, loud about {}) and strongest tone within {} Hz of {} Hz".format(
        lvl, floor, peak, int(ftol), int(f0))
    return res, ("Heard as loud beeps against a quiet background (a beep is any sound louder than level {}), not as a pure tone. ".format(lvl) + msg)

def learn_record(t, rms, frac, freq, tone):
    global learn_fn
    i = learn_fn
    if learn_ft is None or i >= LEARN_REC_N:
        return
    learn_ft[i] = t - learn_fbase
    learn_fr[i] = min(65535, int(rms))
    learn_fq[i] = int(frac * 1000)
    learn_ff[i] = min(65535, int(freq))
    learn_fl[i] = 1 if tone else 0
    learn_fn = i + 1

def learn_summary_lines():
    lines = ["Red Alert Alarm Watcher - learn analysis",
             "Taken: " + (fmt_time(time.time()) if clock_synced else "clock not synced"),
             "Result: " + (learn_note or "(none)"),
             "Audio frames recorded: {} in {:.1f} s (one frame is about {} ms of sound)".format(
                 learn_fn, (learn_ft[learn_fn - 1] / 1000) if learn_fn and learn_ft else 0, FRAME_MS),
             "Counted as a tone when " + ("level >= {} and tone strength >= {:.2f}".format(MIN_RMS, tone_threshold())
                                          if not learn_gate else learn_gate + " (re-read by loudness: the 'counted' column below follows this rule)"),
             "Idle sound level of this room (when nothing is sounding): " + idle_text(),
             "Tone bursts shorter than {} ms are ignored; a gap of {} ms or less inside a beep is bridged".format(MIN_SEG_MS, MERGE_GAP_MS),
             "Pauses in listening (longer than {} ms between audio frames): {}, {} ms in all{}".format(
                 LEARN_BLIND_MS, len(learn_blinds), sum(int(b - a) for a, b in learn_blinds),
                 "".join(" [{}-{}]".format(int(a - learn_fbase), int(b - learn_fbase)) for a, b in learn_blinds[:12])),
             "Beeps heard: {} ('cut' = its start or end fell into a pause in listening, so it is not used for timing)".format(len(learn_segs))]
    prev = None
    for i, s in enumerate(learn_segs):
        lines.append("  beep {}: starts {} ms, lasts {} ms, {} Hz, level {}, tone strength {}%, gap before it {}{}".format(
            i + 1, int(s[0] - learn_fbase), int(s[1] - s[0]), int(s[2]), int(s[3]), int(s[4] * 100),
            "-" if prev is None else "{} ms".format(int(s[0] - prev)),
            " [start cut]" if s[6] else "") + (" [end cut]" if s[7] else ""))
        prev = s[1]
        if i >= 59:
            lines.append("  ... (more beeps not listed)")
            break
    return lines

def learn_report_chunks():
    # Yields the whole report (summary, then one CSV row per audio frame) in pieces of about 400 bytes: the first pieces used to be 40
    # lines of the summary (4.9 KB), a block a loud room's heap does not have ("MemoryError ... allocating 4887 bytes")
    buf = []
    size = 0
    for x in learn_summary_lines():
        buf.append("# " + x)
        size += len(x) + 4
        if size >= 400:
            yield "\r\n".join(buf) + "\r\n"
            buf = []
            size = 0
    buf.append("time_ms,level,tone_strength,freq_hz,counted_as_tone")
    for i in range(learn_fn):
        q = learn_fq[i]
        row = "{},{},{}.{:03d},{},{}".format(learn_ft[i], learn_fr[i], q // 1000, q % 1000, learn_ff[i], learn_fl[i])
        buf.append(row)
        size += len(row) + 2
        if size >= 400:
            yield "\r\n".join(buf) + "\r\n"
            buf = []
            size = 0
    if buf:
        yield "\r\n".join(buf) + "\r\n"

def learn_start():
    global learn_state, learn_end, learn_det, learn_result, learn_msg, oled_force
    global learn_fn, learn_fbase, learn_segs, learn_blinds, learn_note, learn_email_pending, learn_email_status, learn_gate
    learn_det = Detector()
    learn_det.blind_ms = LEARN_BLIND_MS
    learn_state = "running"
    learn_end = mono() + LEARN_S * 1000
    learn_result = None
    learn_msg = ""
    learn_gate = ""
    learn_fn = 0
    learn_fbase = mono()
    learn_segs = []
    learn_blinds = []
    learn_note = ""
    learn_email_pending = False
    learn_email_status = ""
    oled_force = True

def learn_cancel():
    global learn_state, learn_det, oled_force
    learn_state = "idle"
    learn_det = None
    oled_force = True

def learn_email_request():
    global learn_email_pending, learn_email_status
    if learn_fn:
        learn_email_pending = True
        learn_email_status = "Analysis e-mail queued"

def learn_faint_why(res, segs):
    # Why a faint alarm is not learned ("" = it is fine). A faint sound is hard to tell from the television, voices and music of a
    # house, so it is only learned when its pitch is tightly defined and enough beeps of it were heard.
    if res.get("lvl"):
        return ""   # loud against a quiet background (a car horn)
    near = [s for s in segs if abs(s[2] - res["freq"]) <= res["tol"]]
    if not near:
        return ""
    lv = sorted(s[3] for s in near)
    qs = sorted(s[4] for s in near)
    if not (res["dist"] or lv[len(lv) // 2] < FAINT_LEVEL or qs[len(qs) // 2] < FAINT_STRENGTH):
        return ""
    if res["tol"] > FAINT_TOL_MAX:
        return ("This alarm was too faint to tell from other sounds: its beeps are weak and their pitch is spread over +-{} Hz, so television, "
                "voices and music would set it off. Learn it again with the alarm closer to the microphone.").format(res["tol"])
    if len(near) < (3 if res["dist"] else FAINT_MIN_BEEPS):
        return ("Only {} beeps of this faint alarm were heard, too few to be sure what it is. Learn it again with the alarm closer to the "
                "microphone and keep it sounding for the whole time.").format(len(near))
    return ""

def learn_finish():
    # Works out what was heard. Whatever goes wrong, the learning ends: it was called again for every audio frame while the state
    # stayed "running", and an error each time kept the web server and the display from being served (they run after the audio)
    global learn_state, learn_result, learn_msg, oled_force, learn_note
    try:
        try:
            _learn_finish()
        except MemoryError:
            gc.collect()   # the lists of the first try are garbage now: once more with the memory they held
            _learn_finish()
    except Exception as e:
        gc.collect()
        learn_result = None
        learn_msg = ("The Pico ran out of memory while working out the pattern (the room is loud and busy right now). Try again in a quieter moment."
                     if isinstance(e, MemoryError) else "The analysis could not be completed ({}). Try again.".format(e))
        learn_note = "FAILED - " + learn_msg
        dbg("learn analysis failed: {!r} (free memory {})", e, gc.mem_free())
        learn_state = "failed"
        oled_force = True
    gc.collect()   # the analysis leaves its lists and strings behind: the page that is requested next finds a tidier heap

def _learn_finish():
    global learn_state, learn_result, learn_msg, oled_force, learn_segs, learn_blinds, learn_note, learn_email_pending, learn_email_status
    learn_det._close(True)   # a beep still sounding when listening ends has an unknown end
    res, msg = analyze_tone(learn_det.segs, learn_det.blinds)   # msg: why it failed, or a remark about a result
    learn_segs = copy_segs(learn_det.segs)
    learn_blinds = list(learn_det.blinds)
    # not a pure tone all the way (e.g. a car horn), or only a few stray bursts of one among a long faint sound (an alarm in
    # another room): try the recording again by loudness, which is taken when the pure tone reading is poor or heard much less
    # of the sound than the loudness reading does
    poor = res is None or learn_fragmented(learn_det.segs)
    res2, msg2 = learn_by_level(0 if poor else 3 * sum(s[1] - s[0] for s in learn_det.segs))
    if res2:
        res, msg = res2, msg2
    elif msg2:
        res, msg = None, msg2   # found a faint alarm that cannot be learned safely: do not keep a poorer reading of it
    if res:
        res.setdefault("lvl", 0)
        res.setdefault("dist", False)
        res.setdefault("rel", DIST_REL_DEFAULT)
        why = learn_faint_why(res, learn_segs)
        if why:
            res = None
            msg = why
    learn_result = res
    learn_msg = msg
    learn_note = (describe_tone(res) + " " + json.dumps(res) + (" - " + msg.strip() if msg else "")) if res else "FAILED - " + msg
    dbg("learn finished: {} beeps, {} pauses in listening ({} ms in all): {}", len(learn_segs), len(learn_blinds),
        sum(int(b - a) for a, b in learn_blinds), learn_note)
    if LEARN_EMAIL_AUTO and email_cfg["enabled"] and split_addrs(email_cfg["to"]):
        learn_email_pending = True
        learn_email_status = "Analysis e-mail queued"
    learn_state = "done" if res else "failed"
    oled_force = True

# Sound clip ------------------------------------------------------------------------
# Recorded (gap-free in 85 ms pieces) when an alarm email is sent, attached to it as a WAV file and
# available from the web page. The buffers are allocated at the top of this file (see CLIP_N).
clip_len = 0                     # recorded samples
clip_rate = CLIP_RATE
clip_utc = None
clip_info = ""

# The learn analysis buffers come after the sound clip so that they can never take the memory the clip needs
try:
    gc.collect()
    if gc.mem_free() < 60000:
        raise MemoryError
    learn_ft = array.array("H", [0] * LEARN_REC_N)   # ms since learning started (learning lasts under 65 s)
    learn_fr = array.array("H", [0] * LEARN_REC_N)   # rms level
    learn_fq = array.array("H", [0] * LEARN_REC_N)   # tone strength x 1000
    learn_ff = array.array("H", [0] * LEARN_REC_N)   # strongest frequency, Hz
    learn_fl = bytearray(LEARN_REC_N)                # 1 = counted as a tone
    learn_hist = array.array("H", [0] * 2048)        # how often each sound level occurs (the analysis counts levels here instead of sorting a list of the whole recording)
except MemoryError:
    learn_ft = learn_fr = learn_fq = learn_ff = learn_fl = learn_hist = None
    print("Not enough memory for the learn analysis")
gc.collect()
print("Free memory after start-up allocations:", gc.mem_free())

def record_clip():
    # Records up to CLIP_SECONDS of sound into the clip blocks, writes it to CLIP_FILE (flash) as a WAV file and returns
    # True when a clip is ready. Blocks (feeding the watchdog) while recording.
    global clip_len, clip_rate, clip_utc, clip_info
    if clip_raw is None:
        clip_info = "the working buffer is not available"
        return False
    clip_blocks_alloc()   # normally all blocks are held already
    chunks_max = min(CLIP_N // CLIP_CHUNK, len(clip_blocks) * CLIP_BLOCK_CHUNKS)
    if chunks_max * CLIP_CHUNK < CLIP_MIN_SECONDS * CLIP_RATE:
        clip_info = "only {} blocks of {} bytes were available to record into".format(len(clip_blocks), CLIP_BLOCK_BYTES)
        return False
    if mic.use_hw:
        k, rate, div = CLIP_OVERSAMPLE, CLIP_RATE, 48000000 // (CLIP_RATE * CLIP_OVERSAMPLE) - 1
    else:
        k, rate, div = 2, mic.fs // 2, None
    raw_n = CLIP_CHUNK * k
    ci = 0   # pieces recorded
    while ci < chunks_max:
        feed_wdt()
        if not mic.capture(clip_raw, raw_n, div):
            break
        dc = (v_sum(clip_raw, raw_n) // raw_n) * k
        v_decim(clip_raw, clip_blocks[ci // CLIP_BLOCK_CHUNKS], (ci % CLIP_BLOCK_CHUNKS) * CLIP_CHUNK, CLIP_CHUNK, k, dc, 4096 // k)
        ci += 1
    pos = ci * CLIP_CHUNK   # samples recorded
    if pos == 0:
        clip_info = "recording failed: the microphone capture did not complete"
        return False
    peak = 0
    for first in range(0, ci, CLIP_BLOCK_CHUNKS):
        pk = v_peak16(clip_blocks[first // CLIP_BLOCK_CHUNKS], min(CLIP_BLOCK_CHUNKS, ci - first) * CLIP_CHUNK)
        if pk > peak:
            peak = pk
    g = min(CLIP_MAX_GAIN * 16, 24000 * 16 // max(peak, 1))  # normalise towards 73% of full scale, limited boost
    if g != 16:
        for first in range(0, ci, CLIP_BLOCK_CHUNKS):
            v_gain16(clip_blocks[first // CLIP_BLOCK_CHUNKS], min(CLIP_BLOCK_CHUNKS, ci - first) * CLIP_CHUNK, g)
    info = "{:.1f} s, level before boost {}% of full scale, boosted x{:.1f}".format(pos / rate, peak * 100 // 32767, g / 16)
    clip_len = 0
    clip_rate = rate
    try:
        with open(CLIP_FILE, "wb") as f:
            clip_len = pos
            f.write(wav_header())
            for first in range(0, ci, CLIP_BLOCK_CHUNKS):
                mv = memoryview(clip_blocks[first // CLIP_BLOCK_CHUNKS])
                total = min(CLIP_BLOCK_CHUNKS, ci - first) * CLIP_CHUNK * 2
                p = 0
                while p < total:
                    feed_wdt()
                    f.write(mv[p:min(p + 2048, total)])
                    p += 2048
    except Exception as e:
        clip_len = 0
        clip_info = "the clip could not be saved to flash: {}".format(e)
        return False
    clip_info = info
    clip_utc = time.time()
    return True

def clip_available():
    return clip_len > 0 and file_exists(CLIP_FILE)

def wav_header():
    n = clip_len * 2
    return struct.pack("<4sI4s4sIHHIIHH4sI", b"RIFF", 36 + n, b"WAVE", b"fmt ", 16, 1, 1,
                       clip_rate, clip_rate * 2, 2, 16, b"data", n)

# Statistics shown on the OLED / web page (refreshed twice a second) ------------------------------------
frames_total = 0
fps = 0
listen_pct = 0
fps_frames = 0
fps_cap_us = 0
fps_t = time.ticks_ms()
acc_rms = 0.0
acc_frac = 0.0
acc_freq = 0.0
shown_rms = 0.0
shown_frac = 0.0
shown_freq = 0.0
shown_tone = False
fault_frames = 0
mic_fault = False
stats_t = time.ticks_ms()

def tone_threshold():
    return SENS_OPTIONS[detect_cfg["sens"]][2]

def idle_floor_factor():
    return IDLE_FLOOR_FACTORS[detect_cfg["sens"]]

# Idle sound level of the room: the quietest the room has been, i.e. the lowest value the Sound level tile has shown (a level is taken
# every half second, from the loudest audio frame in it). One number: no histogram, list of minutes or chart to keep in memory. It is
# kept in IDLE_FILE, so that it is known right after a restart, and can be forgotten on the web page (the Listening card) when the
# Pico is moved to a quieter or noisier place. Distant alarm detection (see feed_levels) judges the beeps of a faint alarm against it.
idle_cfg = {"idle": 0}
load_json(IDLE_FILE, idle_cfg)
idle_min_v = idle_cfg["idle"] if isinstance(idle_cfg["idle"], (int, float)) and idle_cfg["idle"] > 0 else None
idle_saved_ms = time.ticks_add(time.ticks_ms(), -600000)   # (the first value may be saved at once)

def idle_note_level(level):
    # Called twice a second with the level that the Sound level tile shows
    global idle_min_v, idle_saved_ms
    if level < 1:   # no signal at all: a microphone that is not connected
        return
    if idle_min_v is None or level < idle_min_v:
        idle_min_v = level
        now = time.ticks_ms()
        # to flash at most every 10 minutes, and only for a real change
        if time.ticks_diff(now, idle_saved_ms) >= 600000 and abs(level - idle_cfg["idle"]) > level * 0.1:
            idle_saved_ms = now
            idle_cfg["idle"] = round(level, 1)
            save_json(IDLE_FILE, idle_cfg, "idle level")

def idle_reset():
    # Forget the quietest level: it is measured again from now on
    global idle_min_v
    idle_min_v = None
    idle_cfg["idle"] = 0
    try:
        os.remove(IDLE_FILE)
    except OSError:
        pass

def idle_level():
    # The room's idle sound level (ADC counts, like the Sound level tile), or None while it is not known yet
    return idle_min_v

def tone_floor():
    # The level a frame needs to count as a tone: MIN_RMS in a quiet room, the room's idle level times idle_floor_factor() (set by Sensitivity) in a loud one.
    # (Learning keeps the plain MIN_RMS, so that a faint alarm can still be learned in a noisy room.)
    if learn_state == "running":
        return MIN_RMS
    idle = idle_level()
    if idle is None:
        return MIN_RMS
    f = idle * idle_floor_factor()
    return f if f > MIN_RMS else MIN_RMS

def tone_floor_text():
    f = tone_floor()
    if f > MIN_RMS:
        return "{:.0f} (the room's idle level {:.1f} x {})".format(f, idle_level(), idle_floor_factor())
    return str(MIN_RMS)

def dist_threshold(d):
    # Level a sound must reach to count as a beep of the learned tone d under distant alarm detection
    idle = idle_level()
    if idle is None:
        return 1e9   # nothing is known about the room yet
    return max(idle * d["rel"] / 100, idle + DIST_MIN_MARGIN)

def idle_text():
    idle = idle_level()
    if idle is None:
        return "not known yet (listening to the room)"
    return "{:.1f} (the quietest sound heard so far)".format(idle)

# Level meter: the MAX9814's automatic gain keeps its output in a narrow range (quiet room hiss is already turned up),
# so the meter counts from the room's own noise floor (empty) up to METER_FULL_RMS (full), on a log scale.
METER_FULL_RMS = 1500             # ADC counts (rms) that fill the meter
meter_floor = 100               # slowly adapting estimate of the quiet-room level

def meter_fraction(rms):
    floor = max(meter_floor or 1.0, 3.0)
    top = max(METER_FULL_RMS, floor * 1.5)
    if rms <= floor:
        return 0.0
    return min(1.0, math.log(rms / floor) / math.log(top / floor))

def publish_stats():
    global shown_rms, shown_frac, shown_freq, shown_tone, acc_rms, acc_frac, acc_freq, meter_floor
    global fps, listen_pct, fps_frames, fps_cap_us, fps_t, stats_t
    now = time.ticks_ms()
    if time.ticks_diff(now, stats_t) < 500:
        return
    stats_t = now
    shown_rms, shown_frac, shown_freq = acc_rms, acc_frac, acc_freq
    if not mic_fault:
        idle_note_level(shown_rms)
    shown_tone = shown_rms >= tone_floor() and shown_frac >= tone_threshold()
    if shown_rms > 0:
        if meter_floor is None or shown_rms < meter_floor:
            meter_floor = shown_rms   # drops at once when it gets quieter
        elif not shown_tone and not alarm_active:
            meter_floor += (shown_rms - meter_floor) * 0.002   # creeps up slowly (about 4 minutes), never during an alarm
    acc_rms = acc_frac = acc_freq = 0.0
    el = time.ticks_diff(now, fps_t)
    if el >= 2000:
        fps = fps_frames * 1000 // el
        listen_pct = min(100, fps_cap_us // (el * 10))
        fps_frames = 0
        fps_cap_us = 0
        fps_t = now

# Longest time (ms) each part of the main loop kept the microphone from being listened to, since power-up. Shown on the
# web page: a long pause while an alarm sounds can make beeps (and so the alarm) go unnoticed.
stall_max = {}
_lap_t = time.ticks_ms()
_frame_t = time.ticks_ms()
last_tone_ms = 0                 # when an audio frame last counted as a tone (see the garbage collection in housekeeping)

stall_clean = False

def lap(name):
    # Call after a step of the main loop: records how long it took since the previous lap() call (name "" = just restart the timer)
    global _lap_t, stall_clean
    now = time.ticks_ms()
    d = time.ticks_diff(now, _lap_t)
    _lap_t = now
    if not stall_clean and mono() > 120000:
        stall_clean = True
        stall_max.clear()   # start-up (WiFi, clock sync) is not interesting; only what happens while listening
    if name and d > stall_max.get(name, 0):
        stall_max[name] = d
    if name and d >= 400:
        dbg("STALL: {} took {} ms (not listening)", name, d)

def stall_text():
    top = sorted(stall_max.items(), key=lambda kv: -kv[1])[:5]
    return ", ".join("{} {}".format(k, v) for k, v in top if v >= 50) or "none over 50"

def listen_once():
    # Captures and analyses one audio frame and feeds the alarm detector
    global frames_total, fault_frames, mic_fault, acc_rms, acc_frac, acc_freq, fps_frames, fps_cap_us, _frame_t, dbg_cand, last_tone_ms
    global alarm_peak_rms, alarm_peak_frac
    now = time.ticks_ms()
    gap = time.ticks_diff(now, _frame_t)
    _frame_t = now
    if gap > STALL_NOTE_MS and frames_total > 20:
        det.note_stall(mono() - gap, mono())
    if gap > 1500 and det.kind is not None and det.last_tone is not None:
        # Not listening (e-mail being sent, clock sync, ...) is not silence: an alarm that was sounding must not be
        # declared over just because the Pico was busy for a while
        det.last_tone = min(mono(), det.last_tone + gap)
        dbg("not listening for {} ms while an alarm was active - its silence timer was moved forward", gap)
    elif gap > 1000 and frames_total > 20:
        dbg("not listening for {} ms", gap)
    if gap > stall_max.get("between frames", 0) and frames_total > 20:
        stall_max["between frames"] = gap
    t0 = mono()
    if not mic.capture():
        return
    mic.analyze()
    frames_total += 1
    fps_frames += 1
    fps_cap_us += mic.cap_us
    if mic.rms < 0.6 or mic.mean < 64 or mic.mean > 4030:
        fault_frames += 1
        if fault_frames > 1500:  # about 30 s of a dead / disconnected microphone
            mic_fault = True
    else:
        fault_frames = 0
        mic_fault = False
    tone = mic.rms >= tone_floor() and mic.frac >= tone_threshold()
    if tone:
        last_tone_ms = t0
    if mic.rms > acc_rms:
        acc_rms = mic.rms
    if mic.frac > acc_frac:
        acc_frac = mic.frac
        acc_freq = mic.freq
    if learn_state == "running":   # learning: alarm detection and emails are paused
        learn_det.update(t0, t0 + FRAME_MS, tone, mic.freq, mic.rms, mic.frac)
        learn_record(t0, mic.rms, mic.frac, mic.freq, tone)
        if t0 >= learn_end:
            learn_finish()
        return
    if alarm_active:
        if abs(mic.freq - alarm_freq) <= max(150, alarm_freq * 0.2):
            if mic.rms > alarm_peak_rms:
                alarm_peak_rms = mic.rms
            if mic.frac > alarm_peak_frac:
                alarm_peak_frac = mic.frac
    det.update(t0, t0 + FRAME_MS, tone, mic.freq, mic.rms, mic.frac)
    det.feed_levels(t0, t0 + FRAME_MS, mic.freq, mic.rms, mic.frac)
    r = det.check(t0)
    if debug_cfg["on"] and det.cand != dbg_cand:
        dbg_cand = det.cand
        dbg("candidate: {}", det.cand or "none")
    if r == 1:
        set_alarm(True, det.kind, det.freq, t0, det.tag)
    elif r == 2:
        set_alarm(False, None, 0, t0)

# WiFi manager --------------------------------------------------------------
wlan = network.WLAN(network.STA_IF)
wlan.active(True)

def wifi_no_powersave():
    # The WiFi chip's power-saving sleeps between beacons, and a Pico that only listens (a web server that is not sending anything)
    # can stop answering the router / browser after a short while; the watcher is mains powered, so keep the radio awake
    try:
        wlan.config(pm=wlan.PM_NONE)
    except Exception as e:
        print("Could not switch WiFi power saving off:", e)

wifi_no_powersave()
last_ssid = None
try:
    Pin("WL_GPIO1", Pin.OUT, value=1)  # force the Pico's power supply into low-noise PWM mode (cleaner ADC readings)
except Exception:
    pass
wifi_down_since = time.ticks_ms()  # None while WiFi is up
def wifi_network_slots(cfg):
    slots = []
    saved = cfg.get("networks", [])
    if isinstance(saved, list):
        for item in saved[:WIFI_NETWORK_COUNT]:
            if isinstance(item, dict):
                ssid = item.get("ssid", "")
                pw = item.get("pw", "")
                if not isinstance(ssid, str):
                    ssid = ""
                if not isinstance(pw, str):
                    pw = ""
                slots.append({"ssid": ssid, "pw": pw})
    if not any(item["ssid"] for item in slots) and cfg.get("ssid"):
        ssid = cfg.get("ssid")
        pw = cfg.get("pw", "")
        if isinstance(ssid, str) and isinstance(pw, str):
            slots = [{"ssid": ssid, "pw": pw}] + slots
    while len(slots) < WIFI_NETWORK_COUNT:
        slots.append({"ssid": "", "pw": ""})
    return slots[:WIFI_NETWORK_COUNT]

wifi_cfg = {"networks": [], "ssid": "", "pw": ""}
load_json(WIFI_FILE, wifi_cfg)
wifi_cfg = {"networks": wifi_network_slots(wifi_cfg)}
button = Pin(BUTTON_PIN, Pin.IN, Pin.PULL_UP)  # pressed = 0

def wifi_ok():
    # Associated AND holding a real IP address
    try:
        return wlan.isconnected() and wlan.ifconfig()[0] != "0.0.0.0"
    except Exception:
        return False

def wifi_timeout_check():
    # Feeds the watchdog and reboots if WiFi/IP has been missing too long
    global wifi_down_since
    feed_wdt()
    if wifi_ok():
        wifi_down_since = None
        return
    if wifi_down_since is None:
        wifi_down_since = time.ticks_ms()
    elif time.ticks_diff(time.ticks_ms(), wifi_down_since) > WIFI_REBOOT_TIMEOUT_S * 1000:
        print("WiFi/IP timeout - rebooting")
        note_reboot("no WiFi / IP address for {} s".format(WIFI_REBOOT_TIMEOUT_S))
        try:
            display.write_line(0, pad("WiFi timeout", display.cols), False)
            display.write_line(1, pad("Rebooting...", display.cols))
        except Exception:
            pass
        machine.reset()

def try_connect(ssid, pw):
    global last_ssid
    display.write_line(0, pad("Trying: " + ssid, display.cols))
    try:
        wlan.disconnect()
        wlan.connect(ssid, pw)
        start = time.ticks_ms()
        while not wifi_ok() and time.ticks_diff(time.ticks_ms(), start) < 8000:
            listen_once()  # keep listening for alarms while connecting
            check_button()
            time.sleep_ms(15)
            wifi_timeout_check()
        if wifi_ok():
            last_ssid = ssid
            wifi_no_powersave()   # joining a network can bring the chip's default power saving back
            return True
    except Exception:
        pass
    wifi_timeout_check()
    return False

def scan_and_connect():
    wifi_timeout_check()
    display.write_line(0, pad("Looking for WiFi", display.cols))
    try:
        nets = wlan.scan()  # list of tuples (ssid, bssid, channel, RSSI, authmode, hidden)
        seen = [s[0].decode() if isinstance(s[0], bytes) else s[0] for s in nets]
    except Exception:
        seen = []
    wifi_timeout_check()
    # Keep the last-used network first, then the primary, then visible and hidden backups.
    known = [(n["ssid"], n["pw"]) for n in wifi_network_slots(wifi_cfg) if n["ssid"]]
    first = [n for n in known if n[0] == last_ssid]
    primary = [n for n in known[:1] if n[0] != last_ssid]
    visible = [n for n in known[1:] if n[0] != last_ssid and n[0] in seen]
    hidden = [n for n in known[1:] if n[0] != last_ssid and n[0] not in seen]
    for ssid, pw in first + primary + visible + hidden:
        if try_connect(ssid, pw):
            return True
    fallback = (WIFI_SSID, WIFI_PASSWORD)
    if (WIFI_SSID and WIFI_SSID != "YourWiFINameHere" and WIFI_PASSWORD != "PasswordHere"
            and fallback not in known):
        return try_connect(*fallback)
    return False

def update_wifi_display(show=True):
    if not wifi_ok():
        display.write_line(0, pad("No WiFi", display.cols), show)
        return
    display.write_line(0, pad(wlan.ifconfig()[0], display.cols), show)

# Network / web interface watchdog -------------------------------------------
# MicroPython has no ICMP ping, so reachability is tested with a TCP connect: an accepted OR refused
# connection means the host answered; only a timeout / unreachable error counts as a failure.
# Reboots are only triggered for something that previously worked, so a router that silently drops
# every probe (or a stack without loopback) can never cause a reboot loop.
net_last_ok_ms = time.ticks_ms()   # last time something worked over the network
gw_probe_ms = 0
gw_ever_ok = False
gw_down_since = None
next_net_check_ms = None

def net_mark():
    # Called whenever a network operation succeeded: that already proves WiFi and the router work
    global net_last_ok_ms
    net_last_ok_ms = time.ticks_ms()

# Why the Pico restarted last time, shown on the web page. A deliberate restart leaves its reason in REBOOT_FILE before
# resetting; no file means something unexpected (watchdog: the program stopped responding, a crash, or power loss).
REBOOT_FILE = "reboot.txt"

def note_reboot(reason):
    dbg("RESTART requested: {}", reason)
    dbg_save(True)
    try:
        with open(REBOOT_FILE, "w") as f:
            f.write(reason)
    except Exception:
        pass

last_restart = "unexpected (watchdog, crash or power loss)"
try:
    if machine.reset_cause() == machine.PWRON_RESET:
        last_restart = "power-on"
except Exception:
    pass
try:
    with open(REBOOT_FILE) as f:
        last_restart = f.read()
    os.remove(REBOOT_FILE)
except OSError:
    pass

def reboot_now(reason):
    print(reason, "- rebooting")
    note_reboot(reason)
    try:
        display.write_line(0, pad(reason[:display.cols], display.cols), False)
        display.write_line(1, pad("Rebooting...", display.cols))
    except Exception:
        pass
    time.sleep(1)
    machine.reset()

def tcp_probe(host, port, refused_ok):
    s = socket.socket()
    try:
        s.settimeout(NET_CHECK_TIMEOUT_S)
        s.connect(socket.getaddrinfo(host, port)[0][-1])
        return True
    except OSError as e:
        return refused_ok and bool(e.args) and e.args[0] in (errno.ECONNREFUSED, errno.ECONNRESET, errno.ECONNABORTED)
    except Exception:
        return False
    finally:
        try:
            s.close()
        except Exception:
            pass

gw_port = None   # router port that answered last time; tried first (a port the router silently drops costs a full timeout)

def gateway_reachable():
    global gw_port
    gw = wlan.ifconfig()[2]
    if not gw or gw == "0.0.0.0":
        return False
    ports = GATEWAY_PORTS if gw_port is None else (gw_port,) + tuple(p for p in GATEWAY_PORTS if p != gw_port)
    for port in ports:
        feed_wdt()
        if tcp_probe(gw, port, True):
            gw_port = port
            return True
    return False

def net_watchdog(srv):
    # Called from housekeeping(); returns the (possibly recreated) web server socket
    global gw_ever_ok, gw_down_since, gw_probe_ms, next_net_check_ms
    now = time.ticks_ms()
    if next_net_check_ms is not None and time.ticks_diff(now, next_net_check_ms) < 0:
        return srv
    next_net_check_ms = time.ticks_add(now, NET_CHECK_S * 1000)
    if not wifi_ok():
        gw_down_since = None  # the WiFi/IP timeout in wifi_timeout_check() handles this case
        return srv

    # 1) Is the router still answering? Recent traffic already proves it; only probe it after a quiet spell (every
    #    NET_IDLE_CHECK_S, or every pass while it is not answering). A probe makes the Pico deaf for up to a second.
    if time.ticks_diff(now, net_last_ok_ms) < NET_IDLE_S * 1000:
        gw_ever_ok = True
        gw_down_since = None
    elif gw_down_since is not None or time.ticks_diff(now, gw_probe_ms) >= NET_IDLE_CHECK_S * 1000:
        gw_probe_ms = now
        if gateway_reachable():
            gw_ever_ok = True
            gw_down_since = None
        else:
            if gw_down_since is None:
                gw_down_since = now
                print("Router unreachable")
                dbg("router did not answer")
            elif gw_ever_ok and time.ticks_diff(now, gw_down_since) > GATEWAY_REBOOT_TIMEOUT_S * 1000:
                reboot_now("Router lost")

    feed_wdt()
    return srv

# Clock (NTP) ---------------------------------------------------------------
clock_synced = False
last_ntp_ms = None

def sync_clock():
    global clock_synced, last_ntp_ms
    last_ntp_ms = time.ticks_ms()
    feed_wdt()
    try:
        ntptime.timeout = 2
        ntptime.settime()  # sets the RTC to UTC
        clock_synced = True
        net_mark()
        print("NTP sync OK")
        dbg("clock synced with NTP")
    except Exception as e:
        print("NTP sync failed:", e)
        dbg("NTP sync failed: {}", e)
    feed_wdt()

def ntp_due():
    if last_ntp_ms is None:
        return True
    wait = NTP_RESYNC_S if clock_synced else NTP_RETRY_S
    return time.ticks_diff(time.ticks_ms(), last_ntp_ms) >= wait * 1000

def _nth_sunday(year, month, n):
    wd = time.gmtime(time.mktime((year, month, 1, 0, 0, 0, 0, 0)))[6]  # 0 = Monday
    return 1 + (6 - wd) % 7 + 7 * (n - 1)

def is_us_dst(utc):
    std = TZ_STD_OFFSET_H * 3600
    y = time.gmtime(utc + std)[0]
    start = time.mktime((y, 3, _nth_sunday(y, 3, 2), 2, 0, 0, 0, 0)) - std
    end = time.mktime((y, 11, _nth_sunday(y, 11, 1), 2, 0, 0, 0, 0)) - (std + 3600)
    return start <= utc < end

def local_time(utc):
    off = TZ_STD_OFFSET_H * 3600
    if USE_US_DST and is_us_dst(utc):
        off += 3600
    return time.gmtime(utc + off)

def fmt_time(utc):
    t = local_time(utc)
    s = "{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(t[0], t[1], t[2], t[3], t[4], t[5])
    return s if t[0] >= 2024 else s + " *"  # * = clock had not been synced

def fmt_duration(sec):
    h, rem = divmod(int(sec), 3600)
    m, s = divmod(rem, 60)
    if h:
        return "{}h {:02d}m {:02d}s".format(h, m, s)
    if m:
        return "{}m {:02d}s".format(m, s)
    return "{}s".format(s)

# Alarm state and log ---------------------------------------------------------------
# Log records (one per line):
#   A,<start_utc>,<type>,<freq_hz>      alarm detected
#   C,<end_utc>,<duration_s>            alarm sound stopped
alarm_active = False
alarm_kind = None                # type of the current (or most recent) alarm
alarm_tag = "ALARM"              # its short name (OLED / email)
alarm_freq = 0
alarm_peak_rms = 0.0             # loudest / purest sound near the alarm's pitch since it was first heard (for the e-mail)
alarm_peak_frac = 0.0
alarm_start_utc = None
alarm_start_mono = 0
last_alarm_utc = None
last_alarm_dur = 0
alarm_count = 0                  # alarms detected since power-on
oled_force = False              # redraw the OLED right away

def trim_log():
    try:
        if os.stat(ALARM_LOG_FILE)[6] <= ALARM_LOG_MAX_BYTES:
            return
        with open(ALARM_LOG_FILE) as f:
            lines = f.readlines()
        lines = lines[len(lines) // 4:]  # drop the oldest quarter
        while lines and not lines[0].startswith("A,"):
            lines.pop(0)
        with open(ALARM_LOG_FILE, "w") as f:
            for line in lines:
                f.write(line)
    except OSError:
        pass

def log_line(text):
    try:
        trim_log()
        with open(ALARM_LOG_FILE, "a") as f:
            f.write(text + "\n")
    except Exception as e:
        print("Alarm log write failed:", e)

def write_start_record():
    log_line("A,{},{},{}".format(alarm_start_utc, alarm_kind, int(alarm_freq)))

# "Alarm was heard" notice: stays on the web page / OLED after the sound stops, until dismissed or auto-cleared ------------
LATCH_FILE = "latch.json"
latch = None   # kind, tag, freq, utc (first heard), dur, end (utc), until (epoch seconds, 0 = never), synced, until_mono

def clear_latch():
    global latch, oled_force
    latch = None
    oled_force = True
    try:
        os.remove(LATCH_FILE)
    except OSError:
        pass

def latch_visible():
    if latch is None:
        return False
    if latch["until"]:
        if latch["synced"]:
            if clock_synced and time.time() >= latch["until"]:
                clear_latch()
                return False
        elif mono() >= latch["until_mono"]:
            clear_latch()
            return False
    return True

def latch_left_s():
    # Seconds until the notice clears itself, or None when it stays until dismissed (or the clock is not synced yet)
    if latch is None or not latch["until"]:
        return None
    if latch["synced"]:
        return max(0, latch["until"] - time.time()) if clock_synced else None
    return max(0, (latch["until_mono"] - mono()) // 1000)

def set_latch(now, end_utc):
    global latch
    secs = detect_cfg["latch_s"]
    t = time.time()
    latch = {"kind": alarm_kind, "tag": alarm_tag, "freq": int(alarm_freq), "utc": alarm_start_utc, "dur": last_alarm_dur,
             "end": end_utc, "until": (t + secs) if secs else 0, "synced": clock_synced, "until_mono": now + secs * 1000}
    if clock_synced:   # survives a reboot (an unsynced clock cannot be compared later)
        save_json(LATCH_FILE, latch, "alarm notice")

def load_latch():
    global latch
    try:
        with open(LATCH_FILE) as f:
            d = json.loads(f.read())
        if all(k in d for k in ("kind", "tag", "freq", "utc", "dur", "end", "until")):
            d["synced"] = True
            d["until_mono"] = 0
            latch = d
    except Exception:
        pass

load_latch()

def set_alarm(active, kind, freq, now, tag="ALARM"):
    # Single place where the alarm state changes, so every transition is logged. The state itself always changes: in a loud room the
    # logging (a file to open: a block of 1 KB) can run out of memory, and an alarm that never became "active" showed nowhere
    global alarm_active, oled_force
    try:
        _set_alarm(active, kind, freq, now, tag)
    except Exception as e:
        dbg("alarm logging failed: {!r}", e)
        gc.collect()
    finally:
        alarm_active = active
        oled_force = True

def _set_alarm(active, kind, freq, now, tag="ALARM"):
    global alarm_active, alarm_kind, alarm_tag, alarm_freq, alarm_start_utc, alarm_start_mono
    global last_alarm_utc, last_alarm_dur, alarm_count, oled_force, email_alarm_owed, alarm_peak_rms, alarm_peak_frac
    if active and not alarm_active:
        email_alarm_owed = True   # every alarm gets its own e-mail, whatever happened to the e-mail of the one before
        alarm_kind = kind
        alarm_tag = tag
        alarm_freq = freq
        alarm_start_utc = last_alarm_utc = time.time()
        alarm_start_mono = now
        alarm_count += 1
        # the beeps that confirmed the alarm were heard before it was declared: start from their peaks
        alarm_peak_rms = alarm_peak_frac = 0.0
        tol = max(150, freq * 0.2)
        for src in [det] + list(det.subs.values()):
            for sg in src.segs:
                if now - sg[1] <= 20000 and abs(sg[2] - freq) <= tol:
                    alarm_peak_rms = max(alarm_peak_rms, sg[3])
                    alarm_peak_frac = max(alarm_peak_frac, sg[4])
        write_start_record()
        alarm_detail_start(kind, freq, now)
        dbg("ALARM START: {} at {} Hz ({})", kind, int(freq), fmt_time(alarm_start_utc) if clock_synced else "clock not synced")
    elif not active and alarm_active:
        silent_s = (now - det.last_tone) // 1000
        last_alarm_dur = max(0, (det.last_tone - alarm_start_mono) // 1000)
        end_utc = time.time() - silent_s
        log_line("C,{},{}".format(end_utc, last_alarm_dur))
        alarm_detail_end(last_alarm_dur)
        dbg("ALARM END: sounded for {} s, last tone {} s ago", last_alarm_dur, silent_s)
        set_latch(now, end_utc)
    alarm_active = active
    oled_force = True

def read_alarm_log():
    # Returns [start_utc, type, freq_hz, duration_s or None]
    events = []
    try:
        with open(ALARM_LOG_FILE) as f:
            for line in f:
                p = line.strip().split(",")
                try:
                    if p[0] == "A" and len(p) == 4:
                        events.append([int(p[1]), p[2], int(p[3]), None])
                    elif p[0] == "C" and len(p) == 3 and events and events[-1][3] is None:
                        events[-1][3] = int(p[2])
                except ValueError:
                    pass
    except OSError:
        pass
    return events

# How each alarm was recognized, kept for the alarm log and the alarm e-mails. Plain text, one record per alarm: a line "@<start>"
# followed by its lines. Appended to only twice per alarm (start, end), never rewritten except when the oldest quarter is dropped.
alarm_detail_ok = False          # the record of the alarm in progress was written, so its end line can follow
alarm_detail_cache = (0, "")     # (start, text) of the record of the latest alarm: the e-mail uses it, so that no file has to be opened to build it

def alarm_detail_trim():
    try:
        size = os.stat(ALARM_DETAIL_FILE)[6]
        if size <= ALARM_DETAIL_MAX_BYTES:
            return
        tmp = ALARM_DETAIL_FILE + ".tmp"
        with open(ALARM_DETAIL_FILE) as src:
            src.seek(size // 4)
            line = src.readline()
            while line and not line.startswith("@"):
                line = src.readline()
            with open(tmp, "w") as dst:
                while line:
                    dst.write(line)
                    line = src.readline()
        os.remove(ALARM_DETAIL_FILE)
        os.rename(tmp, ALARM_DETAIL_FILE)
    except OSError:
        pass

def alarm_detail_append(text):
    global alarm_detail_ok
    alarm_detail_ok = False
    try:
        alarm_detail_trim()
        with open(ALARM_DETAIL_FILE, "a") as f:
            f.write(text)
        alarm_detail_ok = True
    except Exception as e:
        print("Alarm detail write failed:", e)

def alarm_detail_start(kind, freq, now):
    global alarm_detail_cache
    d = det.tdef
    if d is None:
        how = "built-in rule"
    else:
        how = 'learned tone "{}"'.format(d["name"])
        if d["dist"]:
            how += ", faint alarm detection: sound near its pitch at {}% or more of the room's idle level (a level of {} now)".format(
                d["rel"], int(dist_threshold(d)))
        elif d["lvl"]:
            how += ", heard by loudness (level {} or more)".format(d["lvl"])
        else:
            how += ", heard by tone purity"
    src = det.subs.get(id(d)) if d is not None and level_gated(d) else det
    tol = max(150, freq * 0.2)
    segs = [s for s in src.segs if now - s[1] <= 20000 and abs(s[2] - freq) <= tol] if src is not None else []
    n = len(segs)
    out = "@{}\nRecognized as: {} at {} Hz\nHow: {}\nIdle sound level: {}\n".format(alarm_start_utc, kind, int(freq), how, idle_text())
    out += "Pure tone beeps need: tone strength {}% or more, level {} or more\n".format(int(tone_threshold() * 100), tone_floor_text())
    out += "Peak so far: level {}, tone strength {}%\n".format(int(alarm_peak_rms), int(alarm_peak_frac * 100))
    if n:
        out += "Beeps that confirmed it ({}{}):\n".format(min(n, ALARM_DETAIL_BEEPS), "" if n <= ALARM_DETAIL_BEEPS else " of " + str(n) + ", the latest")
        t0 = segs[0][0]
        for s in segs[-ALARM_DETAIL_BEEPS:]:
            out += "  +{:.2f} s: {} ms, {} Hz, level {}, tone strength {}%\n".format(
                (s[0] - t0) / 1000, int(s[1] - s[0]), int(s[2]), int(s[3]), int(s[4] * 100))
    else:
        out += "No separate beeps were recorded (a test alarm, or one still sounding without breaks).\n"
    alarm_detail_cache = (alarm_start_utc, out[out.index("\n") + 1:])
    alarm_detail_append(out)

def alarm_detail_end(dur):
    global alarm_detail_ok, alarm_detail_cache
    end_line = "End: sounded for {}; peak level {}, peak tone strength {}%\n".format(fmt_duration(dur), int(alarm_peak_rms), int(alarm_peak_frac * 100))
    if alarm_detail_cache[0] == alarm_start_utc:
        alarm_detail_cache = (alarm_start_utc, alarm_detail_cache[1] + end_line)
    if alarm_detail_ok:
        try:
            with open(ALARM_DETAIL_FILE, "a") as f:
                f.write(end_line)
        except Exception as e:
            print("Alarm detail write failed:", e)
    alarm_detail_ok = False

def alarm_detail_text(utc):
    # The record of the alarm that started at utc (without its "@" line), or ""
    if alarm_detail_cache[0] == utc and alarm_detail_cache[1]:
        return alarm_detail_cache[1]
    out = ""
    found = False
    try:
        with open(ALARM_DETAIL_FILE) as f:
            for line in f:
                if line.startswith("@"):
                    if found:
                        break
                    found = line.strip() == "@" + str(utc)
                elif found:
                    out += line
    except OSError:
        pass
    return out

def alarm_detail_keys():
    keys = set()
    try:
        with open(ALARM_DETAIL_FILE) as f:
            for line in f:
                if line.startswith("@"):
                    try:
                        keys.add(int(line[1:]))
                    except ValueError:
                        pass
    except OSError:
        pass
    return keys

def clear_alarm_log():
    global alarm_detail_ok
    alarm_detail_ok = False
    for fn in (ALARM_LOG_FILE, ALARM_DETAIL_FILE):
        try:
            os.remove(fn)
        except OSError:
            pass
    if alarm_active:
        write_start_record()  # keep the alarm that is still in progress

# Email alerts through an SMTP server ----------------------------------
# TLS enabled: port 465 uses implicit SSL, any other port (587) uses STARTTLS.
# TLS disabled: plain SMTP. Server certificates are not verified (no CA store on the Pico).
def smtp_reply(s):
    while True:
        line = s.readline()
        if not line or len(line) < 4:
            raise OSError("SMTP connection closed")
        if line[3:4] != b"-":
            return line[:3].decode(), line[4:].decode().strip()
        feed_wdt()

def smtp_cmd(s, text, ok):
    feed_wdt()
    web_busy_poll("sending an e-mail")
    if text is not None:
        s.write((text + "\r\n").encode())
    code, msg = smtp_reply(s)
    if code not in ok:
        raise OSError("SMTP {} {}".format(code, msg[:60]))

def smtp_wrap(s, host):
    global smtp_stage
    smtp_stage = "TLS handshake"
    if ssl is None:
        raise OSError("TLS not supported by this firmware")
    tls_reserve_release()   # hand the held-back block to the handshake
    if hasattr(ssl, "SSLContext"):
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        ctx.verify_mode = ssl.CERT_NONE
        return ctx.wrap_socket(s, server_hostname=host)
    return ssl.wrap_socket(s, server_hostname=host)

def split_addrs(text):
    return [a.strip() for a in text.split(",") if a.strip()]

def device_mac():
    # The Pico's WiFi MAC address as 12 lowercase hex digits (its unique ID), or ""
    try:
        return ubinascii.hexlify(wlan.config("mac")).decode()
    except Exception:
        return ""

def device_mac_text():
    m = device_mac()
    return ":".join(m[i:i + 2] for i in range(0, 12, 2)).upper() if len(m) == 12 else "unknown"

def tag_addr(a):
    # Gmail delivers name+anything@gmail.com to name@gmail.com, so the device ID is added to a Gmail recipient: the mail can then be
    # told apart (and filtered) by which Red Alert Alarm Watcher sent it
    if not email_cfg["tag"]:
        return a
    local, _, domain = a.rpartition("@")
    mac = device_mac()
    if mac and local and "+" not in local and domain.lower() in ("gmail.com", "googlemail.com"):
        return "{}+{}@{}".format(local, mac, domain)
    return a

def email_rcpts():
    return [tag_addr(a) for a in split_addrs(email_cfg["to"])]

def email_missing_settings(c):
    missing = []
    for key, label in (("host", "SMTP server"), ("user", "username"), ("password", "password"), ("to", "recipient")):
        if not str(c.get(key, "")).strip():
            missing.append(label)
    if not isinstance(c.get("port"), int) or not 1 <= c["port"] <= 65535:
        missing.append("valid port")
    return missing

def email_can_send(c):
    return (bool(str(c.get("host", "")).strip()) and bool(split_addrs(c.get("to", "")))
            and isinstance(c.get("port"), int) and 1 <= c["port"] <= 65535
            and bool(c.get("user")) == bool(c.get("password")))

def smtp_send(msgs):
    global heap_later_ms, heap_later_tag
    # msgs: list of (recipient list, subject, content type, body, attach the sound clip); all sent in one SMTP session.
    # The block held back for the TLS handshake is taken again only after the session function has returned: while it was
    # running, its locals (message text, the TLS socket) sat in the freed block and split it, so the new block came out much
    # smaller (27 KB instead of 82 KB in the debug log).
    try:
        # The garbage collector takes every word on the stack for a possible pointer, also the stale ones in the unused part of
        # a frame that is still running. So the block's address must not be anywhere in the stack when it is handed to the
        # handshake: it is taken here, and the dead stack memory below this frame (where the session's frames will run) is
        # overwritten right after. (Debug log: the first e-mail after a restart failed with the full 48 KB block - handing it over
        # freed almost nothing.)
        gc.collect()
        tls_reserve_alloc()   # the block may have been lost after an earlier failure; take it again while the heap is tidy
        scrub_stack()
        _smtp_session(msgs)
    finally:
        scrub_stack()   # (the session's frames are gone, but their stale words are still on the stack)
        gc.collect()
        tls_reserve_alloc()
        scrub_stack()
        dbg("TLS block after the e-mail session: {} bytes", _tls_size())
        if heap_tag and debug_cfg["on"] and debug_cfg["heap"]:
            heap_snapshot(heap_tag, "after")
            heap_later_ms = time.ticks_add(time.ticks_ms(), 20000)
            heap_later_tag = heap_tag

def smtp_write_body(s, body):
    # The message text is a list of rows (or one string), written row by row with the SMTP dot-stuffing applied to each: the whole text as
    # one string - and the copies made by joining, dot-stuffing and encoding it - needed blocks of 2.5 KB and more, and in a loud
    # room the heap has none ("MemoryError ... allocating 2521 bytes" when sending the test e-mail)
    for row in (body if isinstance(body, list) else (body,)):
        feed_wdt()
        if "\r\n." in row:
            row = row.replace("\r\n.", "\r\n..")
        if row.startswith("."):
            row = "." + row
        s.write(row.encode())
        s.write(b"\r\n")

def _smtp_session(msgs):
    global smtp_stage
    c = email_cfg
    host, port = c["host"], c["port"]
    sender = c["user"] if "@" in c["user"] else (msgs[0][0][0] if msgs else "")
    smtp_stage = "preparing"
    feed_wdt()
    s = socket.socket()
    try:
        smtp_stage = "connecting to " + host
        s.settimeout(SMTP_TIMEOUT_S)
        s.connect(socket.getaddrinfo(host, port)[0][-1])
        feed_wdt()
        if c["tls"] and port == 465:
            s = smtp_wrap(s, host)
        smtp_stage = "server greeting"
        smtp_cmd(s, None, ("220",))
        smtp_cmd(s, "EHLO alarmwatcher", ("250",))
        if c["tls"] and port != 465:
            smtp_stage = "STARTTLS"
            smtp_cmd(s, "STARTTLS", ("220",))
            s = smtp_wrap(s, host)
            smtp_stage = "server greeting (secure)"
            smtp_cmd(s, "EHLO alarmwatcher", ("250",))
        if c["user"]:
            smtp_stage = "login"
            token = ubinascii.b2a_base64("\0{}\0{}".format(c["user"], c["password"]).encode()).decode().strip()
            smtp_cmd(s, "AUTH PLAIN " + token, ("235",))
        smtp_stage = "sending the message"
        for rcpts, subject, ctype, body, with_clip in msgs:
            smtp_cmd(s, "MAIL FROM:<{}>".format(sender), ("250",))
            for r in rcpts:
                smtp_cmd(s, "RCPT TO:<{}>".format(r), ("250", "251"))
            smtp_cmd(s, "DATA", ("354",))
            head = ("From: Red Alert Alarm Watcher <{}>\r\nTo: {}\r\nSubject: {}\r\nMIME-Version: 1.0\r\n"
                    ).format(sender, ", ".join(rcpts), subject)
            if with_clip == "learn":   # the learn analysis: summary in the message, full frame log attached as a CSV file
                bnd = "FAW{}".format(time.ticks_ms())
                head += ("Content-Type: multipart/mixed; boundary=\"{0}\"\r\n\r\n--{0}\r\n"
                         "Content-Type: {1}; charset=utf-8\r\n\r\n").format(bnd, ctype)
                s.write(head.encode())
                smtp_write_body(s, body)
                s.write(("\r\n--{}\r\nContent-Type: text/csv; charset=utf-8; name=\"learn-analysis.csv\"\r\n"
                         "Content-Disposition: attachment; filename=\"learn-analysis.csv\"\r\n\r\n").format(bnd).encode())
                for chunk in learn_report_chunks():
                    feed_wdt()
                    s.write(chunk.encode())
                s.write(("\r\n--{}--\r\n.\r\n".format(bnd)).encode())
            elif with_clip:
                bnd = "FAW{}".format(time.ticks_ms())
                head += ("Content-Type: multipart/mixed; boundary=\"{0}\"\r\n\r\n--{0}\r\n"
                         "Content-Type: {1}; charset=utf-8\r\n\r\n").format(bnd, ctype)
                s.write(head.encode())
                smtp_write_body(s, body)
                s.write(("\r\n--{}\r\nContent-Type: audio/wav; name=\"alarm.wav\"\r\n"
                         "Content-Transfer-Encoding: base64\r\n"
                         "Content-Disposition: attachment; filename=\"alarm.wav\"\r\n\r\n").format(bnd).encode())
                smtp_stage = "sending the sound clip"
                send_clip_b64(s)
                s.write(("\r\n--{}--\r\n.\r\n".format(bnd)).encode())
            else:
                head += "Content-Type: {}; charset=utf-8\r\n\r\n".format(ctype)
                s.write(head.encode())
                smtp_write_body(s, body)
                s.write(b".\r\n")
            smtp_cmd(s, None, ("250",))
        net_mark()
        try:
            smtp_cmd(s, "QUIT", ("221",))
        except Exception:
            pass
    finally:
        s.close()

def b64_lines(data):
    # data length must be a multiple of 57 (except for the last piece); returns CRLF-terminated 76 character lines
    out = bytearray()
    for i in range(0, len(data), 57):
        out += ubinascii.b2a_base64(data[i:i + 57])[:-1]
        out += b"\r\n"
    return out

def send_clip_b64(s):
    # Streams the WAV file from flash as base64 without building it in memory (the file was opened by send_email)
    f = clip_fh
    f.seek(0)
    while True:
        feed_wdt()
        data = f.read(57 * 8)   # whole 57-byte groups, so every base64 line is full (small pieces: a busy heap has no big blocks)
        if not data:
            break
        s.write(b64_lines(data))

def email_tile(color, value, label):
    return ("<td style='background:{};color:#fff;text-align:center;padding:12px;border-radius:8px;width:33%'>"
            "<div style='font-size:24px;font-weight:bold'>{}</div><div style='font-size:13px'>{}</div></td>"
            ).format(color, value, label)

def build_email(kind, with_clip=False, no_clip_why=""):
    # kind is "alarm", "repeat", "clear" or "test"; returns (subject, html body)
    kl = alarm_kind or "Alarm tone"
    tag = alarm_tag
    now = time.time()
    when = fmt_time(now) if clock_synced else "clock not synced"
    strength = "{}%".format(int(shown_frac * 100))
    if kind in ("alarm", "repeat"):
        strength = "{}%".format(int(alarm_peak_frac * 100))
        color = "#c62828"
        title = kl.upper() + " HEARD" + (" - still sounding" if kind == "repeat" else " (already stopped when this was sent)" if not alarm_active else "")
        tiles = [tag, "{} Hz".format(int(alarm_freq)), strength]
        labels = ["Alarm type", "Tone", "Tone strength (peak)"]
        if kind == "repeat":
            when += " &middot; first heard " + fmt_duration(mono() // 1000 - alarm_start_mono // 1000) + " ago"
    elif kind == "clear":
        color = "#2e7d32"
        title = "Alarm sound stopped"
        tiles = [tag, fmt_duration(last_alarm_dur), "Stopped"]
        labels = ["Last alarm type", "Sounded for", "Status"]
    else:
        color = "#1976d2"
        title = "Test email"
        tiles = ["TEST", "{} Hz".format(int(shown_freq)), strength]
        labels = ["Email works", "Loudest tone now", "Tone strength"]
    loc = device_cfg["location"]
    subject = "Red Alert Alarm Watcher{}: {}".format(" (" + loc + ")" if loc else "", title)
    if loc:
        when = esc(loc) + " &middot; " + when
    rows = [
        "<html><body style='margin:0;background:#eef2f7;font-family:Segoe UI,Arial,sans-serif'>",
        "<table width='100%' cellpadding='0' cellspacing='0'><tr><td align='center' style='padding:12px'>",
        "<table width='560' cellpadding='0' cellspacing='0' style='background:#fff;border-radius:10px'>",
        "<tr><td style='background:{};color:#fff;padding:16px 20px;border-radius:10px 10px 0 0'>".format(color),
        "<div style='font-size:22px;font-weight:bold'>&#128293; {}</div>".format(title),
        "<div style='font-size:13px'>{}</div></td></tr>".format(when),
        "<tr><td style='padding:14px'><table width='100%' cellspacing='8'><tr>",
        email_tile(color, tiles[0], labels[0]),
        email_tile("#ef6c00", tiles[1], labels[1]),
        email_tile("#00897b", tiles[2], labels[2]),
        "</tr></table></td></tr>",
    ]
    if kind in ("alarm", "repeat"):
        rows.append("<tr><td style='padding:0 20px 14px;color:#b71c1c;font-size:15px;font-weight:bold'>"
                    "This was detected by sound only. Check your home right away.</td></tr>")
    if kind != "clear":
        idle = idle_level()
        lvl_now = int(alarm_peak_rms if kind in ("alarm", "repeat") else shown_rms)
        # (several short rows, not one string of 1.5 KB: see smtp_write_body)
        rows.append("<tr><td style='padding:0 20px 14px;font-size:13px;color:#444;line-height:1.5'><b>What the numbers mean</b><br>")
        rows.append("<b>{0}</b>: {1}<br>".format(
            labels[0], "what kind of alarm was recognized." if kind != "test" else "this e-mail arrived, so the e-mail settings work."))
        rows.append("<b>Tone</b>: the pitch of the strongest pure tone in the sound, in Hz (smoke and CO alarms are usually 2000-4000 Hz).<br>")
        rows.append("<b>Tone strength</b>: how much of the sound is that one pure tone (for an alarm, the best beep heard so far). A clean alarm beep is 70-100%; a sound with no clear pitch ")
        rows.append("(voices, running water, a furnace) is under 30%. A beep counts only at {}% or more (the Sensitivity setting).<br>".format(int(tone_threshold() * 100)))
        rows.append("<b>Sound level</b> {1}: {0}. This is how loud it was, in the same units as the Sound level tile on the web page ".format(
            lvl_now, "at its loudest during the alarm" if kind in ("alarm", "repeat") else "right now"))
        rows.append("(the room is {} when nothing is sounding). A faint alarm in another room may be only a little above that, and a loud one next to the ".format(
            "about {:.0f}".format(idle) if idle is not None else "not known yet"))
        rows.append("microphone several hundred.</td></tr>")
    if kind != "test" and alarm_start_utc:
        try:
            txt = alarm_detail_text(alarm_start_utc)
        except Exception:
            txt = ""
        if txt:
            lines = txt.split("\n")
            rows.append("<tr><td style='padding:0 20px 14px;font-size:13px;color:#444'><b>How this alarm was heard</b>"
                        "<pre style='margin:6px 0 0;white-space:pre-wrap;font-family:Consolas,monospace;font-size:12px;background:#f5f5f5;"
                        "padding:8px;border-radius:6px'>" + esc(lines[0]))
            for ln in lines[1:]:
                rows.append(esc(ln))
            rows.append("</pre></td></tr>")
    if with_clip:
        rows.append("<tr><td style='padding:0 20px 14px;font-size:14px'>&#127911; A {} second sound clip is attached (alarm.wav).</td></tr>".format(
            clip_len // clip_rate))
    elif no_clip_why:
        rows.append("<tr><td style='padding:0 20px 14px;font-size:13px;color:#555'>No sound clip attached: {}</td></tr>".format(no_clip_why))
    rows.append("<tr><td style='padding:0 20px 8px;font-size:12px;color:#666'>Device ID (MAC address): <b>{}</b></td></tr>".format(device_mac_text()))
    if wifi_ok():
        link = "http://{}/".format(wlan.ifconfig()[0])
        rows.append("<tr><td style='padding:0 20px 16px;font-size:13px'><a href='{0}'>{0}</a></td></tr>".format(link))
    rows.append("</table></td></tr></table></body></html>")
    return subject, rows

clip_for = None                  # alarm (start time) the current clip was recorded for
clip_fh = None                   # the clip file, opened by send_email before the SMTP session (see send_clip_b64)

def send_email(kind):
    global clip_for, smtp_stage, clip_fh
    smtp_stage = "building the message"
    rcpts = email_rcpts()
    if not rcpts:
        raise OSError("no recipients configured")
    with_clip = bool(email_cfg["clip"]) and clip_raw is not None and kind != "clear"
    why = ""
    if kind != "clear" and not with_clip:
        why = ("the option is switched off in the Email settings (tick 'Attach a sound clip')" if not email_cfg["clip"]
               else "the clip buffer is not available: " + (clip_off_why or "unknown reason"))
    # the clip of an alarm e-mail is recorded as soon as the alarm starts (record_alarm_clip) and reused by every try;
    # repeats and tests record a new one
    if with_clip and kind == "alarm" and not alarm_active and clip_for != alarm_start_utc:
        with_clip = False   # the alarm is over and no clip of it exists: recording now would only capture silence
        why = "the alarm had stopped before the e-mail could be sent"
    elif with_clip and (kind != "alarm" or clip_for != alarm_start_utc or not clip_available()):
        with_clip = record_clip()
        clip_for = alarm_start_utc if with_clip and kind == "alarm" else None
        if not with_clip:
            why = clip_info
    clip_fh = None
    if with_clip:   # opened here, where a failure just means no clip: not in the middle of the SMTP session
        try:
            clip_fh = open(CLIP_FILE, "rb")
        except Exception:
            with_clip = False
            why = "the sound clip file could not be opened (memory is tight)"
    try:
        subject, html = build_email(kind, with_clip, esc(why))
        smtp_send([(rcpts, subject, "text/html", html, with_clip)])
    finally:
        if clip_fh is not None:
            try:
                clip_fh.close()
            except Exception:
                pass
            clip_fh = None

def email_reason(e):
    # Turns an exception into a short, readable reason for the web page
    if isinstance(e, MemoryError):
        # (a MemoryError from the TLS library has no error number: say where it happened, and how big the held-back block is)
        return "out of memory while {} - {}; free memory {} bytes, TLS block {} bytes".format(
            smtp_stage or "sending", e, gc.mem_free(), _tls_size())
    errno = e.args[0] if e.args and isinstance(e.args[0], int) else None
    names = {110: "connection timed out", 111: "connection refused", 113: "no route to host",
             104: "connection reset by server", 103: "connection aborted", 116: "connection timed out",
             12: "out of memory during the secure (TLS) connection",
             -2: "server name could not be resolved", -202: "server name could not be resolved"}
    if errno == 12:
        return "out of memory while {} - {}".format(smtp_stage or "sending", tls_info_text() if tls_n_free else "no details")
    if errno in names:
        return "{} ({})".format(names[errno], e)
    msg = str(e)
    if "SMTP 535" in msg or "SMTP 534" in msg:
        msg += " - server rejected the SMTP username or password"
    elif "SMTP 530" in msg:
        msg += " - server requires authentication or STARTTLS"
    return msg or e.__class__.__name__

# Is the e-mail server reachable? Tested at start-up and then every EMAIL_CHECK_S; it is called unreachable only after EMAIL_CHECK_TRIES
# tests in a row failed (EMAIL_CHECK_RETRY_S apart), and then tested every EMAIL_CHECK_FAIL_S, so that a lost connection is noticed
# long before an alarm needs it. While it is down the web page and the OLED flash a warning; if it stays down for hours the
# Pico restarts itself (that restores a stuck network connection), waiting twice as long after each restart that did not help.
mail_ok = None                   # None = not tested yet, True = answers, False = called unreachable
mail_fails = 0                   # tests in a row that failed (the server is called unreachable at EMAIL_CHECK_TRIES)
mail_check_ms = None             # when the server was last tested
mail_checked_mono = 0            # the same on the mono() clock, for "N minutes ago"
mail_down_ms = None              # mono() when the server first failed to answer (None while it answers)
mail_err = ""                    # why the last test failed
mail_net = {"n": 0}              # restarts so far that did not bring the server back
load_json(EMAIL_NET_FILE, mail_net)

def mail_down():
    return mail_ok is False

def mail_reboot_wait_s():
    n = mail_net["n"] if isinstance(mail_net["n"], int) and 0 <= mail_net["n"] < 8 else 8
    return min(EMAIL_REBOOT_S * (1 << n), EMAIL_REBOOT_MAX_S)

def mail_status_text():
    if mail_ok is not False and mail_fails:
        return "last test failed ({} of {}: {}), testing again".format(mail_fails, EMAIL_CHECK_TRIES, mail_err)
    if mail_ok is None:
        return "not tested yet"
    ago = fmt_duration((mono() - mail_checked_mono) // 1000)
    if mail_ok:
        return "reachable (tested {} ago)".format(ago)
    return "NOT REACHABLE for {} - {} (tested {} ago)".format(fmt_duration((mono() - mail_down_ms) // 1000), mail_err, ago)

def mail_check():
    # Opens a connection to the SMTP server and reads its greeting (nothing is sent, no login, no TLS): returns None when the server
    # answers, otherwise the reason. Opening the connection holds the Pico up for at most EMAIL_CONNECT_TIMEOUT_S; the wait for the
    # greeting (up to EMAIL_CHECK_TIMEOUT_S) goes on while the microphone is still being listened to.
    host, port = email_cfg["host"], email_cfg["port"]
    s = None
    try:
        feed_wdt()
        addr = socket.getaddrinfo(host, port)[0][-1]
        feed_wdt()
        s = socket.socket()
        s.settimeout(EMAIL_CONNECT_TIMEOUT_S)
        s.connect(addr)
        feed_wdt()
        if email_cfg["tls"] and port == 465:   # implicit TLS: only the connection can be checked without a handshake
            return None
        s.settimeout(0)   # never wait in recv: the loop below listens to the microphone in between
        end = time.ticks_add(time.ticks_ms(), EMAIL_CHECK_TIMEOUT_S * 1000)
        got = b""
        while b"\n" not in got:
            if time.ticks_diff(time.ticks_ms(), end) >= 0:
                raise OSError("no SMTP greeting from {} within {} s".format(host, EMAIL_CHECK_TIMEOUT_S))
            data = None
            try:
                data = s.recv(128)
            except OSError as e:
                if not e.args or e.args[0] not in (errno.EAGAIN, errno.ETIMEDOUT):
                    raise
            if data is None:   # nothing yet
                try:
                    listen_once()
                except Exception:
                    pass
                web_busy_poll("checking that the e-mail server answers")
                feed_wdt()
                time.sleep_ms(2)
            elif not data:
                raise OSError("SMTP connection closed by " + host)
            else:
                got += data
        if got[:3] != b"220":
            raise OSError("unexpected SMTP greeting from " + host)
        try:
            s.write(b"QUIT\r\n")
        except Exception:
            pass
        return None
    except Exception as e:
        return email_reason(e)
    finally:
        try:
            if s is not None:
                s.close()
        except Exception:
            pass

def mail_note_ok():
    # The server answered (the test, or a real e-mail that went out)
    global mail_ok, mail_fails, mail_down_ms, mail_err, mail_checked_mono
    if mail_ok is False:
        dbg("e-mail server is reachable again after {}", fmt_duration((mono() - mail_down_ms) // 1000))
    mail_ok = True
    mail_fails = 0
    mail_down_ms = None
    mail_err = ""
    mail_checked_mono = mono()
    if mail_net["n"]:
        mail_net["n"] = 0
        save_json(EMAIL_NET_FILE, mail_net, "e-mail network state")

def mail_link_check():
    # Called from housekeeping() when nothing is being heard and no alarm is sounding
    global mail_ok, mail_fails, mail_check_ms, mail_down_ms, mail_err, mail_checked_mono
    if not email_cfg["enabled"] or not email_can_send(email_cfg):
        if mail_ok is not None or mail_fails:
            mail_ok = None
            mail_fails = 0
            mail_down_ms = None
            mail_check_ms = None
        return
    if not wifi_ok():
        return
    now = time.ticks_ms()
    every = EMAIL_CHECK_FAIL_S if mail_ok is False else EMAIL_CHECK_RETRY_S if mail_fails else EMAIL_CHECK_S
    if mail_check_ms is not None and time.ticks_diff(now, mail_check_ms) < every * 1000:
        return
    err = mail_check()
    mail_check_ms = time.ticks_ms()
    feed_wdt()
    if err is None:
        mail_note_ok()
        return
    mail_checked_mono = mono()
    mail_err = err
    mail_fails += 1
    if mail_ok is not False:
        if mail_fails < EMAIL_CHECK_TRIES:
            dbg("e-mail server test failed ({} of {}): {}", mail_fails, EMAIL_CHECK_TRIES, err)
            return
        mail_ok = False
        mail_down_ms = mono()
        dbg("e-mail server NOT reachable ({} tests failed): {}", mail_fails, err)
        print("E-mail server not reachable:", err)
    down_s = (mono() - mail_down_ms) // 1000
    if (down_s >= mail_reboot_wait_s() and not alarm_active and learn_state != "running" and not email_alarm_owed
            and not pattern_in_progress()):
        mail_net["n"] += 1
        save_json(EMAIL_NET_FILE, mail_net, "e-mail network state")
        email_save_pending()
        reboot_now("E-mail server unreachable for {} min".format(down_s // 60))

clip_tried_for = None            # alarm (start time) a clip was last tried for

def record_alarm_clip():
    # Records the sound clip of the alarm that has just started, at once, once per alarm. The e-mail can go out seconds
    # later (a gap after the previous e-mail, a failed try being repeated) and by then the beeps may have stopped.
    global clip_for, clip_tried_for
    if clip_tried_for == alarm_start_utc or not email_cfg["clip"] or clip_raw is None:
        return
    clip_tried_for = alarm_start_utc
    if record_clip():
        clip_for = alarm_start_utc

def email_save_pending():
    # Before a restart (the e-mail state is lost with it): remember which e-mail is still owed
    what = "alarm" if email_alarm_owed else "clear" if email_notified else ""
    if what:
        try:
            with open(EMAIL_PENDING_FILE, "w") as f:
                f.write(what)
        except OSError:
            pass

def email_maybe_send():
    # An "alarm" e-mail for every alarm that starts (even one that is over before the e-mail goes out), a "stopped" e-mail
    # when it ends, repeats while an alarm stays active (if configured), and retries if the server can't be reached
    global email_notified, email_alarm_owed, email_next_ms, email_status, email_fails, email_error, email_last_ms, heap_tag
    if not email_cfg["enabled"] or not email_can_send(email_cfg) or not wifi_ok():
        return
    alarm = alarm_active
    now = time.ticks_ms()
    repeat = False
    if email_alarm_owed:
        if alarm:
            record_alarm_clip()
    elif alarm == email_notified:
        repeat = (alarm and email_cfg["repeat"] > 0 and email_last_ms is not None
                  and time.ticks_diff(now, email_last_ms) >= email_cfg["repeat"] * 60000)
        if not repeat:
            return
    now = time.ticks_ms()   # (recording the clip took 5 seconds)
    if email_next_ms is not None and time.ticks_diff(now, email_next_ms) < 0:
        return
    email_next_ms = time.ticks_add(now, EMAIL_RETRY_S * 1000)
    kind_name = "alarm" if email_alarm_owed else "repeat" if repeat else "alarm" if alarm else "clear"
    if tls_degraded():
        tls_reserve_upgrade()   # the block came back small after an earlier e-mail: try for a bigger one now, from the quiet main loop
    t_mail = time.ticks_ms()
    dbg("EMAIL {} starting (free memory {}, TLS block {} bytes)", kind_name, gc.mem_free(), _tls_size())
    heap_tag = kind_name
    heap_snapshot(heap_tag, "before")
    try:
        send_email(kind_name)
        dbg("EMAIL {} sent in {} ms (sound clip: {})", kind_name, time.ticks_diff(time.ticks_ms(), t_mail), clip_info or "none")
        email_notified = True if kind_name == "alarm" else alarm
        if kind_name == "alarm":
            email_alarm_owed = False
        email_last_ms = time.ticks_ms()
        email_next_ms = time.ticks_add(email_last_ms, EMAIL_GAP_S * 1000)
        email_fails = 0
        email_status = "OK - alert sent " + fmt_time(time.time())
        email_error = ""
        mail_note_ok()
    except Exception as e:
        email_fails += 1
        print("Email send failed:", e)
        reason = email_reason(e)
        dbg("EMAIL {} FAILED after {} ms: {}", kind_name, time.ticks_diff(time.ticks_ms(), t_mail), reason)
        what = "repeat ALARM" if repeat else "ALARM" if kind_name == "alarm" else "alarm-stopped"
        if email_fails >= EMAIL_MAX_TRIES:
            email_notified = alarm  # stop retrying this alarm change
            email_alarm_owed = False
            email_last_ms = time.ticks_ms()  # a repeat is next tried after a full interval
            email_fails = 0
            email_status = "FAILED ({}) - gave up".format(reason)
            email_error = "The {} email could not be sent, giving up: {}".format(what, reason)
        else:
            email_status = "FAILED ({}) - retrying".format(reason)
            email_error = "The {} email could not be sent (will retry): {}".format(what, reason)
        # The heap can no longer hold a TLS handshake; a fresh start restores it (the owed e-mail is sent after it). After the
        # second failure of any e-mail, or at once for an "alarm stopped" e-mail while nothing is sounding or being heard
        # (a restart takes ~5 s of not listening, so never while beeps are being heard).
        if (mono() > 120000 and (tls_degraded() or reason.startswith("out of memory"))
                and (email_fails >= 2 or kind_name in ("alarm", "repeat") or (kind_name == "clear" and not alarm_active and not pattern_in_progress()))):
            email_save_pending()
            reboot_now("Memory fragmented")   # the heap can no longer hold a TLS handshake; a fresh start restores it
    heap_tag = ""
    feed_wdt()

def send_learn_email():
    if not email_can_send(email_cfg):
        raise OSError("email settings are incomplete (see the Email section on the main page)")
    rcpts = email_rcpts()
    if not rcpts:
        raise OSError("no recipients configured")
    smtp_send([(rcpts, "Red Alert Alarm Watcher: learn analysis", "text/plain",
                learn_summary_lines() + ["Device ID (MAC address): " + device_mac_text()], "learn")])

def learn_email_maybe_send():
    # Sends the analysis of the last learn run once (queued by learn_finish or the "Email it to me" link)
    global learn_email_pending, learn_email_status
    if not learn_email_pending or not wifi_ok() or learn_state == "running":
        return
    learn_email_pending = False
    if not email_cfg["enabled"]:
        learn_email_status = "E-mail alerts are not enabled (see the Email section on the main page)"
        return
    try:
        send_learn_email()
        learn_email_status = "Analysis e-mailed " + fmt_time(time.time())
    except Exception as e:
        print("Learn analysis email failed:", e)
        learn_email_status = "Analysis e-mail FAILED: " + email_reason(e)
    feed_wdt()

def apply_email_form(body, test):
    # Returns an error message, or None when the settings were applied and saved
    global email_next_ms, mail_ok, mail_fails, mail_check_ms, mail_down_ms, mail_err, mail_checked_mono
    form = {}
    for pair in body.split("&"):
        k, _, v = pair.partition("=")
        form[k] = url_decode(v).replace("\r", "").replace("\n", "")
    host = form.get("host", "").strip()
    for pre in ("http://", "https://", "smtp://"):
        if host.startswith(pre):
            host = host[len(pre):]
    host = host.split("/")[0]
    try:
        port = int(form.get("port", "").strip())
    except ValueError:
        return "Port must be a whole number"
    if not 1 <= port <= 65535:
        return "Port must be 1-65535"
    tls = form.get("tls", "")
    if tls not in ("0", "1"):
        return "Invalid SSL/TLS setting"
    user = form.get("user", "").strip()
    if "clear_password" in form and form.get("password"):
        return "Enter a new password or clear the saved password, not both"
    password = "" if "clear_password" in form else form.get("password") or email_cfg["password"]
    to = ",".join(split_addrs(form.get("to", "")))
    for a in split_addrs(to):
        if "@" not in a or " " in a or "<" in a or ">" in a:
            return "Invalid email address: " + a
    enabled = "enabled" in form
    if (enabled or test) and not to:
        return "A recipient email address is required"
    if (enabled or test) and not host:
        return "SMTP server address is required"
    if (enabled or test) and bool(user) != bool(password):
        return "Enter both the SMTP username and password, or leave both blank for a server without authentication"
    try:
        repeat = int(form.get("repeat", "0") or 0)
    except ValueError:
        repeat = -1
    if repeat not in dict(EMAIL_REPEAT_OPTIONS):
        return "Invalid repeat interval"
    updated = email_cfg.copy()
    updated.update({"enabled": enabled, "host": host, "port": port, "tls": tls == "1", "user": user,
                    "password": password, "to": to, "repeat": repeat, "clip": "clip" in form, "tag": "tag" in form})
    if not save_json(EMAIL_FILE, updated, "email settings"):
        return "Could not save email settings"
    server_changed = any(updated[k] != email_cfg[k] for k in ("enabled", "host", "port", "tls", "user", "password"))
    email_cfg.update(updated)
    if server_changed:
        mail_ok, mail_fails, mail_check_ms, mail_down_ms, mail_err, mail_checked_mono = None, 0, None, None, "", 0
    email_next_ms = None
    return None

# Home Assistant push (REST API: POST /api/states/<entity_id>) ----------------
def ha_post(entity_id, state, attrs):
    body = json.dumps({"state": state, "attributes": attrs}).encode()
    head = ("POST /api/states/{} HTTP/1.0\r\nHost: {}\r\nAuthorization: Bearer {}\r\n"
            "Content-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n"
            ).format(entity_id, ha_cfg["host"], ha_cfg["token"], len(body))
    s = socket.socket()
    try:
        s.settimeout(HA_TIMEOUT_S)
        s.connect(socket.getaddrinfo(ha_cfg["host"], ha_cfg["port"])[0][-1])
        send_all(s, head)
        send_all(s, body)
        resp = s.recv(32)
    finally:
        s.close()
    code = resp[9:12].decode() if len(resp) >= 12 else "no reply"
    if code not in ("200", "201"):
        raise OSError("HTTP " + code)

def ha_send_all():
    # Only the alarm sensor is sent: one request (about 0.2 s) each time, so listening is hardly interrupted
    feed_wdt()
    loc = device_cfg["location"]
    kind = alarm_kind if alarm_active else "none"
    if alarm_active:
        msg = "{} heard{}".format(alarm_kind, " at " + loc if loc else "")
    else:
        msg = "Alarm stopped" + (" at " + loc if loc else "")
    ha_post("binary_sensor.{}_alarm".format(ha_cfg["prefix"]), "on" if alarm_active else "off",
            {"friendly_name": "Red Alert Alarm Watcher {}Alarm Sounding".format(loc + " " if loc else ""), "device_class": "safety",
             "location": loc, "message": msg,
             "alarm_type": kind, "tone_hz": int(alarm_freq) if alarm_active else 0})

def ha_maybe_send():
    global ha_last_ms, ha_last_alarm, ha_status
    if not (ha_cfg["enabled"] and ha_cfg["host"] and ha_cfg["token"]) or not wifi_ok():
        return
    now = time.ticks_ms()
    alarm = alarm_active
    interval = ha_cfg["interval"] * 1000
    due = ha_last_ms is None or time.ticks_diff(now, ha_last_ms) >= interval
    if not due and alarm == ha_last_alarm:
        return  # nothing new; an alarm change is pushed immediately
    ha_last_ms = now
    ha_last_alarm = alarm
    t_ha = time.ticks_ms()
    try:
        ha_send_all()
        net_mark()
        dbg("Home Assistant: alarm state '{}' pushed in {} ms", "on" if alarm else "off", time.ticks_diff(time.ticks_ms(), t_ha))
        ha_status = "OK - last sent " + (fmt_time(time.time()) if clock_synced else "just now")
    except Exception as e:
        ha_status = "FAILED ({}) - retrying".format(e)
        dbg("Home Assistant push FAILED after {} ms: {}", time.ticks_diff(time.ticks_ms(), t_ha), e)
        print("Home Assistant push failed:", e)
        ha_last_ms = time.ticks_add(now, -max(0, interval - HA_RETRY_S * 1000))
    feed_wdt()

def apply_ha_form(body):
    # Returns an error message, or None when the settings were applied and saved
    global ha_last_ms
    form = {}
    for pair in body.split("&"):
        k, _, v = pair.partition("=")
        form[k] = url_decode(v).replace("\r", "").replace("\n", "").strip()
    host = form.get("host", "")
    for pre in ("http://", "https://"):
        if host.startswith(pre):
            host = host[len(pre):]
    host = host.split("/")[0]
    try:
        port = int(form.get("port") or 8123)
        interval = int(form.get("interval") or 60)
    except ValueError:
        return "Port and interval must be whole numbers"
    if not 1 <= port <= 65535:
        return "Port must be 1-65535"
    if not 10 <= interval <= 86400:
        return "Interval must be 10-86400 seconds"
    prefix = "".join(c for c in form.get("prefix", "").lower() if c.isalpha() or c.isdigit() or c == "_") or "alarm_watcher"
    enabled = "enabled" in form
    token = form.get("token") or ha_cfg["token"]  # blank keeps the saved token
    if enabled and not (host and token):
        return "Host and access token are required to enable sending"
    ha_cfg.update({"enabled": enabled, "host": host, "port": port, "token": token,
                   "prefix": prefix, "interval": interval})
    save_json(HA_FILE, ha_cfg, "Home Assistant settings")
    ha_last_ms = None  # push on the next loop pass
    return None

# System information ------------------------------------------------------------
temp_adc = None

def fmt_bytes(n):
    if n >= 1048576:
        return "{:.2f} MB".format(n / 1048576)
    return "{:.0f} KB".format(n / 1024)

def wifi_quality(rssi):
    if rssi is None:
        return None
    if rssi >= -50:
        return "Great"
    if rssi >= -60:
        return "Good"
    if rssi >= -70:
        return "Fair"
    return "Poor"

def system_usage_class(used_pct):
    if used_pct >= 90:
        return "sys-bad"
    if used_pct >= 70:
        return "sys-warn"
    return "sys-good"

def chip_temp_f():
    global temp_adc
    try:
        if temp_adc is None:
            try:
                temp_adc = machine.ADC(machine.ADC.CORE_TEMP)
            except Exception:
                temp_adc = machine.ADC(4)
        raw = temp_adc.read_u16() * 3.3 / 65535
        return round((27 - (raw - 0.706) / 0.001721) * 9 / 5 + 32, 1)
    except Exception:
        return None

def system_stats():
    gc.collect()
    ram_free = gc.mem_free()
    ram_used = gc.mem_alloc()
    st = {"ram_used": ram_used, "ram_free": ram_free, "ram_total": ram_free + ram_used,
          "flash_total": None, "flash_free": None, "chip_temp_f": chip_temp_f(), "rssi": None, "wifi_quality": None,
          "cpu_mhz": machine.freq() // 1000000,
          "uptime_s": mono() // 1000}
    try:
        vfs = os.statvfs("/")
        st["flash_total"] = vfs[1] * vfs[2]
        st["flash_free"] = vfs[1] * vfs[3]
    except Exception:
        pass
    try:
        st["rssi"] = wlan.status('rssi')
        st["wifi_quality"] = wifi_quality(st["rssi"])
    except Exception:
        pass
    return st

def system_card_html(cli):
    st = system_stats()
    ram_total = st["ram_total"]
    ram_pct = st["ram_used"] * 100 // ram_total
    ram_value = "{} used of {} ({}% used, {} free)".format(
        fmt_bytes(st["ram_used"]), fmt_bytes(ram_total), ram_pct, fmt_bytes(st["ram_free"]))
    rows = [
        ("RAM", "<span class='{}'>{}</span>".format(system_usage_class(ram_pct), ram_value)),
    ]
    fl_total = st["flash_total"]
    if fl_total:
        fl_used = fl_total - st["flash_free"]
        fl_pct = fl_used * 100 // fl_total
        fl_value = "{} used of {} ({}% used, {} free)".format(
            fmt_bytes(fl_used), fmt_bytes(fl_total), fl_pct, fmt_bytes(st["flash_free"]))
        rows.append(("Flash storage", "<span class='{}'>{}</span>".format(
            system_usage_class(fl_pct), fl_value)))
    up = st["uptime_s"]
    wifi_signal = "{} dBm - {}".format(st["rssi"], st["wifi_quality"]) if st["rssi"] is not None else "N/A"
    wifi_class = {"Great": "sys-good", "Good": "sys-good", "Fair": "sys-warn",
                  "Poor": "sys-bad"}.get(st["wifi_quality"])
    if wifi_class:
        wifi_signal = "<span class='{}'>{}</span>".format(wifi_class, wifi_signal)
    rows += [
        ("CPU clock", "{} MHz".format(st["cpu_mhz"])),
        ("Chip temperature", "{:.1f} &deg;F".format(st["chip_temp_f"]) if st["chip_temp_f"] is not None else "N/A"),
        ("WiFi signal", "{}<br><span class='note'>For best WiFi reception, direct the vented side of the unit nearest the LED display toward your WiFi source. The antenna is behind the display, opposite the USB cable input.</span>".format(wifi_signal)),
        ("Display", esc(display_info)),
        ("Uptime", "{}d {}h {}m".format(up // 86400, up % 86400 // 3600, up % 3600 // 60)),
        ("Last restart", esc(last_restart)),
    ]
    h = PageOut(cli) + "<div class='card'><h3>System</h3><table>"
    for k, v in rows:
        h += "<tr><td>{}</td><td>{}</td></tr>".format(k, v)
    h += "</table></div>"
    h.flush()

def fw_info_html():
    h = "<table>"
    for name in ("app.py", "main.py", "boot.py"):
        d = fw_info[name]
        if isinstance(d, list):   # older format (date, upload time)
            d = d[0] if d else ""
        if not d:
            if name != APP_FILE:
                continue
            txt = "date unknown (not uploaded from this page)"
        else:
            txt = esc(d)
        h += "<tr><td>{}</td><td>{}</td></tr>".format(name, txt)
    return h + "</table>"

def email_setup_warning_html():
    missing = email_missing_settings(email_cfg)
    if not missing:
        return ""
    return (("<div class='mailfail'><h2>&#9993; PRIORITY: EMAIL SETUP NEEDS ATTENTION</h2>"
             "<p>Missing or invalid: {}. Email alerts may not work until configured. "
             "<a href='#emailcfg'>Open Email settings</a> and send a test email.</p>"
             "<p>Username and password may both be blank if your server does not require authentication.</p></div>")
            .format(esc(", ".join(missing))))

def email_card_html(cli):
    c = email_cfg
    h = PageOut(cli) + "<div class='card'><h3>Email alerts <span class='pill {}'>{}</span></h3>".format(
        "ok" if c["enabled"] else "bad", "ON" if c["enabled"] else "OFF")
    h += "<p class='note'>Status: {}</p>".format(esc(email_status))
    if c["enabled"] and email_can_send(c):
        h += "<p class='note'>Server check ({}): {}. Tested at start-up and then every {} minutes.</p>".format(
            esc(c["host"]), esc(mail_status_text()), EMAIL_CHECK_S // 60)
    h += "<details id='emailcfg'{}><summary>Email settings</summary>".format(" open" if email_missing_settings(c) else "")
    h += "<form class='ha' action='/emailset' method='post'>"
    h += "<label><input type='checkbox' name='enabled'{}> Enable email alerts (sent when an alarm is heard and when it stops)</label>".format(
        " checked" if c["enabled"] else "")
    h += "<label>SMTP server address</label><input type='text' name='host' placeholder='smtp.example.com' value='{}'>".format(esc(c["host"]))
    h += "<label>Port</label><input type='number' name='port' min='1' max='65535' value='{}'>".format(esc(c["port"]))
    h += "<label>SSL/TLS</label><select name='tls'><option value='1'{}>Enabled</option><option value='0'{}>Disabled</option></select>".format(
        " selected" if c["tls"] else "", "" if c["tls"] else " selected")
    h += "<label>SMTP username</label><input type='text' name='user' autocomplete='off' value='{}'>".format(esc(c["user"]))
    h += "<label>SMTP password</label><input type='password' name='password' autocomplete='off' placeholder='{}'>".format(
        "saved - leave blank to keep" if c["password"] else "")
    if c["password"]:
        h += "<label><input type='checkbox' name='clear_password'> Clear saved SMTP password</label>"
    h += "<label>Email recipient</label><input type='text' name='to' placeholder='me@example.com' value='{}'>".format(esc(c["to"]))
    h += "<label><input type='checkbox' name='clip'{}> Attach a {} second sound clip (WAV) to alarm and test emails</label>".format(
        " checked" if c["clip"] else "", CLIP_SECONDS)
    h += "<label><input type='checkbox' name='tag'{}> For a Gmail recipient, add this device's ID to the address (name+id@gmail.com) so you can tell which Red Alert Alarm Watcher sent it</label>".format(
        " checked" if c["tag"] else "")
    h += "<p class='note'>This device's ID (MAC address): {} &middot; as a Gmail address: name+{}@gmail.com</p>".format(device_mac_text(), device_mac())
    h += "<label>Repeat alarm email while the same alarm is still sounding</label><select name='repeat'>"
    for mins, label in EMAIL_REPEAT_OPTIONS:
        h += "<option value='{}'{}>{}</option>".format(mins, " selected" if mins == c["repeat"] else "", label)
    h += "</select>"
    h += ("<p class='note'>Separate multiple recipients with commas. SMTP username and password may both be blank only if the server does not require authentication. "
          "With TLS enabled, port 465 uses implicit TLS; other ports use STARTTLS. Without TLS, mail and credentials are unencrypted. "
          "Server certificates are not verified. The password is stored on the device.</p>")
    h += "<input type='submit' value='Save'> <button type='submit' formaction='/emailtest'>Save &amp; send test email</button>"
    h += "</form></details></div>"
    h.flush()

def ha_card_html(cli):
    c = ha_cfg
    h = PageOut(cli) + "<div class='card'><h3>Home Assistant <span class='pill {}'>{}</span></h3>".format(
        "ok" if c["enabled"] else "bad", "sending ON" if c["enabled"] else "sending OFF")
    h += "<p class='note'>Status: {}</p>".format(esc(ha_status))
    h += "<details id='hacfg'><summary>Home Assistant settings</summary>"
    h += "<form class='ha' action='/haset' method='post'>"
    h += "<label><input type='checkbox' name='enabled'{}> Send the alarm state to Home Assistant</label>".format(
        " checked" if c["enabled"] else "")
    h += "<label>Host / IP address</label><input type='text' name='host' placeholder='192.168.1.50' value='{}'>".format(esc(c["host"]))
    h += "<label>Port</label><input type='number' name='port' min='1' max='65535' value='{}'>".format(c["port"])
    h += "<label>Long-lived access token</label><input type='password' name='token' autocomplete='off' placeholder='{}'>".format(
        "saved - leave blank to keep" if c["token"] else "paste token from your HA profile")
    h += "<label>Entity name prefix</label><input type='text' name='prefix' value='{}'>".format(esc(c["prefix"]))
    h += "<label>Send a keep-alive every (seconds, 10-86400)</label><input type='number' name='interval' min='10' max='86400' value='{}'>".format(c["interval"])
    h += "<p class='note'>Creates binary_sensor.{0}_alarm (\"Alarm Sounding\"). It is pushed immediately when the alarm starts or stops, and again every interval so it reappears after Home Assistant restarts.</p>".format(esc(c["prefix"]))
    h += "<input type='submit' value='Save'></form></details></div>"
    h.flush()

# Webserver -----------------------------------------------------------------
srv = None
web_last_req = ""                # request line of the latest web request (only kept while the debug log is recording)
# A request is read with a small recv: recv(4096) asks the heap for a 4 KB block on every request, and in a noisy room (lots of beeps
# heard, garbage collection put off) the free heap breaks into small pieces: the debug log showed "MemoryError ... allocating 4097
# bytes" with 88 KB free, and the page was never answered. The request line and headers of any browser fit in this; the handlers
# of the forms read the rest of a POST themselves.
WEB_READ_BYTES = 1500
WEB_BUSY_PAGE = True             # while beeps that might be an alarm are heard (or an alarm is being learned) the main page is not built (it would stop the Pico listening for half a second): a short "busy" page is sent instead, with a link to the full page
WEB_RETRY_S = 30                 # how soon the "busy" page, and an open page that was not answered, try again
WEB_FULL_GAP_S = 20              # ...but even while beeps are heard, the full page is sent whenever this long has passed since the last one, so a visitor always gets it
web_full_ms = None               # when the full page was last started
web_resp_started = False         # something has been sent for the request being handled (see handle_client)
# The answer of last resort, ready-made so that sending it needs no memory: for a request whose page could not be built
WEB_EMERGENCY_HEAD = b"HTTP/1.0 503 Service Unavailable\r\nRetry-After: 30\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n"
WEB_EMERGENCY_BODY = (b"<html><head><meta charset='utf-8'><meta http-equiv='refresh' content='30'><title>Red Alert Alarm Watcher - busy</title></head>"
                 b"<body style='font-family:Segoe UI,Arial,sans-serif;background:#eef2f7;color:#1f2d3d'>"
                 b"<div style='max-width:520px;margin:40px auto;background:#fff;border-radius:10px;padding:18px 22px'>"
                 b"<h2 style='color:#8e1b0e;margin-top:0'>Red Alert Alarm Watcher is busy</h2>"
                 b"<p>The Pico is short of memory for a moment while it listens to a lot of sound. Nothing is wrong: "
                 b"listening for alarms comes first. This page tries again by itself in 30 seconds.</p>"
                 b"<p><a href='/'>Try again now</a></p></div></body></html>")
# For an HTML page that failed half way (the browser has the start of it and would show a blank page): closes it and says what happened
WEB_TRAILER = (b"</div></div><div style='font-family:Segoe UI,Arial,sans-serif;margin:20px;padding:14px;background:#fff3e0;"
               b"border:2px solid #ef6c00;border-radius:8px'><b>This page could not be completed</b>: the Pico is short of memory for a moment. "
               b"It reloads by itself in 5 seconds.</div><script>setTimeout(function(){location.reload();},5000);</script></body></html>")

def client_text(addr):
    # accept() returns (ip text, port) in current MicroPython; older builds return raw bytes (family, port, 4 IP bytes)
    try:
        if isinstance(addr, tuple):
            return str(addr[0])
        return "{}.{}.{}.{}".format(addr[4], addr[5], addr[6], addr[7]) if len(addr) >= 8 else ubinascii.hexlify(addr).decode()
    except Exception:
        return "?"

def start_webserver(port=80, backlog=3):   # (a browser opens several connections at once; with room for only one the page request could be turned away)
    addr = socket.getaddrinfo('0.0.0.0', port)[0][-1]
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(addr)
    s.listen(backlog)
    s.setblocking(False)  # never hold up the audio listening while waiting for a visitor
    print("Web server listening on", addr)
    return s

def http_reply(cli, code, text):
    cli.send("HTTP/1.0 {}\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n{}".format(code, text).encode())

def redirect(cli, where="/"):
    cli.send("HTTP/1.0 303 See Other\r\nLocation: {}\r\n\r\n".format(where).encode())

def send_clip_wav(cli):
    if not clip_available():
        return http_reply(cli, "404 Not Found", "No sound clip recorded yet - one is recorded with the next alarm or test email")
    send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: audio/wav\r\nContent-Length: {}\r\nConnection: close\r\n\r\n".format(
        os.stat(CLIP_FILE)[6]))
    with open(CLIP_FILE, "rb") as f:
        while True:
            feed_wdt()
            data = f.read(2048)
            if not data:
                break
            send_all(cli, data)

def file_exists(name):
    try:
        os.stat(name)
        return True
    except OSError:
        return False

def content_length(req, sep):
    length = 0
    for line in req[:sep].decode().split("\r\n")[1:]:
        name, _, val = line.partition(":")
        if name.strip().lower() == "content-length":
            length = int(val.strip())
    return length

def upload_target(path):
    # Firmware names are fixed; JSON names must be simple file names, not paths.
    name = query(path).get("name", "")
    if name.lower() in ("boot.py", "main.py", APP_FILE):
        return name.lower()
    if (name.lower().endswith(".json") and 5 < len(name) <= 64
            and all(c in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for c in name[:-5])):
        return name
    return None

def handle_json_upload(cli, req, sep, length, target):
    if length <= 0 or length > MAX_JSON_UPLOAD_BYTES:
        return http_reply(cli, "400 Bad Request", "JSON file must be at most 16 KB - nothing changed")
    temp = "upload_new.json.tmp"
    cli.settimeout(5)
    got = 0
    try:
        with open(temp, "wb") as f:
            body = req[sep + 4:]
            while True:
                f.write(body)
                got += len(body)
                feed_wdt()
                if got >= length:
                    break
                body = cli.recv(1024)
                if not body:
                    break
    except Exception as e:
        print("JSON upload failed:", e)
        got = -1
    if got != length:
        if file_exists(temp):
            os.remove(temp)
        return http_reply(cli, "400 Bad Request", "Upload incomplete - nothing changed")
    gc.collect()
    try:
        with open(temp) as f:
            json.load(f)
    except Exception as e:
        print("JSON validation failed:", e)
        os.remove(temp)
        return http_reply(cli, "400 Bad Request", "JSON could not be validated - nothing changed: {}".format(e))
    backup = target + ".bak"
    moved = False
    try:
        if file_exists(target):
            if file_exists(backup):
                os.remove(backup)
            os.rename(target, backup)
            moved = True
        os.rename(temp, target)
    except OSError as e:
        print("JSON replacement failed:", e)
        if moved:
            try:
                os.rename(backup, target)
            except OSError as restore_error:
                print("JSON restore failed:", restore_error)
                return http_reply(cli, "500 Internal Server Error",
                                  "Replacement failed; restore {} from {}: {}".format(target, backup, restore_error))
        if file_exists(temp):
            os.remove(temp)
        return http_reply(cli, "500 Internal Server Error", "Replacement failed - original unchanged: {}".format(e))
    http_reply(cli, "200 OK", "Updated {} - rebooting now".format(target))
    cli.close()
    time.sleep_ms(500)
    note_reboot("configuration update ({})".format(target))
    machine.reset()

def handle_upload(cli, req):
    # Receives firmware or JSON as the raw POST body, validates it, swaps it in and reboots.
    sep = req.find(b"\r\n\r\n")
    if sep < 0:
        return http_reply(cli, "400 Bad Request", "Bad request")
    length = content_length(req, sep)
    path = req[:sep].decode().split("\r\n")[0].split(" ")[1]
    target = upload_target(path)
    if target is None:
        return http_reply(cli, "400 Bad Request", "Unknown file name - use app.py, main.py, boot.py or a simple .json file name")
    if target.lower().endswith(".json"):
        return handle_json_upload(cli, req, sep, length, target)
    if length <= 0 or length > (MAX_UPLOAD_BYTES if target == APP_FILE else MAX_BOOT_BYTES):
        return http_reply(cli, "400 Bad Request", "Bad file size")
    cli.settimeout(5)
    got = 0
    try:
        with open("main_new.py", "wb") as f:
            body = req[sep + 4:]
            while True:
                f.write(body)
                got += len(body)
                feed_wdt()
                if got >= length:
                    break
                body = cli.recv(1024)
                if not body:
                    break
    except Exception as e:
        got = -1
        print("Upload failed:", e)
    if got != length:
        if file_exists("main_new.py"):
            os.remove("main_new.py")
        return http_reply(cli, "400 Bad Request", "Upload incomplete - nothing changed")
    # Reject files with syntax errors so a bad upload can't stop the device from booting
    gc.collect()
    try:
        with open("main_new.py") as f:
            compile(f.read(), "main_new.py", "exec")
    except SyntaxError as e:
        os.remove("main_new.py")
        return http_reply(cli, "400 Bad Request", "Syntax error - nothing changed: {}".format(e))
    except Exception:
        pass  # e.g. out of memory while compiling; accept the file
    backup = target[:-3] + "_old.py"
    if file_exists(backup):
        os.remove(backup)
    if file_exists(target):
        os.rename(target, backup)  # keep the previous version as a backup
    os.rename("main_new.py", target)
    mod = query(path).get("mod", "")   # the file's date on the PC as YYYYMMDDHHMMSS (browser local time)
    file_date = "{}-{}-{} {}:{}:{}".format(mod[0:4], mod[4:6], mod[6:8], mod[8:10], mod[10:12], mod[12:14]) if len(mod) == 14 and mod.isdigit() else ""
    fw_info[target] = file_date
    save_json(FW_INFO_FILE, fw_info, "firmware info")
    http_reply(cli, "200 OK", "Updated {} - rebooting now".format(target))
    cli.close()
    time.sleep_ms(500)
    note_reboot("firmware update ({})".format(target))
    machine.reset()

def handle_email_save(cli, req, test):
    global email_status, email_error
    sep = req.find(b"\r\n\r\n")
    if sep < 0:
        return http_reply(cli, "400 Bad Request", "Bad request")
    length = content_length(req, sep)
    if length > 2048:
        return http_reply(cli, "400 Bad Request", "Form too large")
    body = req[sep + 4:]
    while len(body) < length:
        more = cli.recv(1024)
        if not more:
            break
        body += more
    err = apply_email_form(body.decode(), test)
    if err:
        return http_reply(cli, "400 Bad Request", err + " - go back and fix it.")
    if test:
        try:
            send_email("test")
            email_status = "OK - test email sent " + fmt_time(time.time())
            email_error = ""
        except Exception as e:
            reason = email_reason(e)
            email_status = "TEST FAILED ({})".format(reason)
            email_error = "The test email could not be sent: " + reason
            print("Test email failed:", e)
        feed_wdt()
    redirect(cli)

def handle_ha_save(cli, req):
    sep = req.find(b"\r\n\r\n")
    if sep < 0:
        return http_reply(cli, "400 Bad Request", "Bad request")
    length = content_length(req, sep)
    if length > 2048:
        return http_reply(cli, "400 Bad Request", "Form too large")
    body = req[sep + 4:]
    while len(body) < length:
        more = cli.recv(1024)
        if not more:
            break
        body += more
    err = apply_ha_form(body.decode())
    if err:
        return http_reply(cli, "400 Bad Request", err + " - nothing changed. Go back and fix it.")
    redirect(cli)

def apply_detect(q):
    try:
        sens = int(q.get("sens", detect_cfg["sens"]))
        cycles = int(q.get("cycles", detect_cfg["cycles"]))
        cont = int(q.get("cont", detect_cfg["cont_s"]))
        latch_s = int(q.get("latch", detect_cfg["latch_s"]))
    except ValueError:
        return
    if (0 <= sens < len(SENS_OPTIONS) and cycles in CYCLES_OPTIONS and cont in dict(CONT_OPTIONS)
            and latch_s in dict(LATCH_OPTIONS)):
        detect_cfg.update({"sens": sens, "cycles": cycles, "cont_s": cont, "latch_s": latch_s, "other": "other" in q})
        save_json(DETECT_FILE, detect_cfg, "detection settings")

# Learned tones and settings backup -------------------------------------------------------
def clean_detect(d):
    sens = int(d.get("sens", detect_cfg["sens"]))
    cycles = int(d.get("cycles", detect_cfg["cycles"]))
    cont = int(d.get("cont_s", detect_cfg["cont_s"]))
    latch_s = int(d.get("latch_s", detect_cfg["latch_s"]))
    if not (0 <= sens < len(SENS_OPTIONS) and cycles in CYCLES_OPTIONS and cont in dict(CONT_OPTIONS)
            and latch_s in dict(LATCH_OPTIONS)):
        raise ValueError("detection options are out of range")
    return {"sens": sens, "cycles": cycles, "cont_s": cont, "latch_s": latch_s, "other": bool(d.get("other", True))}

def settings_text():
    t = '{"version": 1,\n "detect": ' + json.dumps(detect_cfg) + ',\n "oled": ' + json.dumps(oled_cfg) + ',\n "tones": ['
    t += ",".join("\n  " + json.dumps(x) for x in tones)
    return t + "\n ]}\n"

def apply_settings(text):
    # Returns an error message, or None when the uploaded settings were validated, applied and saved
    try:
        data = json.loads(text.decode() if isinstance(text, bytes) else text)
        if not isinstance(data, dict):
            return "This is not a settings file"
        new_detect = clean_detect(data["detect"]) if "detect" in data else None
        new_oled = None
        if "oled" in data:
            new_oled = {"flip": bool(data["oled"].get("flip", False)), "summary": bool(data["oled"].get("summary", False))}
        new_tones = None
        if "tones" in data:
            lst = data["tones"]
            if not isinstance(lst, list) or len(lst) > MAX_TONES:
                return "'tones' must be a list of at most {} entries".format(MAX_TONES)
            new_tones = []
            for i, t in enumerate(lst):
                try:
                    new_tones.append(clean_tone(t))
                except ValueError as e:
                    return "Tone {}: {}".format(i + 1, e)
    except Exception as e:
        return "The settings file could not be read: {}".format(e)
    if new_detect:
        detect_cfg.update(new_detect)
        save_json(DETECT_FILE, detect_cfg, "detection settings")
    if new_tones is not None:
        tones[:] = new_tones
        save_tones()
    if new_oled:
        oled_cfg.update(new_oled)
        save_json(OLED_FILE, oled_cfg, "OLED settings")
        display.set_flip(oled_cfg["flip"])
        display.clear()
        render_oled(True)
    return None

def handle_settings_upload(cli, req):
    sep = req.find(b"\r\n\r\n")
    if sep < 0:
        return http_reply(cli, "400 Bad Request", "Bad request")
    length = content_length(req, sep)
    if length <= 0 or length > 16000:
        return http_reply(cli, "400 Bad Request", "Settings file too large (16 KB at most) - nothing changed")
    body = req[sep + 4:]
    while len(body) < length:
        more = cli.recv(1024)
        if not more:
            break
        body += more
        feed_wdt()
    if len(body) != length:
        return http_reply(cli, "400 Bad Request", "Upload incomplete - nothing changed")
    err = apply_settings(body)
    if err:
        return http_reply(cli, "400 Bad Request", err + " - nothing changed")
    http_reply(cli, "200 OK", "Settings applied")

def send_settings(cli):
    body = settings_text().encode()
    send_all(cli, ("HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
                   "Content-Disposition: attachment; filename=\"alarmwatcher-settings.json\"\r\n"
                   "Content-Length: {}\r\nConnection: close\r\n\r\n").format(len(body)))
    send_all(cli, body)

TONE_NUMS = ("freq", "tol", "count", "beep", "gap", "pause", "pause2", "cycles", "lvl", "rel")

def tone_nums_html(t, h=None):
    # Editable definition of an alarm tone (shown for learned tones and for a just-learned one). With a PageOut h the text is added to
    # it (and sent in pieces); without one it is returned as a string.
    if h is None:
        h = ""
    h += "<p>Tone frequency <input type='number' name='freq' min='300' max='6000' value='{}'> Hz &nbsp; &plusmn;<input type='number' name='tol' min='50' max='600' value='{}'> Hz</p>".format(
        t["freq"], t["tol"])
    h += "<p>Beeps in a group <input type='number' name='count' min='0' max='8' value='{}'> <span class='note'>(0 = one steady tone, 1 = single beeps)</span></p>".format(t["count"])
    h += "<p>Beep length <input type='number' name='beep' min='20' max='12000' value='{}'> ms &nbsp; Gap between beeps of a group <input type='number' name='gap' min='0' max='6000' value='{}'> ms</p>".format(
        t["beep"], t["gap"])
    h += "<p>Pause between groups <input type='number' name='pause' min='0' max='120000' value='{}'> ms &nbsp; Alternate longer pause <input type='number' name='pause2' min='0' max='120000' value='{}'> ms <span class='note'>(0 = none)</span></p>".format(
        t["pause"], t["pause2"])
    if t["tol"] > FAINT_TOL_MAX:
        h += ("<p class='note'>A pitch window wider than +-{} Hz also matches television, voices and music. Narrow it unless the alarm's pitch "
              "really varies that much.</p>").format(FAINT_TOL_MAX)
    h += "<p>Confirm after <input type='number' name='cycles' min='1' max='10' value='{}'> cycles</p>".format(t["cycles"])
    h += ("<p><label><input type='checkbox' name='dist' value='1'{} onchange=\"this.parentNode.nextSibling.style.display=this.checked?'inline':'none'\"> "
          "Faint alarm detection</label><span{}> &nbsp; beeps count from "
          "<input type='number' name='rel' min='110' max='1000' value='{}'> % of the idle sound level</span></p>").format(
        " checked" if t.get("dist") else "", "" if t.get("dist") else " style='display:none'", t["rel"])
    if t["lvl"] and not t.get("dist"):
        h += "<p class='note'>This tone is heard by loudness (level {}, set by learning: its tone swells and fades, like a car horn's).</p>".format(t["lvl"])
    h += ("<p class='note'>Leave <b>Faint alarm detection</b> off for ordinary alarms: a smoke alarm even around the corner is recognized by its pure tone. "
          "Switch it on for an alarm so faint, such as one in a far away room, that it is only a little louder than the room itself. "
          "A beep is then any sound near the pitch that is at least the given percentage of the room's <b>idle sound level</b> (see Listening on the main page), "
          "which the Pico keeps track of: the quietest the room has been so far. A room that is noisy most of the time, such as one with a furnace, therefore needs a louder beep than a quiet one.</p>")
    return h

def tone_save_new(q):
    # Saves the learned pattern under the name / type the user chose (and any edits to its numbers); returns an error message or None
    global learn_result
    if learn_result is None:
        return "Nothing has been learned yet"
    if len(tones) >= MAX_TONES:
        return "Too many learned tones (at most {})".format(MAX_TONES)
    d = dict(learn_result)
    d.update({"name": q.get("name", ""), "type": q.get("type", "other"), "on": True, "dist": "dist" in q})
    for k in TONE_NUMS:
        d[k] = q.get(k, d[k])
    try:
        tones.append(clean_tone(d))
    except ValueError as e:
        return str(e)
    save_tones()
    learn_result = None
    learn_cancel()
    return None

def tone_edit(q):
    try:
        i = int(q.get("i", -1))
        t = tones[i] if 0 <= i < len(tones) else None
    except ValueError:
        t = None
    if t is None:
        return "No such learned tone"
    d = dict(t)
    d.update({"name": q.get("name", t["name"]), "type": q.get("type", t["type"]), "on": "on" in q, "dist": "dist" in q})
    for k in TONE_NUMS:
        d[k] = q.get(k, t[k])
    try:
        tones[i] = clean_tone(d)
    except ValueError as e:
        return str(e)
    save_tones()
    return None

def tone_delete(q):
    try:
        i = int(q.get("i", -1))
    except ValueError:
        i = -1
    if 0 <= i < len(tones):
        del tones[i]
        save_tones()

def type_options(sel):
    return "".join("<option value='{}'{}>{}</option>".format(k, " selected" if k == sel else "", label)
                   for k, label, _ in TONE_TYPES)

def tones_card_html(cli, sel=0):
    h = PageOut(cli) + "<div class='card'><h3>Learned alarm tones</h3>"
    h += "<p><button type='button' onclick=\"location.href='/learn'\">Learn a new alarm tone</button></p>"
    if learn_state in ("running", "done"):
        h += "<p class='note'><a href='/learn'>{}</a></p>".format(
            "Learning in progress..." if learn_state == "running" else "A learned tone is waiting to be named")
    if learn_fn and learn_state != "running":
        h += "<p class='note'><a href='/learnreport.csv'>Download the analysis of the last learn run</a></p>"
    if not tones:
        h += "<p class='note'>None yet. Learned tones are matched in addition to the built-in smoke / CO detection.</p>"
    else:
        if not 0 <= sel < len(tones):
            sel = 0
        types = {k: label for k, label, _ in TONE_TYPES}
        h += "<div class='tonepick'><div class='pickhd'>&#9660; Choose a learned tone to view or edit ({} saved)</div>".format(len(tones))
        h += "<select id='tonesel' onchange=\"location.href='/?t='+this.value\">"
        for i, t in enumerate(tones):
            h += "<option value='{}'{}>{} - {}{}</option>".format(
                i, " selected" if i == sel else "", esc(t["name"]), types[t["type"]], "" if t["on"] else " (disabled)")
        h += "</select></div>"
        t = tones[sel]   # only the chosen tone's form is sent: keeps the page small however many tones there are
        h += "<div class='tone'><form class='ha' action='/toneedit' method='get'><input type='hidden' name='i' value='{}'>".format(sel)
        h += "<p class='note'>{}</p>".format(esc(describe_tone(t)))
        h += "<label>Name</label><input type='text' name='name' maxlength='32' value='{}'>".format(esc(t["name"]))
        h += "<label>Type of alert</label><select name='type'>{}</select>".format(type_options(t["type"]))
        tone_nums_html(t, h)
        h += "<label><input type='checkbox' name='on' value='1'{}> Enabled</label>".format(" checked" if t["on"] else "")
        h += "<p><input type='submit' value='Save'> <button type='submit' class='red' formaction='/tonedel' onclick=\"return confirm('Delete this learned tone?')\">Delete</button></p>"
        h += "</form></div>"
    h += "<h3 style='margin-top:18px'>Settings backup</h3>"
    h += "<p><button type='button' onclick=\"location.href='/settings.json'\">Download settings</button></p>"
    h += "<p><input type='file' id='sfile' accept='.json,application/json'> <button type='button' onclick='uploadSettings()'>Upload settings</button> <span id='smsg'></span></p>"
    h += "<p class='note'>The file holds the detection options, OLED options and learned tones (not the email settings). Uploading replaces the current ones.</p></div>"
    h.flush()

def send_learn_page(cli):
    now = mono()
    running = learn_state == "running"
    h = PageOut(cli) + "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Learn an alarm tone</title>"
    if learn_email_pending:
        h += "<meta http-equiv='refresh' content='3'>"   # never while listening: every page served is a pause in listening
    h += PAGE_CSS
    h += "</head><body><div class='hdr'><h1><a href='/'>&#127908; Learn an alarm tone</a></h1></div><div class='wrap'>"
    if running:
        # A static page: the countdown runs in the browser and nothing is requested from the Pico until the time is up, so
        # the Pico can give all its time to listening
        left = max(0, (learn_end - now) // 1000 + 1)
        h += ("<div class='alarm'><h2>Listening... <span id='cd'>" + str(left) + "</span> s left</h2>"
              "<p>Go to the alarm and make it sound; keep it sounding for several cycles, or for 10 seconds or more if it is a steady tone.</p></div>")
        h += "<div class='card'><p class='note'>Alarm detection and emails are paused while learning. This page does not refresh while the Pico listens (every page served would be a pause in listening); results load automatically after a 15-second processing wait. Press Finish now once you have heard enough cycles.</p>"
        h += "<p><button type='button' onclick=\"location.href='/learnfinish'\">Finish now</button> "
        h += "<button type='button' class='red' onclick=\"location.href='/learncancel'\">Cancel</button></p></div>"
        h += ("<script>var s=" + str(left) + ",e=document.getElementById('cd');"
              "setInterval(function(){s--;if(s>=0){e.innerText=s;}if(s==-1){"
              "document.body.innerHTML='<h2>Please wait - processing your alarm...</h2><p>Results will load automatically in 15 seconds.</p>';"
              "setTimeout(function(){location.href='/learn';},15000);}},1000);</script>")
    elif learn_state == "failed":
        h += "<div class='err'>{}</div>".format(esc(learn_msg))
        h += "<div class='card'><p><button type='button' onclick=\"location.href='/learnstart'\">Try again</button> "
        h += "<button type='button' onclick=\"location.href='/learncancel'\">Back</button></p></div>"
    elif learn_state == "done":
        d = learn_result
        h += "<div class='card'><h3>Heard this alarm</h3><p><b>{}</b></p>".format(esc(describe_tone(d)))
        if learn_msg:
            h += "<p class='note'>{}</p>".format(esc(learn_msg))
        h += "<form class='ha' action='/learnsave' method='get'>"
        h += "<label>Name for this alarm</label><input type='text' name='name' maxlength='32' placeholder='e.g. Basement gas detector'>"
        h += "<label>Type of alert</label><select name='type'>{}</select>".format(type_options("other"))
        tone_nums_html(d, h)
        h += "<p><input type='submit' value='Save this alarm'> "
        h += "<button type='button' onclick=\"location.href='/learnstart'\">Learn again</button> "
        h += "<button type='button' class='red' onclick=\"location.href='/learncancel'\">Discard</button></p></form></div>"
    else:
        # (several short pieces instead of one string of 1.6 KB)
        h += "<div class='card'><h3>How it works</h3><ol><li>Press <b>Start</b>. You then have {} seconds, so there is time to walk to the alarm.</li>".format(LEARN_S)
        h += "<li>Make the alarm sound (for a detector, hold its test button) and keep it sounding for several cycles.</li>"
        h += ("<li>The Pico ignores the silence before the alarm starts, and works out what it is: a repeating beep pattern, a single burst of beeps "
              "(such as one press of a CO alarm's test button - 3 or 4 beeps is enough), a steady tone (such as a water leak detector's), "
              "or a car horn pattern.</li>")
        h += "<li>Give the alarm a name and say what kind of alert it is. Learn each vehicle separately and name it, e.g. 'Honda car alarm'.</li></ol>"
        h += ("<p class='note'>Alarm detection and emails are paused while it listens. If you have heard enough, press Finish now to stop early. "
              "Low or buzzy sounds such as car horns may need Sensitivity set to High on the main page.</p>")
        h += "<p><button type='button' onclick=\"location.href='/learnstart'\">Start ({} s)</button></p></div>".format(LEARN_S)
    if learn_fn and not running:
        h += "<div class='card'><h3>Analysis of the last learn run</h3>"
        h += "<p>What the Pico heard, beep by beep, and how it read the pattern.</p>"
        h += "<p><button type='button' onclick=\"location.href='/learnreport.csv'\">Download analysis</button>"
        if email_cfg["enabled"]:
            h += " <button type='button' onclick=\"location.href='/learnemail'\">Email it to me</button>"
        h += "</p>"
        if learn_email_status:
            h += "<p class='note'>{}</p>".format(esc(learn_email_status))
        h += "</div>"
    h += "<p><a href='/'>&larr; Back to the main page</a></p></div></body></html>"
    h.flush()

def send_learn_report(cli):
    if not learn_fn:
        return http_reply(cli, "404 Not Found", "Nothing has been learned yet")
    send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: text/csv; charset=utf-8\r\n"
                  "Content-Disposition: attachment; filename=\"learn-analysis.csv\"\r\nConnection: close\r\n\r\n")
    for chunk in learn_report_chunks():
        feed_wdt()
        send_all(cli, chunk)

PAGE_CSS = (
    "<style>"
    "body{font-family:Segoe UI,Arial,sans-serif;background:#eef2f7;color:#1f2d3d;margin:0}"
    ".hdr{background:linear-gradient(90deg,#8e1b0e,#d84315);color:#fff;padding:14px 20px}"
    ".hdr h1{margin:0 0 4px;font-size:22px}"
    ".hdr h1 a{color:inherit;text-decoration:none}"
    ".pill{display:inline-block;padding:3px 10px;border-radius:12px;font-size:13px;margin:4px 6px 0 0;background:rgba(255,255,255,.22)}"
    ".ok{background:#2e7d32}.bad{background:#c62828}"
    ".wrap{max-width:900px;margin:0 auto;padding:6px 12px 24px}"
    ".sys-good{color:#2e7d32;font-weight:600}.sys-warn{color:#a65a00;font-weight:600}.sys-bad{color:#c62828;font-weight:600}"
    ".card{background:#fff;border-radius:10px;box-shadow:0 1px 4px rgba(0,0,0,.15);padding:14px 16px;margin:12px 0}"
    ".card h3{margin:0 0 10px;color:#8e1b0e}"
    ".tiles{display:flex;flex-wrap:wrap;gap:10px;margin:12px 0}"
    ".tile{flex:1;min-width:130px;border-radius:10px;padding:12px;color:#fff;text-align:center;box-shadow:0 1px 4px rgba(0,0,0,.2)}"
    ".tile b{display:block;font-size:28px}.tile span{font-size:13px;opacity:.9}"
    ".t1{background:#1976d2}.t2{background:#ef6c00}.t3{background:#00897b}.t4{background:#c62828}"
    ".alarm{background:#c62828;color:#fff;border-radius:10px;padding:12px 16px;margin:12px 0;animation:p 1s infinite alternate}"
    ".alarm h2{margin:0 0 4px}.alarm p{margin:0}"
    ".heard{background:#ef6c00;color:#fff;border-radius:10px;padding:12px 16px;margin:12px 0}"
    ".heard h2{margin:0 0 4px}.heard p{margin:4px 0}"
    ".fault{background:#ff8f00;color:#000;border:3px solid #e65100;border-radius:10px;padding:12px 16px;margin:12px 0;font-weight:700}"
    ".normal{background:#2e7d32;color:#fff;border-radius:10px;padding:10px 16px;margin:12px 0;font-weight:600}"
    "@keyframes p{from{background:#c62828}to{background:#ff5252}}"
    ".mailfail{color:#fff;border-radius:10px;padding:12px 16px;margin:12px 0;animation:mf 1s infinite alternate}"
    ".mailfail h2{margin:0 0 4px}.mailfail p{margin:4px 0}"
    "@keyframes mf{from{background:#c62828}to{background:#ef6c00}}"
    "table{border-collapse:collapse;width:100%}"
    "th{background:#8e1b0e;color:#fff;padding:6px 8px;text-align:left;font-weight:600}"
    "td{padding:6px 8px;border-bottom:1px solid #e0e6ee}"
    "tr:nth-child(even) td{background:#f5f8fc}"
    "tr.al td{background:#ffebee;color:#b71c1c;font-weight:600}"
    "button,input[type=submit]{background:#1976d2;color:#fff;border:0;border-radius:6px;padding:7px 14px;cursor:pointer}"
    "button.red{background:#c62828}"
    "input[type=number]{padding:6px;border:1px solid #9fb3c8;border-radius:6px;width:90px}"
    "details summary{display:inline-block;background:#1976d2;color:#fff;border-radius:6px;padding:7px 14px;cursor:pointer;margin-bottom:10px}"
    ".ha label{display:block;margin:8px 0 2px;font-weight:600}"
    ".ha input[type=text],.ha input[type=password],.ha select{padding:6px;border:1px solid #9fb3c8;border-radius:6px;width:100%;box-sizing:border-box}"
    ".err{background:#ffebee;color:#c62828;padding:8px 12px;border-radius:6px;margin:12px 0;font-weight:600}"
    ".note{color:#607d8b;font-size:13px}"
    ".tone{border-top:1px solid #e0e6ee;margin-top:10px;padding-top:6px}"
    ".tonepick{background:#fff3e0;border:2px solid #ef6c00;border-radius:8px;padding:7px 10px;margin:10px 0 4px}"
    ".pickhd{color:#bf360c;font-weight:700;font-size:13px;margin-bottom:4px}"
    ".tonepick select{display:block;width:100%;box-sizing:border-box;font-size:15px;font-weight:700;padding:6px;border:2px solid #ef6c00;border-radius:6px;background:#fff;color:#1f2d3d}"
    "</style>"
)

PAGE_JS = (
    "<script>"
    "var busy=false,t;"
    "function stamp(ms){var d=new Date(ms),p=function(n,w){return ('000'+n).slice(-w);};"
    "return p(d.getFullYear(),4)+p(d.getMonth()+1,2)+p(d.getDate(),2)+p(d.getHours(),2)+p(d.getMinutes(),2)+p(d.getSeconds(),2);}"
    "function upload(){var f=document.getElementById('fw').files[0];var m=document.getElementById('upmsg');"
    "if(!f){m.innerText='Choose an app.py, main.py, boot.py or JSON file first';return;}"
    "if(/\\.json$/i.test(f.name)&&!confirm('Replace '+f.name+' on the device and reboot?')){return;}"
    "busy=true;m.innerText='Uploading...';"
    "fetch('/upload?name='+encodeURIComponent(f.name)+'&mod='+stamp(f.lastModified),{method:'POST',body:f}).then(function(r){return r.text().then(function(x){m.innerText=x;"
    "if(r.ok){setTimeout(function(){location.href='/';},25000);}else{busy=false;}});})"
    ".catch(function(e){m.innerText='Upload failed: '+e;busy=false;});}"
    "function uploadSettings(){var f=document.getElementById('sfile').files[0];var m=document.getElementById('smsg');"
    "if(!f){m.innerText='Choose a settings file first';return;}"
    "if(!confirm('Replace the current detection options, OLED options and learned tones with this file?')){return;}"
    "busy=true;m.innerText='Uploading...';"
    "fetch('/settings',{method:'POST',body:f}).then(function(r){return r.text().then(function(x){m.innerText=x;busy=false;"
    "if(r.ok){setTimeout(function(){location.href='/';},1500);}});})"
    ".catch(function(e){m.innerText='Upload failed: '+e;busy=false;});}"
    "function busyMsg(){var b=document.getElementById('busybox');if(b){b.style.display='block';}t=setTimeout(tick,30000);}"
    "function probe(){var c=new AbortController(),x=setTimeout(function(){c.abort();},8000);"
    "fetch('/ping',{cache:'no-store',signal:c.signal}).then(function(r){clearTimeout(x);if(r.ok){location.href='/';}else{busyMsg();}})"
    ".catch(function(){clearTimeout(x);busyMsg();});}"
    "function tick(){var a=document.activeElement,o=document.getElementById('emailcfg'),p=document.getElementById('hacfg');"
    "if(!busy&&document.getElementById('auto').checked&&!(o&&o.open)&&!(p&&p.open)&&"
    "!(a&&(a.tagName=='SELECT'||(a.tagName=='INPUT'&&a.type!='checkbox')))){probe();}"
    "else{t=setTimeout(tick,30000);}}"
    "function showTone(){var s=document.getElementById('tonesel');if(!s){return;}var n=document.getElementsByClassName('tone');"
    "for(var i=0;i<n.length;i++){n[i].style.display=(n[i].id=='tone'+s.value)?'block':'none';}}"
    "window.addEventListener('pagehide',function(){try{if(window.noSy){sessionStorage.removeItem('sy');}else{sessionStorage.setItem('sy',window.pageYOffset);}}catch(e){}});"
    "window.onload=function(){t=setTimeout(tick,30000);"
    "try{var c=document.getElementById('auto');if(c){c.checked=localStorage.getItem('autoref')=='1';"
    "c.addEventListener('change',function(){localStorage.setItem('autoref',c.checked?'1':'0');});}}catch(e){}"
    "try{var y=sessionStorage.getItem('sy');if(y!==null){sessionStorage.removeItem('sy');window.scrollTo(0,parseInt(y,10)||0);}}catch(e){}};"
    "</script>"
)

PAGE_CHUNK = 300                 # the web page goes out in pieces of about this size (see PageOut)

def send_all(cli, data):
    global web_resp_started
    web_resp_started = True
    if isinstance(data, str):
        if len(data) > 512:
            # Encoding a 5 KB piece of the page (the style sheet, the script) needs a 5 KB block of heap, which a noisy room's
            # fragmented heap may not have; send long text in small slices instead.
            for i in range(0, len(data), 512):
                send_all(cli, data[i:i + 512])
            return
        data = data.encode('utf-8')
    mv = memoryview(data)
    while len(mv):
        n = cli.send(mv)
        if not n:
            break
        mv = mv[n:]

class PageOut:
    # Collects the HTML of the page and sends it to the browser every PAGE_CHUNK characters. "h += text" works as on a string, but no
    # piece of the page is ever bigger than a few hundred bytes: in a noisy room (lots of beeps heard, garbage collection put off) the
    # free heap is in small pieces - the debug log showed "MemoryError ... allocating 1585 bytes" with 84 KB free - and a page built
    # as strings of a few KB could not be finished. Call flush() at the end of a card.
    def __init__(self, cli):
        self.cli = cli
        self.s = ""
    def __add__(self, x):
        if len(x) > PAGE_CHUNK:
            self.flush()
            send_all(self.cli, x)
            return self
        s = self.s + x
        if len(s) >= PAGE_CHUNK:
            send_all(self.cli, s)
            s = ""
        self.s = s
        return self
    __iadd__ = __add__
    def flush(self):
        if self.s:
            send_all(self.cli, self.s)
            self.s = ""

def web_status_line():
    # The essentials in one short line (a few dozen bytes to build), so that even the busy page tells what is going on
    idle = idle_level()
    if not email_cfg["enabled"]:
        mail = "e-mail alerts are off"
    elif not email_can_send(email_cfg):
        mail = "e-mail setup incomplete"
    else:
        mail = "e-mail server " + ("NOT reachable" if mail_down() else "reachable" if mail_ok else "not tested yet")
    return "{} &middot; sound level {} &middot; room idle level {} &middot; {}".format(
        ("ALARM: " + esc(alarm_kind)) if alarm_active else "no alarm", int(shown_rms),
        "{:.1f}".format(idle) if idle is not None else "not known yet", mail)

def web_full_recent():
    # True when the full page went out less than WEB_FULL_GAP_S ago
    return web_full_ms is not None and time.ticks_diff(time.ticks_ms(), web_full_ms) < WEB_FULL_GAP_S * 1000

def web_hold_full():
    # True when the full page should be replaced by the short busy page: beeps that might be an alarm are being heard (the page would
    # stop the Pico listening for half a second) and a full page was sent a moment ago
    return WEB_BUSY_PAGE and pattern_in_progress() and web_full_recent()

def read_request(cli):
    # Reads a request without asking the heap for a big block: the debug log showed "MemoryError ... allocating 1501 bytes" (the old
    # recv(1500)) with 64 KB free in a loud room, every time a browser asked for the page. Only the request line matters for a GET
    # (the rest of its headers is read in small pieces and dropped, so that the connection closes cleanly); a POST (a form, the
    # firmware upload) needs its whole header in what is returned, as the handlers expect.
    try:
        first = cli.recv(512)
    except MemoryError:
        gc.collect()
        first = cli.recv(256)
    if not first:
        return first
    if first[:4] == b"POST":
        if b"\r\n\r\n" not in first and len(first) < WEB_READ_BYTES:
            try:
                first += cli.recv(WEB_READ_BYTES - len(first))
            except MemoryError:
                gc.collect()
                first += cli.recv(WEB_READ_BYTES - len(first))
        return first
    if b"\r\n\r\n" not in first:
        tail = first[-3:]
        try:
            for _ in range(8):
                more = cli.recv(256)
                if not more or b"\r\n\r\n" in tail + more:
                    break
                tail = more[-3:]
        except OSError:
            pass
    return first

def web_memory_ok():
    # Is there room for a block of the size the page is built from (the pieces it is sent in are a few hundred bytes, and a copy
    # of each is made to send it)? A busy room's heap can be too broken up even for that
    for _ in range(2):
        try:
            b = bytearray(640)
            return True
        except MemoryError:
            gc.collect()
    return False

def send_busy_page(cli, why, link):
    # A short, friendly page (about 1 KB, built in a few milliseconds) for a visitor who would otherwise be left waiting
    send_all(cli, "HTTP/1.0 503 Service Unavailable\r\nRetry-After: {}\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n".format(WEB_RETRY_S))
    send_all(cli, "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                  "<meta http-equiv='refresh' content='{}'><title>Red Alert Alarm Watcher - busy</title>"
                  "<style>body{{font-family:Segoe UI,Arial,sans-serif;background:#eef2f7;color:#1f2d3d;margin:0}}"
                  ".b{{max-width:520px;margin:40px auto;background:#fff;border-radius:10px;padding:18px 22px;"
                  "box-shadow:0 1px 4px rgba(0,0,0,.15)}}h2{{color:#8e1b0e;margin-top:0}}</style></head><body><div class='b'>".format(WEB_RETRY_S))
    send_all(cli, "<h2>&#128276; Red Alert Alarm Watcher is busy</h2><p>{}.</p>".format(why))
    send_all(cli, "<p><b>Right now:</b> {}</p>".format(web_status_line()))
    send_all(cli, "<p>Nothing is wrong: the Pico does one thing at a time, and listening for alarms comes first. "
                  "This page tries again by itself in {} seconds.</p>".format(WEB_RETRY_S))
    if link:
        send_all(cli, "<p><a href='{}'>Show the full page now</a></p>".format(link))
    send_all(cli, "</div></body></html>")

def web_busy_poll(why):
    # Called from the waiting loops of long jobs (the e-mail server test, the steps of an e-mail session): a browser that is waiting
    # for the page gets the short busy page at once instead of staring at a spinner until the job is done
    if srv is None:
        return
    try:
        cl, _ = srv.accept()
    except OSError:
        return
    try:
        cl.settimeout(0.3)
        try:
            cl.recv(256)   # the request is read (and ignored) first: closing a connection with unread data resets it
        except OSError:
            pass
        cl.settimeout(0.5)
        send_busy_page(cl, "It is " + why, "")
    except Exception:
        pass
    finally:
        try:
            cl.close()
        except Exception:
            pass

def send_alarm_detail(cli, t):
    try:
        utc = int(t)
    except ValueError:
        utc = 0
    txt = alarm_detail_text(utc)
    if not txt:
        return http_reply(cli, "404 Not Found", "No details were kept for this alarm")
    http_reply(cli, "200 OK", "Alarm heard {}\r\n\r\n{}".format(fmt_time(utc), txt.replace("\n", "\r\n")))

def send_alarm_log(cli):
    try:
        events = read_alarm_log()
    except MemoryError:
        events = None   # (opening the file needs a block of 1 KB, which a loud room's heap may not have: the rest of the page must still load)
    out = PageOut(cli) + "<div class='card'><h3>Alarm log ({} events, newest first)</h3>".format(len(events) if events is not None else "?")
    if not clock_synced:
        out += "<p class='note'>Clock not synced with NTP yet; times marked * are not real.</p>"
    if events is None:
        out += "<p class='note'>The alarm log could not be read just now: memory is tight while a lot of sound is being analysed. Nothing is lost - refresh in a moment.</p>"
    elif events:
        out += "<table><tr><th>Alarm heard</th><th>Type</th><th>Tone (Hz)</th><th>Sounded for</th><th>Details</th></tr>"
        try:
            keys = alarm_detail_keys()
        except MemoryError:
            keys = set()
        last = len(events) - 1
        for i in range(last, -1, -1):
            start, kind, freq, dur = events[i]
            row_cls = ""
            if dur is not None:
                dur_txt = fmt_duration(dur)
            elif i == last and alarm_active:
                row_cls = " class='al'"
                dur_txt = "SOUNDING ({} so far)".format(fmt_duration((mono() - alarm_start_mono) // 1000))
            else:
                dur_txt = "unknown (reboot/power loss)"
            out += "<tr{}><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td></tr>".format(
                row_cls, fmt_time(start), esc(kind), freq, dur_txt,
                "<a href='/alarmdetail?t={}'>how it was heard</a>".format(start) if start in keys else "")
        out += "</table>"
    else:
        out += "<p>No alarms logged.</p>"
    out += "<p><button type='button' class='red' onclick=\"if (confirm('Clear the alarm log?')) { location.href = '/clearlog'; }\">Clear alarm log</button></p></div>"
    out.flush()

def send_page(cli, error_msg="", sel_tone=0):
    now = mono()
    h = "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Red Alert Alarm Watcher</title>"
    send_all(cli, h)
    send_all(cli, PAGE_CSS)
    send_all(cli, PAGE_JS)
    h = PageOut(cli) + "</head><body>"
    h += "<div class='hdr'><h1><a href='/' onclick='window.noSy=1'>&#128276; Red Alert Alarm Watcher</a></h1>"
    if wifi_ok():
        h += "<span class='pill ok'>WiFi: {} &middot; {}</span>".format(esc(last_ssid or ""), wlan.ifconfig()[0])
    if device_cfg["location"]:
        h += "<span class='pill'>&#128205; {}</span>".format(esc(device_cfg["location"]))
    h += "<span class='pill'>{}</span></div><div class='wrap'>".format(fmt_time(time.time()) if clock_synced else "clock not synced")
    h += "<p class='note'><label><input type='checkbox' id='auto'> Auto-refresh every 30 seconds</label></p>"
    h += ("<div id='busybox' class='err' style='display:none'>&#9203; The Red Alert Alarm Watcher is busy (listening for sounds, or sending an e-mail) and did not answer "
          "just now. Nothing is wrong. This page stays as it is and tries again in 30 seconds.</div>")
    if error_msg:
        h += "<div class='err'>{}</div>".format(error_msg)
    h += email_setup_warning_html()
    if email_error:
        h += "<div class='err'>&#9993; Email failure: {}</div>".format(esc(email_error))
    if mail_down():
        h += ("<div class='mailfail'><h2>&#9993; EMAIL SERVER NOT REACHABLE</h2><p>{} has not answered for {} ({}). "
              "Alarm e-mails cannot be sent until it does.</p>").format(
            esc(email_cfg["host"]), fmt_duration((now - mail_down_ms) // 1000), esc(mail_err))
        h += "<p>It is tested again every {} minutes. If it stays unreachable the Pico restarts itself after {} to restore its network connection.</p></div>".format(
            EMAIL_CHECK_FAIL_S // 60, fmt_duration(mail_reboot_wait_s()))
    if mic_fault:
        h += ("<div class='fault'>&#127908; NO MICROPHONE SIGNAL - the alarm listener is deaf. "
              "Check the MAX9814 wiring (OUT to GP26, VDD to 3V3, GND).</div>")
    if alarm_active:
        h += "<div class='alarm'><h2>&#128680; {} HEARD!</h2><p>Tone {} Hz &middot; sounding for {} &middot; first heard {}</p></div>".format(
            esc(alarm_kind.upper()), int(alarm_freq), fmt_duration((now - alarm_start_mono) // 1000),
            fmt_time(alarm_start_utc))
    elif latch_visible():
        left = latch_left_s()
        h += "<div class='heard'><h2>&#9888; ALARM WAS HEARD: {}</h2><p>First heard {} &middot; sounded for {} &middot; tone {} Hz</p>".format(
            esc(latch["kind"].upper()), fmt_time(latch["utc"]), fmt_duration(latch["dur"]), latch["freq"])
        h += "<p>{} <button type='button' onclick=\"location.href='/dismiss'\">Dismiss</button></p></div>".format(
            "Stays until dismissed." if not latch["until"] else
            "Clears automatically in {}.".format(fmt_duration(left)) if left is not None else "Clears automatically once the clock is synced.")
    if not alarm_active:
        h += "<div class='normal'>&#10004; Listening - no alarm sound is being heard now</div>"
    h += "<div class='tiles'>"
    h += "<div class='tile t1'><b>{}</b><span>Sound level</span></div>".format(int(shown_rms))
    h += "<div class='tile t2'><b>{}</b><span>Loudest tone (Hz)</span></div>".format(int(shown_freq) if shown_tone else "&ndash;")
    h += "<div class='tile t3'><b>{}%</b><span>Tone strength</span></div>".format(int(shown_frac * 100))
    h += "<div class='tile {}'><b>{}</b><span>Alarms since power-on</span></div>".format("t4" if alarm_count else "t1", alarm_count)
    h += "</div>"
    h += "<div class='card'><h3>Listening</h3><table>"
    rows = [
        ("Candidate pattern", esc(det.cand) if det.cand else "none"),
        ("Beeps heard in the last 20 s", det.beeps_recent(now)),
        ("Tone needed to count as a beep", "{}% of the sound energy in one pure tone, level above {}".format(
            int(tone_threshold() * 100), tone_floor_text())),
        ("Microphone", "{} - DC level {} of 4095".format(esc(mic.method), mic.mean)),
        ("Analysis", "{} frames/s, listening {}% of the time, {} lost frames".format(fps, listen_pct, mic.lost_frames)),
        ("Longest pauses in listening (ms)", stall_text()),
    ]
    for k, v in rows:
        h += "<tr><td>{}</td><td>{}</td></tr>".format(k, v)
    h += "<tr><td>Idle sound level of this room</td><td>"
    h += idle_text()
    h += " <a href='/idlereset' onclick=\"return confirm('Forget the quietest level heard and measure it again?')\">reset</a>"
    h += "</td></tr></table>"
    segs = det.segs[-8:]
    if segs:
        h += "<p class='note'>Latest beeps (newest first)</p><table><tr><th>Heard</th><th>Length (ms)</th><th>Tone (Hz)</th><th>Level</th><th>Tone strength</th></tr>"
        for s in reversed(segs):
            h += "<tr><td>{} s ago</td><td>{}</td><td>{}</td><td>{}</td><td>{}%</td></tr>".format(
                (now - s[1]) // 1000, s[1] - s[0], int(s[2]), int(s[3]), int(s[4] * 100))
        h += "</table>"
    h += "</div>"
    h.flush()
    send_alarm_log(cli)
    h = PageOut(cli) + "<div class='card'><h3>Alarm detection</h3><form action='/detect' method='get' onchange='this.submit()'>"
    h += "<p>Sensitivity: <select name='sens'>"
    for i, label, _ in SENS_OPTIONS:
        h += "<option value='{}'{}>{}</option>".format(i, " selected" if i == detect_cfg["sens"] else "", label)
    h += "</select></p><p>Confirm smoke / CO alarms after <select name='cycles'>"
    for n in CYCLES_OPTIONS:
        h += "<option value='{}'{}>{}</option>".format(n, " selected" if n == detect_cfg["cycles"] else "", n)
    h += "</select> complete beep cycles</p><p>Alarm for a steady tone lasting <select name='cont'>"
    for secs, label in CONT_OPTIONS:
        h += "<option value='{}'{}>{}</option>".format(secs, " selected" if secs == detect_cfg["cont_s"] else "", label)
    h += "</select></p>"
    h += "<p>Keep the &quot;alarm was heard&quot; notice for <select name='latch'>"
    for secs, label in LATCH_OPTIONS:
        h += "<option value='{}'{}>{}</option>".format(secs, " selected" if secs == detect_cfg["latch_s"] else "", label)
    h += "</select> after the sound stops</p>"
    h += "<p><label><input type='checkbox' name='other' value='1'{}> Also alarm on other regular beeping (gas detectors, etc.)</label></p></form>".format(
        " checked" if detect_cfg["other"] else "")
    h += ("<p class='note'>Sensitivity decides how pure a tone has to be ({}% / {}% / {}% of the sound in one tone) and, in a noisy room, how far above the room's idle sound level it has to be ({} / {} / {} times that level).</p>".format(
        int(SENS_OPTIONS[0][2] * 100 + 0.5), int(SENS_OPTIONS[1][2] * 100 + 0.5), int(SENS_OPTIONS[2][2] * 100 + 0.5),
        IDLE_FLOOR_FACTORS[0], IDLE_FLOOR_FACTORS[1], IDLE_FLOOR_FACTORS[2]))
    h += ("<p class='note'>Smoke alarms: 3 long beeps, pause, repeat. CO alarms: 4 short beeps, pause, repeat. Press the test button on a detector to try it. "
          "A steady tone (kettle, appliance beeper) can trigger the continuous-tone alarm; turn it off or lengthen it if that happens.</p>")
    h += "<p><button type='button' class='red' onclick=\"if (confirm('Start a simulated alarm? It sends the alarm email (with a sound clip) and, {} seconds later, the alarm-stopped email.')) {{ location.href = '/simulate'; }}\">Simulate alarm</button></p></div>".format(CLEAR_S)
    h.flush()
    tones_card_html(cli, sel_tone)
    h = PageOut(cli)
    if clip_raw is not None and clip_len:
        h += "<div class='card'><h3>Sound clip</h3>"
        h += "<p><a href='/clip.wav' target='_blank'>Play / download last clip ({} s, recorded {})</a></p>".format(
            clip_len // clip_rate, fmt_time(clip_utc))
        h += "<p class='note'>Last clip: {}. A clip is recorded and attached to each alarm email.</p></div>".format(esc(clip_info))
    elif clip_raw is None:
        h += "<div class='err'>Sound clips are off: {}. Alarm emails go without a sound clip.</div>".format(esc(clip_off_why or "the clip buffer is not available"))
    h += "<div class='card'><h3>Device</h3>"
    h += "<form action='/location' method='get'><p>Location (optional): <input type='text' name='loc' maxlength='{}' placeholder='e.g. Basement' value='{}'> ".format(
        LOCATION_MAX, esc(device_cfg["location"]))
    h += "<input type='submit' value='Save'></p><p class='note'>Used in Home Assistant and e-mail messages to tell which Red Alert Alarm Watcher heard the alarm.</p></form>"
    h += "<form action='/oled' method='get' onchange='this.submit()'>"
    h += "<p><label><input type='checkbox' name='flip' value='1'{}> Flip OLED display (read upside down)</label></p>".format(
        " checked" if oled_cfg["flip"] else "")
    h += "<p>OLED view: <select name='view'><option value='detail'{}>Detailed</option><option value='summary'{}>Summary (IP, status, large text)</option></select></p>".format(
        "" if oled_cfg["summary"] else " selected", " selected" if oled_cfg["summary"] else "")
    h += "</form>"
    h += "<p><button type='button' class='red' onclick=\"if (confirm('Reboot the device?')) { location.href = '/reboot'; }\">Reboot device</button></p></div>"
    h.flush()
    email_card_html(cli)
    ha_card_html(cli)
    system_card_html(cli)
    send_all(cli, "<div class='card'><h3>Firmware / JSON file upload</h3>")
    send_all(cli, fw_info_html())
    send_all(cli, "<input type='file' id='fw' accept='.py,.json,application/json'> "
                  "<button type='button' onclick='upload()'>Upload &amp; reboot</button> "
                  "<span id='upmsg'></span>"
                  "<div class='note'>The file replaces the file of the same name on the Pico: <b>app.py</b> is the program, <b>main.py</b> the small loader, and <b>boot.py</b> the initialization. JSON files (16 KB maximum) must have valid JSON and the exact configuration file name. Their contents are not checked against the configuration format. The previous JSON file is kept as a .bak file, which may contain passwords. The device reboots after upload.</div></div>")
    debug_card_html(cli)
    send_all(cli, "</div></body></html>")

def send_debug_text(cli):
    send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\nConnection: close\r\n\r\n")
    st = system_stats()
    head = ["Red Alert Alarm Watcher debug log - {} bytes, recording {}".format(dbg_size(), "ON" if debug_cfg["on"] else "OFF"),
            "Now: {}  uptime {} s  last restart: {}".format(fmt_time(time.time()) if clock_synced else "clock not synced",
                                                           st["uptime_s"], last_restart),
            "Settings: sensitivity {}, cycles {}, continuous {} s, other beeps {}, learned tones {}".format(
                detect_cfg["sens"], detect_cfg["cycles"], detect_cfg["cont_s"], detect_cfg["other"], len(tones)),
            "Memory: free {} bytes, TLS block {} bytes; frames/s {}, listening {}%".format(
                gc.mem_free(), _tls_size(), fps, listen_pct),
            "Slowest parts of the main loop (ms): " + stall_text(),
            "First number on each line below = uptime in seconds", ""]
    for line in head:
        send_all(cli, line + "\r\n")
    for piece in dbg_pieces(300):   # small pieces: a bigger one needs a block of heap the busy heap may not have
        feed_wdt()
        send_all(cli, piece)

def send_heap_map(cli, name):
    # name: "now" (a map of the heap as it is at this moment) or the end of a saved file name, e.g. "alarm_after"
    if name == "now":
        path = "heap_now.txt"
        try:
            heap_map_save(path, "heap map: now (after a garbage collection)", True)
        except Exception as e:
            return http_reply(cli, "500 Error", "Could not capture the heap map: {}".format(e))
    else:
        path = "heap_{}.txt".format(name)
        if path not in heap_files():
            return http_reply(cli, "404 Not Found", "No such heap map")
    send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\nConnection: close\r\n\r\n")
    with open(path, "rb") as f:
        while True:
            b = f.read(1024)
            if not b:
                break
            feed_wdt()
            send_all(cli, b)

def debug_card_html(cli):
    on = debug_cfg["on"]
    h = PageOut(cli) + "<div class='card'><h3>Debug log <span class='pill " + ("ok'>RECORDING" if on else "bad'>OFF") + "</span></h3>"
    h += ("<p><label><input type='checkbox' id='dbgon'" + (" checked" if on else "") + " onchange='dbgSet(this.checked)'> "
          "Record debug events (beeps, pattern decisions, alarms, e-mail, Home Assistant, pauses in listening, restarts)</label></p>")
    h += ("<p><button type='button' onclick='dbgShow()'>Show / refresh log</button> "
          "<button type='button' onclick='dbgClear()'>Clear log</button> "
          "<a href='/debug.txt' download='alarm-debug.txt'>Download</a> <span id='dbgmsg' class='note'></span></p>")
    h += "<textarea id='dbgtxt' rows='18' readonly style='width:100%;box-sizing:border-box;font-family:monospace;font-size:12px'></textarea>"
    h += ("<p class='note'>" + str(dbg_size()) + " bytes of log are stored now (the newest " + str(DEBUG_MAX_BYTES // 1000) +
          " KB are kept, and they are saved to flash every " + str(DEBUG_SAVE_S) + " seconds so they survive a restart). "
          "Press Show / refresh log, select all the text, copy it and paste it into the chat. Switch recording off when you are done.</p>")
    names = [n[5:-4] for n in heap_files() if n != "heap_now.txt"]
    h += ("<p><label><input type='checkbox' id='dbgheap'" + (" checked" if debug_cfg["heap"] else "") + " onchange='dbgHeap(this.checked)'> "
          "Heap maps (memory profiling - leave this off normally: it uses nearly all free memory for a moment and slows the e-mails)</label></p>")
    h += ("<p class='note'><b>Heap maps</b>: while this is on, a map of the memory is saved before, right after and 20 s after "
          "every alarm / stopped / repeat e-mail, with a summary line in the log. <a href='/heapmap.txt?f=now' target='_blank'>Map of the heap now</a>")
    for n in names:
        h += " &middot; <a href='/heapmap.txt?f=" + n + "' target='_blank'>" + n + "</a>"
    if names:
        h += " &middot; <a href='#' onclick=\"fetch('/heapclear').then(function(){location.reload();});return false;\">delete these files</a>"
    h += "</p>"
    h += ("<script>"
          "function dbgShow(){var a=document.getElementById('dbgtxt');fetch('/debug.txt').then(function(r){return r.text();})"
          ".then(function(x){a.value=x;a.scrollTop=a.scrollHeight;});}"
          "function dbgClear(){if(!confirm('Clear the debug log?')){return;}"
          "fetch('/dbgclear').then(function(){dbgShow();});}"
          "function dbgHeap(c){fetch('/dbgheap?on='+(c?1:0));}"
          "function dbgSet(c){var m=document.getElementById('dbgmsg');fetch('/dbg?on='+(c?1:0)).then(function(){"
          "m.innerText=c?'Recording now':'Recording stopped';});}"
          "</script></div>")
    h.flush()

def handle_client(cli):
    global ha_last_ms, web_last_req, web_full_ms, web_resp_started
    web_resp_started = False
    head_sent = False   # the status line of the full page has gone out (but nothing of the page itself yet)
    html_page = False   # the reply is an HTML page (see WEB_TRAILER)
    try:
        cli.settimeout(0.5)   # a browser often opens a spare connection and sends nothing on it; do not sit deaf for 2 s waiting for one
        try:
            req = read_request(cli)
        except OSError as e:
            if e.args and e.args[0] == errno.ETIMEDOUT:
                dbg("idle connection dropped (nothing was sent)")
                return
            raise
        cli.settimeout(2)  # never block the main loop on a stalled client
        if not req:
            return
        if debug_cfg["on"]:
            web_last_req = req.split(b"\r\n", 1)[0][:48].decode()   # shown in the debug log when the request is slow
        net_mark()   # a request from the network was received
        if req.startswith(b"POST /upload"):
            handle_upload(cli, req)
            return
        if req.startswith(b"POST /emailset"):
            handle_email_save(cli, req, False)
            return
        if req.startswith(b"POST /emailtest"):
            handle_email_save(cli, req, True)
            return
        if req.startswith(b"POST /haset"):
            handle_ha_save(cli, req)
            return
        if req.startswith(b"POST /settings"):
            handle_settings_upload(cli, req)
            return
        parts = req.decode().split("\n")[0].split(" ")
        path = parts[1] if len(parts) >= 2 else "/"
        route = path.split("?", 1)[0]

        if route == "/idlereset":
            idle_reset()
            redirect(cli)
            return

        if route == "/ping":   # what an open page asks before it reloads itself: a few bytes, so it costs the Pico next to nothing
            if web_hold_full():
                http_reply(cli, "503 Busy", "busy")
            else:
                http_reply(cli, "200 OK", "ok")
            return

        if route == "/debug.txt":
            send_debug_text(cli)
            return

        if route == "/heapmap.txt":
            send_heap_map(cli, query(path).get("f", "now"))
            return

        if route == "/heapclear":
            for n in heap_files():
                try:
                    os.remove(n)
                except OSError:
                    pass
            http_reply(cli, "200 OK", "heap maps deleted")
            return

        if route == "/dbgheap":
            debug_cfg["heap"] = query(path).get("on") == "1"
            save_json(DEBUG_FILE, debug_cfg, "debug setting")
            http_reply(cli, "200 OK", "ok")
            return

        if route == "/dbg":
            debug_cfg["on"] = query(path).get("on") == "1"
            save_json(DEBUG_FILE, debug_cfg, "debug setting")
            dbg("debug log switched {}", "on" if debug_cfg["on"] else "off")
            dbg_save(True)
            http_reply(cli, "200 OK", "ok")
            return

        if route == "/dbgclear":
            dbg_clear()
            http_reply(cli, "200 OK", "cleared")
            return

        if route == "/learn":
            if not web_memory_ok():   # (right after the analysis the heap is at its most broken up)
                cli.send(WEB_EMERGENCY_HEAD)
                cli.send(WEB_EMERGENCY_BODY)
                return
            cli.send(b"HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n")
            head_sent = True
            html_page = True
            send_learn_page(cli)
            return

        if route == "/learnstart":
            learn_start()
            redirect(cli, "/learn")
            return

        if route == "/learncancel":
            learn_cancel()
            redirect(cli)
            return

        if route == "/learnfinish":
            if learn_state == "running":
                send_all(cli, b"HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n")
                send_all(cli, b"<html><head><meta http-equiv='refresh' content='15;url=/learn'></head>"
                              b"<body><h2>Please wait - processing your alarm...</h2>"
                              b"<p>Results will load automatically in 15 seconds.</p></body></html>")
                cli.close()   # let the browser display the message before analysis blocks the main loop
                learn_finish()
                return
            redirect(cli, "/learn")
            return

        if route == "/learnreport.csv":
            send_learn_report(cli)
            return

        if route == "/learnemail":
            learn_email_request()
            redirect(cli, "/learn")
            return

        if route == "/learnsave":
            err = tone_save_new(query(path))
            if err:
                return http_reply(cli, "400 Bad Request", err + " - go back and fix it.")
            redirect(cli, "/?t={}".format(len(tones) - 1))   # show the new tone in the list
            return

        if route == "/toneedit":
            q = query(path)
            err = tone_edit(q)
            if err:
                return http_reply(cli, "400 Bad Request", err + " - nothing changed. Go back and fix it.")
            redirect(cli, "/?t={}".format(int(q["i"])))   # stay on the tone that was edited
            return

        if route == "/tonedel":
            tone_delete(query(path))
            redirect(cli)
            return

        if route == "/settings.json":
            send_settings(cli)
            return

        if path.startswith("/detect"):
            apply_detect(query(path))
            redirect(cli)
            return

        if route == "/alarmdetail":
            send_alarm_detail(cli, query(path).get("t", ""))
            return

        if path == "/clearlog":
            clear_alarm_log()
            redirect(cli)
            return

        if path == "/dismiss":
            clear_latch()
            redirect(cli)
            return

        if path == "/simulate":
            if not alarm_active:
                t = mono()
                det.simulate(t)
                set_alarm(True, det.kind, det.freq, t, det.tag)
            redirect(cli)
            return

        if path == "/clip.wav":
            send_clip_wav(cli)
            return

        if path.startswith("/location"):
            device_cfg["location"] = clean_location(query(path).get("loc", ""))
            save_json(DEVICE_FILE, device_cfg, "device location")
            ha_last_ms = None   # push the new location to Home Assistant on the next loop pass
            redirect(cli)
            return

        if path.startswith("/oled"):
            q = query(path)
            oled_cfg["flip"] = "flip" in q
            oled_cfg["summary"] = q.get("view") == "summary"
            save_json(OLED_FILE, oled_cfg, "display settings")
            display.set_flip(oled_cfg["flip"])
            display.clear()
            render_oled(True)
            redirect(cli)
            return

        if path == "/reboot":
            send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n"
                          "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                          "<script>setTimeout(function(){location.href='/';},20000);</script></head>"
                          "<body style='font-family:Arial,sans-serif'><h2>Rebooting...</h2>"
                          "<p>This page will reload in about 20 seconds.</p></body></html>")
            cli.close()
            time.sleep_ms(500)
            note_reboot("Reboot link on the web page")
            machine.reset()

        if path == "/api/status":
            payload = json.dumps({
                "alarm": alarm_active,
                "alarm_type": alarm_kind if alarm_active else None,
                "alarm_freq_hz": int(alarm_freq) if alarm_active else None,
                "alarm_since_utc": alarm_start_utc if alarm_active else None,
                "last_alarm_utc": last_alarm_utc,
                "alarms_since_boot": alarm_count,
                "alarm_notice": latch_visible(),
                "sound_level": int(shown_rms),
                "tone_hz": int(shown_freq) if shown_tone else None,
                "tone_strength_pct": int(shown_frac * 100),
                "mic_fault": mic_fault,
                "uptime_s": mono() // 1000,
                "ssid": last_ssid,
                "system": system_stats(),
            })
            cli.send(b"HTTP/1.0 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n")
            cli.send(payload.encode('utf-8'))
        else:
            if route not in ("/", "/index.html"):
                # e.g. the browser's /favicon.ico request: answering it with the whole page would keep the Pico from listening for ~0.4 s
                http_reply(cli, "404 Not Found", "Not found")
                return
            if web_hold_full() and query(path).get("full") != "1":
                send_busy_page(cli, "Learning an alarm tone (alarm detection is paused meanwhile)" if learn_state == "running" else
                               "Listening closely to sounds that might be an alarm. The full page is only built every {} seconds while this goes on, "
                               "so that no beep is missed".format(WEB_FULL_GAP_S), "/?full=1")
                return
            if not web_memory_ok():
                cli.send(WEB_EMERGENCY_HEAD)
                cli.send(WEB_EMERGENCY_BODY)
                dbg("web page not built: no free block of 640 bytes (free memory {})", gc.mem_free())
                return
            web_full_ms = time.ticks_ms()
            cli.send(b"HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n")
            head_sent = True
            html_page = True
            try:
                sel = int(query(path).get("t", "0"))
            except ValueError:
                sel = 0
            send_page(cli, "", sel)
    except Exception as e:
        print("Web request failed:", e)
        dbg("web request failed: {!r} (free memory {})", e, gc.mem_free())
        if isinstance(e, MemoryError):
            gc.collect()   # the half-built page is garbage now: give its memory back so the next request has room
        if not web_resp_started:   # none of the page was sent yet: the browser must not be left without an answer
            try:
                if not head_sent:
                    cli.send(WEB_EMERGENCY_HEAD)
                cli.send(WEB_EMERGENCY_BODY)
            except Exception:
                pass
        elif html_page:   # part of the page is with the browser already: finish it, so that it does not stay blank
            try:
                cli.send(WEB_TRAILER)
            except Exception:
                pass
    finally:
        try:
            cli.close()
        except:
            pass

# OLED screens --------------------------------------------------------------
oled_t = time.ticks_ms()

def level_bar(rms, maxn=12):
    return "#" * int(meter_fraction(rms) * maxn + 0.5)

def email_short():
    if not email_cfg["enabled"]:
        return "Mail: OFF"
    if not email_can_send(email_cfg):
        return "Mail: SETUP"
    if mail_down():
        return "Mail: NO SERVER"
    if email_error:
        return "Mail: FAIL"
    return "Mail: OK" if email_status.startswith("OK") else "Mail: ready"

def render_oled(force=False):
    # Draws the current state on the display (detailed or summary view on the OLED); at most twice a second
    global oled_t, oled_force
    now = time.ticks_ms()
    if not force and not oled_force and time.ticks_diff(now, oled_t) < 500:
        return
    oled_t = now
    oled_force = False
    cols = display.cols
    learning = learn_state == "running"
    if learning:
        status = "LEARNING {}s".format(max(0, (learn_end - mono()) // 1000 + 1))
    elif alarm_active:
        status = "!" + (SHORT_NAMES.get(alarm_kind) or alarm_kind.upper())[:14] + "!"
    elif mic_fault:
        status = "NO MIC SIGNAL"
    elif latch_visible():
        status = "ALARM WAS HEARD"
    else:
        status = "Listening"
    display.invert((alarm_active and not learning) or (mail_down() and (mono() // 1000) % 2 == 0))   # an unreachable e-mail server flashes the display
    update_wifi_display(False)
    display.write_line(1, pad(status, cols), False)
    if oled_cfg["summary"]:
        if learning:
            display.draw_big("LEARN", 2)
        elif alarm_active:
            display.draw_big(alarm_tag.split(" ")[0], 2)
        elif latch_visible():
            display.draw_big("HEARD", 2)
        else:
            display.draw_big("OK" if not mic_fault else "MIC?", 2)
        display.flush()
        return
    display.write_line(2, pad("Lvl:" + level_bar(shown_rms), cols), False)
    display.write_line(3, pad("Tone:{}Hz".format(int(shown_freq)) if shown_tone else "Tone: none", cols), False)
    display.write_line(4, pad("Str:{}% Beep:{}".format(int(shown_frac * 100), (learn_det if learning else det).beeps_recent(mono())), cols), False)
    if last_alarm_utc:
        t = local_time(last_alarm_utc)
        display.write_line(5, pad("Last:{:02d}-{:02d} {:02d}:{:02d}".format(t[1], t[2], t[3], t[4]), cols), False)
    else:
        display.write_line(5, pad("Last: none", cols), False)
    display.write_line(6, pad(email_short(), cols), False)
    if clock_synced:
        t = local_time(time.time())
        display.write_line(7, pad("{:02d}:{:02d}:{:02d}".format(t[3], t[4], t[5]), cols), False)
    else:
        up = mono() // 1000
        display.write_line(7, pad("Up {}d{:02d}h{:02d}m".format(up // 86400, up % 86400 // 3600, up % 3600 // 60), cols), False)
    display.flush()

# WiFi setup mode (button held at startup) -----------------------------------
def setup_button_held():
    # True when the button is down at startup and stays down for SETUP_HOLD_MS
    if button.value() != 0:
        return False
    display.write_line(0, pad("Keep holding", display.cols), False)
    display.write_line(1, pad("for WiFi setup", display.cols))
    start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start) < SETUP_HOLD_MS:
        feed_wdt()
        if button.value() != 0:
            return False
        time.sleep_ms(20)
    return True

def setup_flag_set():
    # True once (and clears the flag) when a long press asked for setup mode on this boot
    if not file_exists(SETUP_FLAG_FILE):
        return False
    try:
        os.remove(SETUP_FLAG_FILE)
    except OSError:
        pass
    return True

btn_down_ms = None
btn_armed = False  # becomes True once the button has been seen released (ignores a button still held from power-up)
btn_hint = False

def button_message(line1, line2):
    # Full-screen message that stays visible while the Pico restarts
    try:
        display.clear()
        display.write_line(0, pad(line1, display.cols), False)
        display.write_line(2, pad(line2, display.cols))
    except Exception:
        pass
    time.sleep_ms(600)

def check_button():
    # Tap = reboot; hold SETUP_PRESS_MS = reboot into setup mode
    global btn_down_ms, btn_armed, btn_hint
    now = time.ticks_ms()
    if button.value() != 0:
        btn_armed = True
        if btn_down_ms is not None:
            held = time.ticks_diff(now, btn_down_ms)
            btn_down_ms = None
            btn_hint = False
            if held >= 50:  # ignore contact bounce
                print("Button tap - rebooting")
                note_reboot("button tap")
                button_message("Button press", "Rebooting...")
                machine.reset()
        return
    if not btn_armed:
        return
    if btn_down_ms is None:
        btn_down_ms = now
        return
    held = time.ticks_diff(now, btn_down_ms)
    if held >= SETUP_PRESS_MS:
        try:
            with open(SETUP_FLAG_FILE, "w") as f:
                f.write("1")
        except OSError as e:
            print("Could not write setup flag:", e)
        button_message("Button held", "Entering setup...")
        note_reboot("button held (setup mode)")
        machine.reset()
    elif held >= 1000 and not btn_hint:
        btn_hint = True
        display.write_line(0, pad("Keep holding", display.cols), False)
        display.write_line(1, pad("for WiFi setup", display.cols))

def setup_page(nets, note=""):
    # nets: [(ssid, rssi, secured)] strongest first
    rows = "".join(
        "<button type='button' class='net' data-s='{}' data-o='{}' onclick='pick(this)'><span>{}</span><small>{}{} dBm</small></button>".format(
            esc(n), "" if sec else "1", esc(n), "&#128274; " if sec else "open &middot; ", rssi) for n, rssi, sec in nets)
    if not rows:
        rows = "<p>No networks found - type the name below.</p>"
    slots = wifi_network_slots(wifi_cfg)
    labels = ("Primary", "Secondary 1", "Secondary 2", "Secondary 3")
    saved = " &middot; ".join(
        "{}: <b>{}</b>".format(labels[i], esc(item["ssid"]))
        for i, item in enumerate(slots) if item["ssid"])
    fields = ""
    for i, label in enumerate(labels):
        item = slots[i]
        fields += (
            "<fieldset><legend>{}</legend>"
            "<label>Network name (SSID)</label><input id='ssid{}' name='ssid{}' maxlength='32' value='{}'{} autocapitalize='none' autocomplete='off'>"
            "<label>Password</label><input id='pw{}' name='pw{}' type='password' maxlength='63' placeholder='Leave blank to keep the saved password' autocapitalize='none' autocomplete='off'>"
            "<label><input id='clear{}' name='clear{}' type='checkbox' style='width:auto'> Clear saved password</label></fieldset>"
        ).format(label, i, i, esc(item["ssid"]), " required" if i == 0 else "", i, i, i, i)
    return (
        "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Red Alert Alarm Watcher - WiFi setup</title><style>body{font-family:sans-serif;max-width:420px;margin:1em auto;padding:0 1em}"
        "input:not([type=checkbox]){width:100%;box-sizing:border-box;padding:.6em;margin:.3em 0 1em;font-size:1em}"
        "fieldset{margin:1em 0;padding:.7em;border:1px solid #ccc;border-radius:6px}legend{font-weight:bold}"
        "button{padding:.7em 1.2em;font-size:1em}.n{color:#a00}"
        ".net{display:flex;justify-content:space-between;align-items:center;width:100%;margin:0 0 .4em;text-align:left;background:#f2f2f2;border:1px solid #ccc;border-radius:6px}"
        ".net.sel{background:#cfe8ff;border-color:#06c}.net small{color:#555;margin-left:.6em;white-space:nowrap}</style></head><body>"
        "<h2>Red Alert Alarm Watcher - WiFi setup</h2>" + ("<p class='n'>" + esc(note) + "</p>" if note else "") +
        ("<p>Currently saved: " + saved + "</p>" if saved else "") +
        "<p>Tap a network, choose which slot to fill, then enter its password.</p>" + rows +
        "<form method='POST' action='/save'>"
        "<label>Fill this slot when tapping a scanned network</label><select id='target'>"
        "<option value='0'>Primary</option><option value='1'>Secondary 1</option>"
        "<option value='2'>Secondary 2</option><option value='3'>Secondary 3</option></select>" + fields +
        "<label><input type='checkbox' style='width:auto' onclick=\"var p=document.getElementById('pw'+document.getElementById('target').value);p.type=this.checked?'text':'password'\"> Show selected password</label><br><br>"
        "<p>Leave a password blank to keep it when the SSID is unchanged. Use Clear saved password to remove it.</p>"
        "<button type='submit'>Save and restart</button></form>"
        "<script>function pick(b){var a=document.querySelectorAll('.net');for(var i=0;i<a.length;i++)a[i].className='net';"
        "b.className='net sel';var i=document.getElementById('target').value;"
        "document.getElementById('ssid'+i).value=b.dataset.s;"
        "document.getElementById('clear'+i).checked=!!b.dataset.o;"
        "if(b.dataset.o)document.getElementById('pw'+i).value='';document.getElementById('pw'+i).focus()}</script></body></html>"
    )

def setup_dns_reply(q, ip_bytes):
    # Answers every A query with our own address so phones open the setup page automatically (captive portal)
    if len(q) < 17:
        return None
    end = 12
    while end < len(q) and q[end] != 0:
        end += q[end] + 1
    end += 5  # zero length byte + QTYPE + QCLASS
    if end > len(q):
        return None
    is_a = q[end - 4] == 0 and q[end - 3] == 1
    hdr = q[:2] + b"\x81\x80\x00\x01" + (b"\x00\x01" if is_a else b"\x00\x00") + b"\x00\x00\x00\x00"
    out = hdr + q[12:end]
    if is_a:
        out += b"\xc0\x0c\x00\x01\x00\x01\x00\x00\x00\x3c\x00\x04" + ip_bytes
    return out

def setup_save(cli, req):
    sep = req.find(b"\r\n\r\n")
    length = content_length(req, sep) if sep >= 0 else 0
    if sep < 0 or length > 2048:
        return False
    body = req[sep + 4:]
    while len(body) < length:
        more = cli.recv(512)
        if not more:
            break
        body += more
    form = {}
    for pair in body.decode().split("&"):
        k, _, v = pair.partition("=")
        form[k] = url_decode(v)
    old_slots = wifi_network_slots(wifi_cfg)
    slots = []
    for i in range(WIFI_NETWORK_COUNT):
        ssid = form.get("ssid{}".format(i), "").strip()
        pw = form.get("pw{}".format(i), "")
        if len(ssid.encode()) > 32 or len(pw.encode()) > 63:
            return False
        if ssid and not pw and ssid == old_slots[i]["ssid"] and form.get("clear{}".format(i)) != "on":
            pw = old_slots[i]["pw"]
        slots.append({"ssid": ssid, "pw": pw})
    if not slots[0]["ssid"]:
        return False
    candidate = {"networks": slots}
    if not save_json(WIFI_FILE, candidate, "WiFi"):
        return False
    wifi_cfg.clear()
    wifi_cfg.update(candidate)
    return True

def run_setup_mode():
    # Starts the AlarmWatch_Setup access point + setup web page. Never returns: it reboots after saving (or after a timeout).
    display.clear()
    display.write_line(0, pad("SETUP MODE", display.cols), False)
    display.write_line(1, pad("Scanning WiFi...", display.cols))
    nets = []
    try:
        feed_wdt()
        best = {}
        for n in wlan.scan():  # (ssid, bssid, channel, RSSI, authmode, hidden)
            try:
                name = n[0].decode() if isinstance(n[0], bytes) else n[0]
            except Exception:
                continue
            if name and (name not in best or n[3] > best[name][0]):
                best[name] = (n[3], n[4] != 0)
        nets = sorted(((k, v[0], v[1]) for k, v in best.items()), key=lambda x: -x[1])[:20]
    except Exception as e:
        print("Setup scan failed:", e)
    feed_wdt()
    try:
        wlan.disconnect()
    except Exception:
        pass
    ap = network.WLAN(network.AP_IF)
    if SETUP_AP_PASSWORD:
        ap.config(essid=SETUP_AP_SSID, password=SETUP_AP_PASSWORD)
    else:
        ap.config(essid=SETUP_AP_SSID, security=0)  # MicroPython defaults to WPA2 ("picowicopy") unless security is set to open
    ap.active(True)
    t0 = time.ticks_ms()
    while not ap.active() and time.ticks_diff(time.ticks_ms(), t0) < 5000:
        feed_wdt()
        time.sleep_ms(50)
    ip = ap.ifconfig()[0]   # the access point's default address (192.168.4.1)
    print("Setup mode: AP", SETUP_AP_SSID, "at", ip)
    w = display.cols
    display.clear()
    # "http://" + 192.168.4.1 is wider than the OLED's 16 columns, so "http://" gets its own row above the address
    if display.rows >= 8:
        lines = ["SETUP MODE", "Join WiFi:", SETUP_AP_SSID[:w], SETUP_AP_SSID[w:], "Then open:", "http://", ip, ""]
    else:
        lines = ["SETUP: join WiFi", SETUP_AP_SSID, "http://", ip]
    for i, text in enumerate(lines):
        display.write_line(i, pad(text, w), i == len(lines) - 1)

    ip_bytes = bytes(int(x) for x in ip.split("."))
    dns = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dns.bind(("0.0.0.0", 53))
    dns.setblocking(False)
    web = start_webserver(80, 4)
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < SETUP_TIMEOUT_S * 1000:
        feed_wdt()
        check_button()  # a tap leaves setup mode (reboots into normal mode)
        for _ in range(8):  # phones fire several lookups at once
            try:
                q, addr = dns.recvfrom(256)
            except OSError:
                break
            r = setup_dns_reply(q, ip_bytes)
            if r:
                try:
                    dns.sendto(r, addr)
                except OSError:
                    pass
        try:
            cli, addr = web.accept()
        except OSError:
            time.sleep_ms(20)
            continue
        try:
            cli.settimeout(1)
            req = cli.recv(1024)
            if not req:
                continue
            low = req.lower()
            h = low.find(b"\r\nhost:")
            host = low[h + 7:low.find(b"\r\n", h + 7)].strip().decode() if h >= 0 else ip
            if not req.startswith(b"POST") and host.split(":")[0] != ip:
                # Phones probe a well-known address to detect a "sign in" network; redirecting it makes them pop up this page
                send_all(cli, "HTTP/1.0 302 Found\r\nLocation: http://{}/\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n".format(ip))
            elif req.startswith(b"POST /save"):
                if setup_save(cli, req):
                    send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n"
                             "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'></head>"
                             "<body style='font-family:sans-serif'><h2>Saved</h2><p>Restarting and connecting to <b>"
                             + esc(wifi_network_slots(wifi_cfg)[0]["ssid"]) + "</b>. You can close this page; reconnect your phone to your normal WiFi.</p></body></html>")
                    cli.close()
                    time.sleep_ms(1500)
                    note_reboot("WiFi setup saved")
                    machine.reset()
                send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n")
                send_all(cli, setup_page(nets, "Could not read the form - please try again."))
            else:
                send_all(cli, "HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n")
                send_all(cli, setup_page(nets))
        except Exception:
            pass
        finally:
            try:
                cli.close()
            except Exception:
                pass
    print("Setup mode timed out - rebooting")
    note_reboot("WiFi setup mode timed out")
    machine.reset()

# Main loop -----------------------------------------------------------------
next_wifi_try_ms = None
gc_ms = time.ticks_ms()
GC_QUIET_MS = 400                # while beeps are heard / learned the garbage collection (~100 ms of not listening) waits for a quiet moment: no tone for this long...
GC_MAX_DEFER_MS = 6000           # ...but at most this long since the last one (a long wait scatters long-lived objects through the free heap and
GC_FORCE_BYTES = 30000           # leaves no big block for the TLS handshake), and not at all when memory is this low

hear_since = None

def pattern_in_progress():
    # True while beeps that might be an alarm are being heard and no alarm has been raised yet. The slow jobs (clock sync,
    # router / web checks, Home Assistant, e-mail) each stop the Pico from listening for a few seconds and would break the
    # beep pattern, so they wait until it is quiet again (at most 2 minutes, so a noisy room cannot hold them back for good).
    global hear_since
    if learn_state == "running":
        return True   # learning: every slow job would be a pause in listening and cut the beeps it is trying to learn from
    now = mono()
    if det.kind is None and (det.pend is not None or (det.segs and now - det.segs[-1][1] < 10000)):
        if hear_since is None:
            hear_since = now
        return now - hear_since < 120000
    hear_since = None
    return False

def gc_allowed():
    # A collection takes ~100 ms of not listening, which would cut a beep or hide a gap. While beeps are being heard or
    # learned it waits for a quiet moment (at most GC_MAX_DEFER_MS) or for memory to run low.
    if time.ticks_diff(time.ticks_ms(), gc_ms) >= GC_MAX_DEFER_MS or gc.mem_free() <= GC_FORCE_BYTES:
        return True
    return mono() - last_tone_ms >= GC_QUIET_MS

def wifi_text():
    # For the debug log: link state and signal strength
    try:
        return "{} (signal {} dBm)".format("up" if wifi_ok() else "DOWN", wlan.status("rssi"))
    except Exception:
        return "up" if wifi_ok() else "DOWN"

dbg_hb_ms = 0
heap_largest_v = 0               # the biggest block (of a few sizes) the heap could hand out right after the last garbage collection

def heap_largest():
    # Tries a few block sizes with garbage collection switched off (so that a failed try costs nothing): the debug log then shows how
    # broken up the free memory is. The block that is obtained is garbage at once.
    gc.disable()
    try:
        for n in (8192, 4096, 2048, 1024, 512, 256):
            try:
                b = bytearray(n)
                return n
            except MemoryError:
                pass
        return 0
    finally:
        gc.enable()

def housekeeping():
    global srv, next_wifi_try_ms, gc_ms, tls_try_ms, tls_bad_since, dbg_wait, dbg_wifi, heap_later_ms, dbg_hb_ms, heap_largest_v
    wifi_timeout_check()
    publish_stats()
    wait = pattern_in_progress()
    if debug_cfg["on"]:
        if wait != dbg_wait:
            dbg_wait = wait
            dbg("slow jobs (e-mail, Home Assistant, router checks) are {}", "held back while beeps are heard" if wait else "allowed again")
        ok = wifi_ok()
        if ok != dbg_wifi:
            dbg_wifi = ok
            dbg("WiFi {}", "connected again" if ok else "LOST")
        if time.ticks_diff(time.ticks_ms(), dbg_hb_ms) >= 10000:
            # A line every 10 s, saved to flash even while beeps are heard: when the web page stops answering, power-cycle the
            # Pico and read the log afterwards - the last lines before the stop show whether the web server, WiFi or memory failed
            dbg_hb_ms = time.ticks_ms()
            dbg("alive: web server {}, WiFi {}, free memory {}, largest free block after the last collection: {}",
                "listening" if srv else "NOT RUNNING", wifi_text(), gc.mem_free(), (">=" + str(heap_largest_v)) if heap_largest_v else "under 256")
            dbg_save()
        if not wait:
            dbg_save()
    lap("")
    if wifi_ok():
        next_wifi_try_ms = None
        if srv is None:
            try:
                srv = start_webserver()
            except Exception as e:
                print("Web server start failed:", e)
                dbg("web server start failed: {!r}", e)
        lap("web server start")
        if ntp_due() and not wait:
            sync_clock()
        lap("clock sync")
        if not wait:
            srv = net_watchdog(srv)
        lap("network checks")
    else:
        if srv is not None:
            try:
                srv.close()  # recreate it once WiFi is back
            except Exception:
                pass
            srv = None
        # Lost connection: retry every WIFI_RETRY_S (reboots after WIFI_REBOOT_TIMEOUT_S without WiFi/IP)
        if next_wifi_try_ms is None or time.ticks_diff(time.ticks_ms(), next_wifi_try_ms) >= 0:
            scan_and_connect()
            next_wifi_try_ms = time.ticks_add(time.ticks_ms(), WIFI_RETRY_S * 1000)
        lap("wifi reconnect")
    if not wait:
        ha_maybe_send()   # before the e-mail: the quick push tells Home Assistant at once, the e-mail takes several seconds
        lap("home assistant")
        email_maybe_send()
        lap("e-mail")
        if not alarm_active:
            mail_link_check()
            lap("e-mail server check")
        learn_email_maybe_send()
        lap("learn e-mail")
    if srv:
        cl = None
        try:
            cl, addr = srv.accept()
        except OSError as e:
            # EAGAIN (or a timeout) just means nobody is connecting. Any other error means the listening socket itself is
            # broken: drop it, and it is recreated at the top of the next pass.
            if not e.args or e.args[0] not in (errno.EAGAIN, errno.ETIMEDOUT):
                print("Web server socket failed:", e)
                dbg("web server socket failed ({}) - it is being recreated", e)
                try:
                    srv.close()
                except Exception:
                    pass
                srv = None
        if cl is not None:
            t_web = time.ticks_ms()
            handle_client(cl)
            if debug_cfg["on"] and time.ticks_diff(time.ticks_ms(), t_web) >= 250:
                dbg("web request took {} ms: {} from {}", time.ticks_diff(time.ticks_ms(), t_web), web_last_req, client_text(addr))
    lap("web page")
    if heap_later_ms is not None and time.ticks_diff(time.ticks_ms(), heap_later_ms) >= 0 and not wait and not alarm_active:
        heap_later_ms = None
        heap_snapshot(heap_later_tag, "later")
        lap("heap snapshot")
    render_oled()
    lap("display")
    if time.ticks_diff(time.ticks_ms(), gc_ms) >= 2000 and (not wait or gc_allowed()):
        scrub_stack()
        gc.collect()
        tls_reserve_grow()
        scrub_stack()
        lap("garbage collection")
        if debug_cfg["on"]:
            heap_largest_v = heap_largest()
        gc_ms = time.ticks_ms()
        if _tls_size() == 0 and time.ticks_diff(gc_ms, tls_try_ms) >= 30000:
            tls_try_ms = gc_ms   # take the TLS block again (it can be lost after a failed e-mail)
            tls_reserve_alloc()
            scrub_stack()
        if tls_degraded():
            if not wait and not alarm_active and time.ticks_diff(gc_ms, tls_try_ms) >= 20000:
                tls_try_ms = gc_ms
                tls_reserve_upgrade()
            if tls_bad_since is None:
                tls_bad_since = gc_ms
            elif (time.ticks_diff(gc_ms, tls_bad_since) >= TLS_HEAL_S * 1000 and mono() > 300000
                  and email_cfg["enabled"] and not alarm_active
                  and not learn_email_pending and learn_state != "running"
                  and det.pend is None and det.cur is None and (not det.segs or mono() - det.segs[-1][1] > 60000)):
                email_save_pending()   # an e-mail that is still owed (it cannot be sent with the small block) goes out after the restart
                reboot_now("Memory fragmented")   # idle and no beeps heard for a minute: defragment the heap now
        else:
            tls_bad_since = None

def trim_memory():
    # The web page, TLS e-mail and the Wi-Fi stack all need a good block of free heap. If the optional buffers
    # (learn analysis first, then the sound clip) leave less than MEM_RESERVE free, give them up rather than
    # starving the web server or the e-mail alerts.
    global clip_raw, clip_off_why, learn_ft, learn_fr, learn_fq, learn_ff, learn_fl, learn_hist
    gc.collect()
    free = gc.mem_free()
    print("Free memory at start-up:", free)
    if free < MEM_RESERVE and learn_ft is not None:
        learn_ft = learn_fr = learn_fq = learn_ff = learn_fl = learn_hist = None
        gc.collect()
        free = gc.mem_free()
        print("Learn analysis switched off (low memory); free:", free)
    if free < MEM_RESERVE and clip_raw is not None:
        clip_raw = None
        clip_off_why = "switched off because only {} bytes of memory were free at start-up ({} are kept for the web page and e-mail)".format(
            free, MEM_RESERVE)
        gc.collect()
        free = gc.mem_free()
        print("Sound clips switched off (low memory); free:", free)

def main():
    global wdt, srv
    if globals().get("_no_wdt"):   # set by boot.py when nowdt.flag exists (debugging with Thonny)
        print("WARNING: running WITHOUT the watchdog (nowdt.flag exists on the Pico) - delete it when done")
    else:
        wdt = machine.WDT(timeout=WDT_TIMEOUT_MS)
    display.clear()
    trim_memory()
    dbg("=== START === last restart: {}; free memory {}; TLS block {} bytes, clip blocks {}; sensitivity {}, cycles {}, continuous {} s, learned tones {}, e-mail {}, Home Assistant {}",
        last_restart, gc.mem_free(), _tls_size(), len(clip_blocks), detect_cfg["sens"], detect_cfg["cycles"],
        detect_cfg["cont_s"], len(tones), "on" if email_cfg["enabled"] else "off", "on" if ha_cfg["enabled"] else "off")
    if setup_flag_set() or setup_button_held():
        run_setup_mode()
    display.write_line(0, pad("Red Alert", display.cols), False)
    display.write_line(1, pad("Alarm Watcher", display.cols), False)
    display.write_line(2, pad("Starting mic...", display.cols))
    mic.start()
    display.write_line(2, pad("Mic OK" if mic.use_hw else "Mic (fallback)", display.cols))
    display.write_line(0, pad("Looking for WiFi", display.cols))
    connected = scan_and_connect()
    if connected:
        update_wifi_display()
        try:
            srv = start_webserver()
        except Exception as e:
            print("Web server start failed:", e)   # housekeeping() tries again
        sync_clock()  # set the clock before the first alarm so log times are real
    else:
        display.write_line(0, pad("WiFi failed", display.cols))
    next_house = time.ticks_ms()
    errors = 0
    while True:
        try:
            listen_once()
            errors = 0
        except Exception as e:
            # one bad pass (for example a MemoryError while analysing a frame) must not stop the watcher
            errors += 1
            print("Main loop error:", repr(e))
            dbg("audio loop error {}: {!r}", errors, e)
            try:
                sys.print_exception(e)
            except Exception:
                pass
            gc.collect()
            if errors > 100:
                note_reboot("more than 100 errors in a row in the main loop")
                machine.reset()
        try:
            # (a separate try: the web server, the display and the e-mail must keep running also when the audio side keeps failing)
            now = time.ticks_ms()
            if time.ticks_diff(now, next_house) >= 0:
                next_house = time.ticks_add(now, HOUSE_MS)
                housekeeping()
        except Exception as e:
            print("Housekeeping error:", repr(e))
            dbg("housekeeping error: {!r}", e)
            try:
                sys.print_exception(e)
            except Exception:
                pass
            gc.collect()
        feed_wdt()
        check_button()
        time.sleep_ms(1)

# Start
try:
    main()
except Exception as e:
    print("Fatal error:", e)
    raise
