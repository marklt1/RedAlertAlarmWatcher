# main.py - the loader; this file has the same name on the Pico (the Pico starts main.py by itself at power-up). It runs app.py in pieces.
# app.py is the Red Alert Alarm Watcher program (it has the same name in the project folder).
#
# Why: MicroPython compiles a whole file in one go. For this large program that needs most of the heap and, once it is
# done, leaves the free memory in small pieces (largest free block about 16 KB, although 280 KB are free). The TLS
# handshake of e-mail alerts needs bigger blocks than that and failed with "out of memory while TLS handshake".
# Compiling and running the program in pieces of about CHUNK bytes keeps every compile small, and the block that the
# program holds back for the TLS handshake and the sound clip is taken before anything else, so it stays in one piece.
#
# This must be main.py and not boot.py: while a long-running boot.py is active the USB serial port (Thonny) is not available.
# Safety exit: hold the setup button (GP14 to GND) while powering up to skip the program; the Pico then sits at the
# REPL (no watchdog) so files can be fixed with Thonny. See the note on the watchdog below.
import gc
import time
from machine import Pin, WDT, Timer

APP = "app.py"
NO_WDT_FLAG = "nowdt.flag"
CHUNK = 12000   # bytes of source per piece
KEEP = ("else", "elif", "except", "finally", ")", "]", "}")   # lines that continue the statement above
TLS_BOOT_BYTES = 48000   # block held back for the TLS handshake of e-mail alerts
CLIP_BLOCK_BYTES = 16384   # sound clip: this many separate blocks of this size, held for good (same values as in app.py)
CLIP_BLOCKS = 5

def _continues(line):
    for k in KEEP:
        if line.startswith(k):
            return True
    return False

def _pieces(fname):
    # Returns [(offset, length)] of pieces that each start at a top-level statement (the file is not kept open).
    # A piece holds whole statements and stays within CHUNK bytes; only a single statement larger than CHUNK (a big class)
    # makes a bigger piece, and then it is a piece of its own - never together with the statements before it.
    out = []
    start = 0
    stmt = 0   # where the statement before the current line started
    pos = 0
    after_decorator = False
    with open(fname, "rb") as f:
        while True:
            line = f.readline()
            if not line:
                break
            c = line[0:1]
            top = c not in (b" ", b"\t", b"\r", b"\n", b"#")
            if top and not after_decorator and not _continues(line.decode()):
                if pos - start > CHUNK and stmt > start:
                    out.append((start, stmt - start))   # too much: the statement just ended goes into the next piece
                    start = stmt
                if pos - start >= CHUNK:
                    out.append((start, pos - start))
                    start = pos
                stmt = pos
            pos += len(line)
            if top:
                after_decorator = c == b"@"
    if pos > start:
        out.append((start, pos - start))
    return out

def _run(fname):
    g = globals()
    pieces = _pieces(fname)
    for off, n in pieces:
        if _wd:
            _wd.feed()
        gc.collect()
        with open(fname, "rb") as f:
            f.seek(off)
            src = f.read(n).decode()
        exec(src, g)
        src = None

def _exists(fname):
    try:
        open(fname, "rb").close()
        return True
    except OSError:
        return False

print("loader: starting")
time.sleep_ms(1000)
# The hardware watchdog cannot be switched off once it runs, and it survives Ctrl-C and a soft reboot. Thonny's Stop/Restart
# interrupts the program and soft-reboots the Pico; nothing feeds the watchdog after that, so the Pico resets about 8 seconds
# later and Thonny shows "Connection lost". Two ways to work with Thonny:
#  1. Hold the setup button (GP14 to GND) while powering up: the program is not started and no watchdog runs. Use this to
#     copy / edit files.
#  2. Create a file named nowdt.flag on the Pico (any content): the program runs without a watchdog, so Thonny can stop and
#     restart it freely and show its output. DELETE the file afterwards - with it the watcher can no longer recover from a hang.
# Normally the loader arms the watchdog first and feeds it while loading; the program takes it over. If the program is
# stopped with Ctrl-C a timer keeps feeding it. Any other failure of the program is left alone: the watchdog then resets
# the Pico, as it should.
_wd = None
_no_wdt = _exists(NO_WDT_FLAG)   # read by the program: no watchdog while this file exists
SETUP_FLAG = "setup.flag"   # written by the program when the button was held ~5 s: that reboot is meant to enter WiFi setup, not the safety exit
if Pin(14, Pin.IN, Pin.PULL_UP).value() == 0 and not _exists(SETUP_FLAG):
    print("loader: button held - program not started, no watchdog")
else:
    if _no_wdt:
        print("loader: WARNING", NO_WDT_FLAG, "found - running WITHOUT the watchdog (delete the file when done)")
    else:
        _wd = WDT(timeout=8000)
    gc.collect()
    # The sound clip blocks and the TLS block are taken first, before anything else has touched the heap; the program
    # adopts them from _clip_blocks / _tls_boot (loader and program share one global namespace).
    _clip_blocks = []
    for _i in range(CLIP_BLOCKS):
        try:
            _clip_blocks.append(bytearray(CLIP_BLOCK_BYTES))
        except MemoryError:
            break
    _tls_boot = None
    for _size in (TLS_BOOT_BYTES, TLS_BOOT_BYTES * 3 // 4, TLS_BOOT_BYTES // 2):
        try:
            _tls_boot = bytearray(min(_size, gc.mem_free() // 4))
            break
        except MemoryError:
            pass
    print("loader: held back", len(_clip_blocks), "clip blocks and", 0 if _tls_boot is None else len(_tls_boot),
          "bytes for TLS; free", gc.mem_free())
    if not _exists(APP):
        print("loader:", APP, "not found - upload it on the web page or copy it with Thonny")
    else:
        try:
            _run(APP)
        except KeyboardInterrupt:
            if _wd:
                print("loader: stopped from the keyboard - watchdog fed by a timer until the next reset")
                _timer = Timer(period=1000, mode=Timer.PERIODIC, callback=lambda t: _wd.feed())
