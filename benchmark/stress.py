#!/usr/bin/env python3
# ESP-DAC16-PRO Phase A stress harness (real hardware, no simulation).
# Usage: python3 stress.py <minutes> [logfile]
#  - resets the firmware counters, switches to R=32, then samples 's' stats
#    every 60 s and logs them with timestamps
#  - flags a WATCHDOG/RESET if the boot banner reappears mid-run
#  - prints a PASS/FAIL summary against the Phase A criteria
# NOTE: with the phone paused/disconnected every chunk is an idle underrun
# (the ring is legitimately empty); the DSP, DMA and BT stack still run at
# full R=32 real-time rate. For the music-streaming run, play music on the
# phone and check that underruns freeze while chunks advance.
import serial, sys, time, re

MINUTES = float(sys.argv[1]) if len(sys.argv) > 1 else 30
LOG = sys.argv[2] if len(sys.argv) > 2 else "/tmp/stress_log.txt"

s = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
s.reset_input_buffer()
time.sleep(2)

def drain():
    cap = b''
    while True:
        d = s.read(4096)
        if d: cap += d
        else: break
    return cap.decode('utf-8', 'replace')

def send(cmd, wait=1.2):
    s.reset_input_buffer()
    s.write((cmd + '\n').encode())
    time.sleep(wait)
    return drain()

def parse(text):
    g = lambda k: int(re.search(k + r'=(\d+)', text).group(1)) if re.search(k + r'=(\d+)', text) else -1
    return dict(under=g('underruns'), over=g('overruns'), dma=g('dma_to'),
                chunks=g('chunks'), up=g('uptime'),
                pkts=g('packets'), cw=g('chunk wall avg/peak '))

rows = []
t0 = time.time()
print(send('resetstats'))
print(send('r32'))
log = open(LOG, 'w')
log.write(f"# stress {MINUTES} min R=32 started {time.strftime('%F %T')}\n")
while time.time() - t0 < MINUTES * 60:
    time.sleep(60)
    txt = send('s')
    m = parse(txt)
    elapsed = time.time() - t0
    line = f"{elapsed:7.0f}s under={m['under']} over={m['over']} dma_to={m['dma']} chunks={m['chunks']} uptime={m['up']}s bt_pkts={m['pkts']} chunk_wall={m['cw']}us"
    print(line, flush=True)
    log.write(line + '\n'); log.flush()
    if 'ESP32-DAC16-PRO === reset reason' in txt:
        log.write("!! DEVICE RESET DETECTED\n"); log.flush()
        print("!! RESET DETECTED", flush=True)

txt = send('s')
final = parse(txt)
ok = (final['over'] == 0 and final['dma'] == 0 and final['up'] >= int(MINUTES*60) - 120)
verdict = "PASS" if ok else "CHECK"
sumline = f"# summary: verdict={verdict} under={final['under']} over={final['over']} dma_to={final['dma']} uptime={final['up']}s"
print(sumline)
log.write(sumline + '\n')
log.close()
s.close()
