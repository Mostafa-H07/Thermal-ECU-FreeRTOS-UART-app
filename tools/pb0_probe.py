#!/usr/bin/env python3
"""PB0 / SW4 probe: is a missed press a firmware or a hardware problem?

While the firmware runs normally, this samples over SWD (ST-Link + OpenOCD,
no halt, no firmware change):
    GPIOB->IDR bit 0   PB0 pin level (1 = idle/pulled up, 0 = pressed)
    EXTI->IMR  bit 0   EXTI0 armed (1) or masked by the debounce (0)
and at the same time reads the telemetry nUrgent counter over COM7.

For every press (PB0 going low) it reports: low duration, whether the line was
armed at that moment, and whether the firmware registered an urgent event.
Alarms are cleared automatically 2 s after each event.

    python tools/pb0_probe.py --port COM7
Then press SW4 (or tap the B0 wire to GND) slowly ~10 times, then Enter.
"""
import argparse
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from hil_test import Board, ROOT  # noqa: E402

OPENOCD = r"D:/SOFTWARE/OpenOCD/xpack-openocd-0.12.0-7-win32-x64/xpack-openocd-0.12.0-7/bin/openocd.exe"
GPIOB_IDR = 0x40010C08
EXTI_IMR = 0x40010400


class Ocd:
    def __init__(self):
        self.proc = subprocess.Popen([OPENOCD, "-f", str(ROOT / "debug" / "panda-stlink.cfg"),
                                      "-c", "adapter speed 1000", "-c", "init"],
                                     cwd=str(ROOT), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + 8
        while True:
            try:
                self.s = socket.create_connection(("127.0.0.1", 6666), timeout=2)
                break
            except OSError:
                if time.monotonic() > deadline:
                    self.proc.terminate()
                    sys.exit("OpenOCD did not start - is the ST-Link connected? Is another debug session open?")
                time.sleep(0.3)

    def read(self, addr):
        self.s.sendall(b"read_memory 0x%08X 32 1\x1a" % addr)
        data = b""
        while not data.endswith(b"\x1a"):
            data += self.s.recv(4096)
        return int(data[:-1].decode().split()[0], 0)

    def close(self):
        self.s.close()
        self.proc.terminate()
        self.proc.wait(5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    args = ap.parse_args()

    board = Board(args.port)
    ocd = Ocd()
    time.sleep(1.0)
    board.send("CLEAR_FAULT")

    samples = []          # (t, pb0, imr0)
    stop = threading.Event()

    def sampler():
        while not stop.is_set():
            idr = ocd.read(GPIOB_IDR)
            imr = ocd.read(EXTI_IMR)
            samples.append((time.monotonic(), idr & 1, imr & 1))

    def clearer():
        last = board.last_tel()["nUrgent"]
        clear_at = None
        while not stop.is_set():
            p = board.last_tel()
            now = time.monotonic()
            if p and p["nUrgent"] != last:
                last = p["nUrgent"]
                print("      firmware event registered (nUrgent=%d)" % last)
                clear_at = now + 2.0
            if clear_at and now >= clear_at:
                board.send_raw("CLEAR_FAULT")
                clear_at = None
            stop.wait(0.05)

    th = [threading.Thread(target=sampler, daemon=True), threading.Thread(target=clearer, daemon=True)]
    for t in th:
        t.start()
    print("Sampling PB0 over SWD. Do NOT press the STM32 reset button.")
    print("Press SW4 (or tap the B0 wire to GND) slowly, ~10 times, one every 3-4 s. Then press Enter.")
    try:
        input()
    finally:
        stop.set()
        for t in th:
            t.join()
    board.send("CLEAR_FAULT")
    ocd.close()

    # nUrgent increments with their times
    events = []
    prev = None
    for l in board.tel():
        f = l.text.split(",")
        if len(f) != 14:
            continue
        n = int(f[13])
        if prev is not None and n > prev:
            events.append(l.t)
        prev = n

    # press = PB0 low run
    presses = []
    low_start = None
    imr_at_fall = None
    for t, pb0, imr in samples:
        if pb0 == 0 and low_start is None:
            low_start, imr_at_fall = t, imr
        elif pb0 == 1 and low_start is not None:
            presses.append((low_start, t, imr_at_fall))
            low_start = None
    if low_start is not None:
        presses.append((low_start, samples[-1][0], imr_at_fall))

    rate = len(samples) / (samples[-1][0] - samples[0][0]) if len(samples) > 1 else 0
    t0 = samples[0][0] if samples else 0
    print("\n%d samples (%.0f Hz). PB0 low pulses: %d. Firmware events: %d.\n" % (len(samples), rate, len(presses), len(events)))
    print("  #   at (s)   low for   EXTI armed   firmware event within 300 ms")
    for i, (a, b2, armed) in enumerate(presses, 1):
        hit = any(a - 0.01 <= e <= a + 0.3 for e in events)
        print("  %-3d %7.2f  %6.0f ms   %-10s   %s" % (i, a - t0, (b2 - a) * 1000, "yes" if armed else "NO (masked)",
                                                     "yes" if hit else "NO"))
    unmatched = [e for e in events if not any(a - 0.01 <= e <= a + 0.3 for a, _, _ in presses)]
    if unmatched:
        print("\n  events with no PB0 low sample nearby (pulse shorter than the sample period): %s"
              % ", ".join("%.2f s" % (e - t0) for e in unmatched))
    print("\nHow to read it: a press you made that has NO row here never pulled PB0 low (button/wiring).")
    print("A row with 'armed yes' but 'event NO' would be a firmware problem.")
    board.close()


if __name__ == "__main__":
    main()
