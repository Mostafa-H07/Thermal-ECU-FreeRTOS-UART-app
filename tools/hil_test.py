#!/usr/bin/env python3
"""Hardware-in-the-loop test for the Embedded Task3 Thermal ECU (Panda board).

Talks to the running firmware over the CH340 UART (9600 8N1), checks what it
can automatically and guides the operator through the rest.

    python tools/hil_test.py --port COM7 --section auto
    python tools/hil_test.py --port COM7 --section manual
    python tools/hil_test.py --port COM7 --section sw4
    python tools/hil_test.py --port COM7 --section beforeafter --build state-machine
    python tools/hil_test.py --port COM7 --section beforeafter --build blocking

Results: docs/test_report.md (regenerated from docs/test_results.json, which
keeps the latest result of every section), docs/test_log.txt (timestamped
serial log, appended), docs/before_after.json (+ table in Task3_Refactor.md).
Close any other serial monitor first: only one program can open the port.
Never press the STM32 reset button during a test: it zeroes every counter.
"""
import argparse
import datetime
import json
import math
import re
import sys
import threading
import time
from pathlib import Path

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: python -m pip install pyserial")

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
RESULTS_JSON = DOCS / "test_results.json"
REPORT_MD = DOCS / "test_report.md"
LOG_TXT = DOCS / "test_log.txt"
BEFORE_AFTER_JSON = DOCS / "before_after.json"
REFACTOR_MD = DOCS / "Task3_Refactor.md"

TEL_MAX_GAP_MS = 250.0
JITTER_LIMIT_US = 2000
QA5_LIMIT_MS = 200.0
QA1_LIMIT_US = 5000


# --------------------------------------------------------------------------
# Serial link
# --------------------------------------------------------------------------

class Line:
    __slots__ = ("t", "kind", "text")

    def __init__(self, t, kind, text):
        self.t, self.kind, self.text = t, kind, text


def classify(text):
    if text.startswith("T,"):
        return "tel"
    if text.startswith(("ACK ", "NACK ")):
        return "ack"
    if text.startswith(("CFG ", "STAT ")):
        return "data"
    if text.startswith("#"):
        return "banner"
    return "unknown"


class Board:
    def __init__(self, port):
        self.ser = serial.Serial(port, 9600, bytesize=8, parity="N", stopbits=1,
                                 timeout=0.01, xonxoff=False, rtscts=False, dsrdtr=False)
        self.t0 = time.monotonic()
        self.lines = []
        self.log = []
        self.lock = threading.Lock()
        self.running = True
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _read_loop(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException:
                break
            if not chunk:
                continue
            now = time.monotonic()
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.rstrip(b"\r").decode("ascii", errors="replace")
                if not text:
                    continue
                line = Line(now, classify(text), text)
                with self.lock:
                    self.lines.append(line)
                    self.log.append("%9.3f << %s" % (now - self.t0, text))

    def close(self):
        self.running = False
        self.reader.join(timeout=1)
        self.ser.close()

    def mark(self):
        with self.lock:
            return len(self.lines)

    def since(self, index, kind=None):
        with self.lock:
            out = self.lines[index:]
        return [l for l in out if kind is None or l.kind == kind]

    def send_raw(self, text):
        self.ser.write((text + "\r\n").encode("ascii"))
        self.ser.flush()
        now = time.monotonic()
        with self.lock:
            self.log.append("%9.3f >> %s" % (now - self.t0, text))
        return now

    def send(self, text, timeout=0.5):
        """Send a command; wait for the first ACK/NACK. Returns (reply, ms, data_lines)."""
        idx = self.mark()
        t_sent = self.send_raw(text)
        deadline = t_sent + timeout
        while time.monotonic() < deadline:
            for l in self.since(idx):
                if l.kind == "ack" and l.t >= t_sent - 0.001:
                    data = [d.text for d in self.since(idx, "data") if d.t <= l.t]
                    return l.text, (l.t - t_sent) * 1000.0, data
            time.sleep(0.005)
        return None, None, [d.text for d in self.since(idx, "data")]

    # ---- telemetry helpers ----
    def tel(self, t_from=None, t_to=None):
        with self.lock:
            lines = [l for l in self.lines if l.kind == "tel"]
        return [l for l in lines if (t_from is None or l.t >= t_from) and (t_to is None or l.t <= t_to)]

    def last_tel(self):
        for l in reversed(self.tel()):
            p = parse_tel(l.text)
            if p:
                return p
        return None

    def wait_tel(self, predicate, timeout, t_from=None):
        t_from = time.monotonic() if t_from is None else t_from
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for l in self.tel(t_from):
                p = parse_tel(l.text)
                if p and predicate(p):
                    return l, p
            time.sleep(0.02)
        return None, None

    def max_tel_gap_ms(self, t_from, t_to, edges=True):
        """Largest gap between consecutive T lines, including the gaps that
        cross the window edges (last line before / first line after).
        Note: a STATS reply (~300 B) makes the firmware drop telemetry on
        purpose (txdrop), so keep STATS output out of the window."""
        with self.lock:
            times = [l.t for l in self.lines if l.kind == "tel"]
        inside = [t for t in times if t_from <= t <= t_to]
        before = [t for t in times if t < t_from]
        after = [t for t in times if t > t_to]
        pts = ([before[-1]] if before and edges else []) + inside + ([after[0]] if after and edges else [])
        if len(pts) < 2:
            return float("inf")
        return max(b - a for a, b in zip(pts, pts[1:])) * 1000.0


# --------------------------------------------------------------------------
# Parsers
# --------------------------------------------------------------------------

def _temp(s):
    return None if s == "--" else float(s)


def parse_tel(text):
    f = text.split(",")
    if len(f) != 14 or f[0] != "T":
        return None
    try:
        return {
            "mode": f[1],
            "t": [_temp(x) for x in f[2:6]],
            "maxCh": None if f[6] == "-" else int(f[6]),
            "maxT": _temp(f[7]),
            "demand": int(f[8]), "cpu": int(f[9]),
            "fSensor": int(f[10]), "fDeadline": int(f[11]),
            "fComm": int(f[12]), "nUrgent": int(f[13]),
        }
    except ValueError:
        return None


CFG_RE = re.compile(r"CFG LOW=(-?[\d.]+) HIGH=(-?[\d.]+) SIM1=(-?[\d.]+) SIM2=(-?[\d.]+) "
                    r"SIM3=(-?[\d.]+) STRESS=(\d+)")


def parse_cfg(text):
    m = CFG_RE.search(text or "")
    if not m:
        return None
    return {"raw": text, "low": m.group(1), "high": m.group(2),
            "sim": [m.group(3), m.group(4), m.group(5)], "stress": int(m.group(6))}


REL_RE = re.compile(r"STAT (ACQ|CTRL) n=(\d+)(?: gap=(\d+)\.\.(\d+)us jit=(-?\d+)\.\.(-?\d+)us)? miss=(\d+)")
CPU_RE = re.compile(r"STAT CPU now=(\d+)% peak=(\d+)% URG n=(\d+) lat_last=(\d+)us lat_max=(\d+)us")
HEAP_RE = re.compile(r"STAT HEAP free=(\d+) txdrop=(\d+) adcerr=(\d+) sysclk=(\d+)")


def parse_stats(lines):
    st = {"raw": list(lines)}
    for text in lines:
        m = REL_RE.search(text)
        if m:
            g = m.groups()
            st[g[0]] = {"n": int(g[1]),
                        "gap_min": int(g[2]) if g[2] else None, "gap_max": int(g[3]) if g[3] else None,
                        "jit_min": int(g[4]) if g[4] else None, "jit_max": int(g[5]) if g[5] else None,
                        "miss": int(g[6])}
            continue
        m = CPU_RE.search(text)
        if m:
            st.update(cpu_now=int(m.group(1)), cpu_peak=int(m.group(2)), urg_n=int(m.group(3)),
                      lat_last=int(m.group(4)), lat_max=int(m.group(5)))
            continue
        if text.startswith("STAT STACK"):
            st["stack"] = {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)%", text)}
            continue
        m = HEAP_RE.search(text)
        if m:
            st.update(heap_free=int(m.group(1)), txdrop=int(m.group(2)), adcerr=int(m.group(3)),
                      sysclk=int(m.group(4)))
    return st


# --------------------------------------------------------------------------
# Test bookkeeping
# --------------------------------------------------------------------------

class Results:
    def __init__(self):
        self.items = []

    def add(self, section, name, status, evidence):
        if isinstance(evidence, str):
            evidence = [evidence]
        self.items.append({"section": section, "name": name, "status": status,
                           "evidence": [str(e) for e in evidence]})
        print("  [%s] %s" % (status, name))
        if status == "FAIL":
            for e in evidence[:8]:
                print("         %s" % e)

    def check(self, section, name, ok, evidence):
        self.add(section, name, "PASS" if ok else "FAIL", evidence)
        return ok


def fmt_ms(ms):
    return "timeout" if ms is None else "%.0f ms" % ms


class Tester:
    def __init__(self, board, results, yes_all):
        self.b = board
        self.r = results
        self.yes_all = yes_all
        self.initial_cfg = None
        self.interactive = sys.stdin.isatty()

    # ---- small helpers ----
    def get_cfg(self):
        reply, _, data = self.b.send("GET_CFG")
        cfgs = [parse_cfg(d) for d in data if d.startswith("CFG")]
        return cfgs[-1] if cfgs and reply == "ACK GET_CFG" else None

    def stats(self, timeout=2.0):
        reply, _, data = self.b.send("STATS", timeout=timeout)
        return parse_stats(data) if reply == "ACK STATS" else None

    def remember_cfg(self):
        if self.initial_cfg is None:
            self.initial_cfg = self.get_cfg()
            if self.initial_cfg:
                print("  initial config: %s" % self.initial_cfg["raw"])

    def set_thresholds(self, low, high):
        """Order the two commands so neither is rejected."""
        cfg = self.get_cfg()
        cur_high = float(cfg["high"]) if cfg else 60.0
        order = [("SET_HIGH", high), ("SET_LOW", low)] if float(low) >= cur_high else \
                [("SET_LOW", low), ("SET_HIGH", high)]
        ok = True
        for cmd, value in order:
            reply, _, _ = self.b.send("%s %s" % (cmd, value))
            ok = ok and reply == "ACK %s" % cmd
        return ok

    def restore(self):
        print("\nRestoring defaults ...")
        for cmd in ("CLEAR_FAULT", "STRESS 0"):
            self.b.send(cmd)
        if self.initial_cfg:
            c = self.initial_cfg
            self.set_thresholds(c["low"], c["high"])
            for ch, v in enumerate(c["sim"], start=1):
                self.b.send("SET_SIM_CH %d %s" % (ch, v))
            now = self.get_cfg()
            same = now is not None and now["raw"] == c["raw"]
            print("  config %s: %s" % ("restored" if same else "NOT restored", now and now["raw"]))

    def ask(self, section, name, question):
        if self.yes_all or not self.interactive:
            self.r.add(section, name, "SKIP", "operator question skipped (--yes-all or no terminal)")
            return
        while True:
            a = input("  >> %s [y/n] " % question).strip().lower()
            if a in ("y", "n"):
                break
        self.r.check(section, name, a == "y", "operator answered '%s' to: %s" % (a, question))

    def wait_enter(self, instruction, live=None):
        """Print an instruction and wait for Enter; optionally show live telemetry."""
        print("\n  >>> %s" % instruction)
        if not self.interactive:
            print("  (no terminal: continuing without waiting)")
            return
        stop = threading.Event()

        def show():
            while not stop.is_set():
                p = self.b.last_tel()
                if p and live:
                    sys.stdout.write("\r      %s      " % live(p))
                    sys.stdout.flush()
                stop.wait(0.3)
        th = threading.Thread(target=show, daemon=True) if live else None
        if th:
            th.start()
        try:
            input("      press Enter when done ")
        finally:
            stop.set()
            if th:
                th.join()
        print()

    # ======================================================================
    # A. Automatic
    # ======================================================================
    def section_auto(self):
        S = "A"
        b, r = self.b, self.r
        print("\n=== A. Automatic tests ===")
        self.remember_cfg()
        r.check(S, "A1 GET_CFG readable", self.initial_cfg is not None,
                self.initial_cfg["raw"] if self.initial_cfg else "no CFG reply")

        # A1 baseline
        b.send("CLEAR_FAULT")
        b.send("STRESS 0")
        b.send("STATS_RESET")
        t_a = time.monotonic()
        time.sleep(5.2)
        tel = b.tel(t_a, t_a + 5.0)
        rate = len(tel) / 5.0
        gap = b.max_tel_gap_ms(t_a, t_a + 5.0)
        r.check(S, "A1 telemetry rate ~10 lines/s", 9.0 <= rate <= 11.0, "%d lines in 5 s = %.1f/s" % (len(tel), rate))
        r.check(S, "A1 max telemetry gap < 250 ms", gap < TEL_MAX_GAP_MS, "max gap %.0f ms" % gap)
        st = self.stats()
        if st is None:
            r.add(S, "A1 STATS", "FAIL", "no ACK STATS")
        else:
            r.check(S, "A1 sysclk = 72 MHz", st.get("sysclk") == 72000000, st["raw"][-1:])
            self.check_releases(S, "A1", st)

        # A2 valid commands
        ok1 = b.send("SET_LOW 35")[0] == "ACK SET_LOW"
        ok2 = b.send("SET_HIGH 65")[0] == "ACK SET_HIGH"
        cfg = self.get_cfg()
        r.check(S, "A2 SET_LOW 35 / SET_HIGH 65 -> ACK, GET_CFG shows them",
                ok1 and ok2 and cfg and cfg["low"] == "35.0" and cfg["high"] == "65.0", cfg and cfg["raw"])
        reply = b.send("set_low 36")[0]
        cfg = self.get_cfg()
        r.check(S, "A2 lowercase 'set_low 36'", reply == "ACK SET_LOW" and cfg and cfg["low"] == "36.0",
                ["reply: %s" % reply, cfg and cfg["raw"]])
        reply = b.send("SET_LOW    37")[0]
        cfg = self.get_cfg()
        r.check(S, "A2 extra spaces 'SET_LOW    37'", reply == "ACK SET_LOW" and cfg and cfg["low"] == "37.0",
                ["reply: %s" % reply, cfg and cfg["raw"]])
        self.set_thresholds("40", "60")
        r1 = b.send("SET_HIGH 30")[0]
        r2 = b.send("SET_LOW 20")[0]
        r3 = b.send("SET_HIGH 30")[0]
        cfg = self.get_cfg()
        r.check(S, "A2 order: SET_HIGH 30 NACK, then SET_LOW 20 + SET_HIGH 30 ACK",
                r1 == "NACK LOW_NOT_BELOW_HIGH" and r2 == "ACK SET_LOW" and r3 == "ACK SET_HIGH"
                and cfg and cfg["low"] == "20.0" and cfg["high"] == "30.0",
                [r1, r2, r3, cfg and cfg["raw"]])
        self.set_thresholds("40", "60")

        self.control_test(S)
        self.invalid_commands(S)
        self.alarm_uart(S)
        self.stress_test(S)

    def check_releases(self, S, prefix, st):
        for name in ("ACQ", "CTRL"):
            rel = st.get(name)
            if not rel:
                self.r.add(S, "%s %s statistics present" % (prefix, name), "FAIL", st["raw"])
                continue
            ok_miss = rel["miss"] == 0
            ok_jit = rel["jit_min"] is not None and abs(rel["jit_min"]) <= JITTER_LIMIT_US \
                and abs(rel["jit_max"]) <= JITTER_LIMIT_US
            line = [t for t in st["raw"] if t.startswith("STAT %s " % name)]
            self.r.check(S, "%s %s miss=0, |jitter| <= 2 ms" % (prefix, name), ok_miss and ok_jit, line)

    def control_test(self, S):
        b, r = self.b, self.r
        print("  control test (simulated channel 3, tau 8 s) ...")
        cfg = self.get_cfg()
        sim3_orig = cfg["sim"][2] if cfg else "32.0"
        p = b.last_tel()
        others = [t for t in p["t"][:3] if t is not None] if p else []
        base = max(others) if others else 30.0
        low = max(40, int(math.ceil((base + 5.0) / 5.0) * 5))
        high = low + 20
        if high + 10 > 125:
            if self.interactive:
                self.wait_enter("The pot channel t0 reads %.1f C - turn the pot DOWN (below 40 C)." % base,
                                live=lambda q: "t0=%s" % q["t"][0])
                p = b.last_tel()
                others = [t for t in p["t"][:3] if t is not None]
                base = max(others) if others else 30.0
                low = max(40, int(math.ceil((base + 5.0) / 5.0) * 5))
                high = low + 20
            if high + 10 > 125:
                r.add(S, "A3 control logic", "SKIP", "pot channel too hot (%.1f C) for the simulated test" % base)
                return
        note = "LOW=%d HIGH=%d (other channels max %.1f C)" % (low, high, base)
        if low != 40:
            note += " - thresholds raised above the pot reading so ch3 is the hottest channel"
        print("    %s" % note)
        self.set_thresholds(str(low), str(high))
        time.sleep(0.4)
        p0 = b.last_tel()
        r.check(S, "A3 mode N before ch3 rises (Tmax < LOW - 0.5)", p0 and p0["mode"] == "N",
                [note, "last T: %s" % (b.tel()[-1].text if b.tel() else None)])

        target = low + 10
        t_set = time.monotonic()
        reply = b.send("SET_SIM_CH 3 %d" % target)[0]
        line, _ = b.wait_tel(lambda q: q["t"][3] is not None and abs(q["t"][3] - target) <= 0.3, 60.0, t_set)
        t_end = time.monotonic()
        tel = [parse_tel(l.text) for l in b.tel(t_set, t_end)]
        tel = [q for q in tel if q]
        t3_vals = [q["t"][3] for q in tel if q["t"][3] is not None]
        steps = [abs(b2 - a) for a, b2 in zip(t3_vals, t3_vals[1:])]
        r.check(S, "A3 SET_SIM_CH 3 %d -> ACK, t3 settles within 60 s" % target,
                reply == "ACK SET_SIM_CH" and line is not None,
                ["reply: %s" % reply, "settled after %.1f s: %s" % (t_end - t_set, line.text if line else "no")])
        r.check(S, "A3 t3 rises gradually (first-order lag)",
                len(set(t3_vals)) >= 10 and (max(steps) if steps else 99) < 1.0,
                ["%d distinct t3 values, largest step %.1f C" % (len(set(t3_vals)), max(steps) if steps else -1),
                 "first: %s" % t3_vals[:5], "last: %s" % t3_vals[-3:]])
        bad = []
        checked = 0
        for q in tel:
            if q["maxCh"] == 3 and q["maxT"] is not None and q["maxT"] >= low + 0.3:
                checked += 1
                exp = max(0, min(100, int((q["maxT"] - low) * 100 / (high - low))))
                if abs(q["demand"] - exp) > 2:
                    bad.append("maxT=%.1f demand=%d expected~%d" % (q["maxT"], q["demand"], exp))
                if q["mode"] != "C":
                    bad.append("maxT=%.1f mode=%s (expected C)" % (q["maxT"], q["mode"]))
        r.check(S, "A3 demand = (Tmax-LOW)*100/(HIGH-LOW) +-2 and mode C above LOW",
                checked >= 10 and not bad,
                ["%d lines checked" % checked] + bad[:6] + ["final: %s" % (b.tel()[-1].text)])
        t_set = time.monotonic()
        reply = b.send("SET_SIM_CH 3 %d" % (high + 10))[0]
        line, _ = b.wait_tel(lambda q: q["demand"] == 100, 30.0, t_set)
        r.check(S, "A3 SET_SIM_CH 3 %d -> demand reaches 100" % (high + 10), line is not None,
                ["reply: %s" % reply, line.text if line else "demand never reached 100 in 30 s"])
        b.send("SET_SIM_CH 3 %s" % sim3_orig)
        self.set_thresholds("40", "60")

    def invalid_commands(self, S):
        b, r = self.b, self.r
        print("  invalid commands (QA5) ...")
        cfg_before = self.get_cfg()
        low, high = cfg_before["low"], cfg_before["high"]
        cases = [
            ("SET_LOW %s" % high, "NACK LOW_NOT_BELOW_HIGH"),
            ("SET_HIGH %s" % low, "NACK LOW_NOT_BELOW_HIGH"),
            ("SET_LOW 150", "NACK RANGE"),
            ("SET_LOW -1", "NACK RANGE"),
            ("SET_SIM_CH 1 200", "NACK RANGE"),
            ("SET_LOW 40.25", "NACK SYNTAX"),
            ("SET_LOW abc", "NACK SYNTAX"),
            ("SET_LOW 40.", "NACK SYNTAX"),
            ("SET_LOW", "NACK SYNTAX"),
            ("SET_LOW 40 50", "NACK SYNTAX"),
            ("SET_SIM_CH 0 30", "NACK CHANNEL"),
            ("SET_SIM_CH 4 30", "NACK CHANNEL"),
            ("HELLO", "NACK UNKNOWN_CMD"),
            ("SET_LOW 1234567890123456789012345678901", "NACK TOO_LONG"),
        ]
        times = []
        for cmd, expected in cases:
            reply, ms, _ = b.send(cmd)
            times.append(ms if ms is not None else 9999)
            label = cmd if len(cmd) <= 24 else "%s... (%d chars)" % (cmd[:12], len(cmd))
            r.check(S, "A4 '%s' -> %s" % (label, expected), reply == expected,
                    "reply: %s in %s" % (reply, fmt_ms(ms)))
        reply, ms, _ = b.send("")
        r.check(S, "A4 empty line -> no reply within 500 ms", reply is None, "reply: %s" % reply)
        cfg_after = self.get_cfg()
        r.check(S, "A4 GET_CFG byte-identical before/after",
                cfg_before and cfg_after and cfg_before["raw"] == cfg_after["raw"],
                ["before: %s" % (cfg_before and cfg_before["raw"]), "after:  %s" % (cfg_after and cfg_after["raw"])])
        r.check(S, "A4 QA5 every NACK < 200 ms (host upper bound)", max(times) < QA5_LIMIT_MS,
                "reply times ms: %s (max %.0f)" % (", ".join("%.0f" % t for t in times), max(times)))

    def alarm_uart(self, S):
        b, r = self.b, self.r
        print("  alarm via UART ...")
        r.check(S, "A5 CLEAR_FAULT, STATS_RESET -> ACK",
                b.send("CLEAR_FAULT")[0] == "ACK CLEAR_FAULT" and b.send("STATS_RESET")[0] == "ACK STATS_RESET", "")
        time.sleep(0.5)
        n0 = b.last_tel()["nUrgent"]
        t_inj = time.monotonic()
        reply, ms, _ = b.send("INJECT_FAULT")
        line, _ = b.wait_tel(lambda q: q["mode"] == "A" and q["nUrgent"] == n0 + 1, 1.0, t_inj)
        dt = (line.t - t_inj) * 1000 if line else None
        r.check(S, "A5 INJECT_FAULT -> ACK, mode A and nUrgent+1 within 300 ms",
                reply == "ACK INJECT_FAULT" and line is not None and dt <= 300,
                ["reply: %s in %s" % (reply, fmt_ms(ms)), "first A line after %s: %s" % (fmt_ms(dt), line.text if line else None)])
        time.sleep(max(0, t_inj + 2.0 - time.monotonic()))
        gap = b.max_tel_gap_ms(t_inj, t_inj + 2.0, edges=False)
        r.check(S, "A5 telemetry keeps flowing during the beep pattern (max gap < 250 ms)",
                gap < TEL_MAX_GAP_MS, "max T gap in 2 s after inject: %.0f ms" % gap)
        time.sleep(max(0, t_inj + 3.0 - time.monotonic()))
        st = self.stats()
        if st:
            r.check(S, "A5 STATS URG n>=1, lat_max < 5000 us",
                    st.get("urg_n", 0) >= 1 and st.get("lat_max", 99999) < QA1_LIMIT_US,
                    [t for t in st["raw"] if "CPU" in t])
            self.check_releases(S, "A5 (during alarm)", st)
        else:
            r.add(S, "A5 STATS", "FAIL", "no ACK STATS")

        time.sleep(1.0)  # let the STATS burst drain: it pushes telemetry out on purpose
        n1 = b.last_tel()["nUrgent"]
        t_a = time.monotonic()
        ra = b.send("INJECT_FAULT")[0]
        time.sleep(max(0, t_a + 0.5 - time.monotonic()))
        rb = b.send("INJECT_FAULT")[0]
        line, _ = b.wait_tel(lambda q: q["nUrgent"] == n1 + 2, 2.0, t_a)
        time.sleep(max(0, t_a + 2.5 - time.monotonic()))
        gap = b.max_tel_gap_ms(t_a, t_a + 2.5, edges=False)
        r.check(S, "A5 two INJECT_FAULT 500 ms apart: 2 ACKs, nUrgent+2, no gap > 250 ms",
                ra == rb == "ACK INJECT_FAULT" and line is not None and gap < TEL_MAX_GAP_MS,
                ["replies: %s / %s" % (ra, rb), "nUrgent %d -> %s" % (n1, b.last_tel()["nUrgent"]),
                 "max T gap %.0f ms" % gap])
        st = self.stats()
        if st:
            r.check(S, "A5 2nd event during the pattern: lat_max < 5000 us", st.get("lat_max", 99999) < QA1_LIMIT_US,
                    [t for t in st["raw"] if "CPU" in t])
        t_c = time.monotonic()
        reply = b.send("CLEAR_FAULT")[0]
        line, _ = b.wait_tel(lambda q: q["mode"] != "A", 1.0, t_c)
        r.check(S, "A5 CLEAR_FAULT -> ACK, mode leaves A", reply == "ACK CLEAR_FAULT" and line is not None,
                ["reply: %s" % reply, line.text if line else "still A"])

    def stress_test(self, S):
        b, r = self.b, self.r
        print("  stress / worst case ...")
        reply = b.send("STRESS 60")[0]
        time.sleep(2.5)
        cpus = [p["cpu"] for p in (parse_tel(l.text) for l in b.tel(time.monotonic() - 1.0)) if p]
        avg = sum(cpus) / len(cpus) if cpus else -1
        r.check(S, "A6 STRESS 60 -> cpu ~60-70 %", reply == "ACK STRESS" and 58 <= avg <= 72,
                "reply %s, cpu%% last 1 s: %s (avg %.1f)" % (reply, cpus, avg))
        b.send("STATS_RESET")
        reply_inj = b.send("INJECT_FAULT")[0]
        times = []
        for cmd in ("SET_LOW 150", "FOO", "SET_LOW 40.25"):
            reply, ms, _ = b.send(cmd)
            times.append((cmd, reply, ms))
        time.sleep(2.0)
        st = self.stats(timeout=3.0)
        ok_nack = all(rep == exp for (_, rep, _), exp in zip(times, ("NACK RANGE", "NACK UNKNOWN_CMD", "NACK SYNTAX")))
        max_ms = max((ms if ms is not None else 9999) for _, _, ms in times)
        r.check(S, "A6 under stress: invalid commands NACKed < 200 ms", ok_nack and max_ms < QA5_LIMIT_MS,
                ["%s -> %s in %s" % (c, rep, fmt_ms(ms)) for c, rep, ms in times] + ["inject: %s" % reply_inj])
        if st:
            r.check(S, "A6 under stress: lat_max < 5000 us", st.get("lat_max", 99999) < QA1_LIMIT_US,
                    [t for t in st["raw"] if "CPU" in t])
            self.check_releases(S, "A6 (stress + alarm)", st)
            stack = st.get("stack", {})
            r.check(S, "A6 every task stack >= 25 % free (QA4)", stack and min(stack.values()) >= 25,
                    [t for t in st["raw"] if "STACK" in t])
            r.check(S, "A6 CPU peak <= 85 % (QA3 stress)", st.get("cpu_peak", 999) <= 85,
                    [t for t in st["raw"] if "CPU" in t])
        else:
            r.add(S, "A6 STATS under stress", "FAIL", "no ACK STATS")
        b.send("STRESS 0")
        b.send("CLEAR_FAULT")

    # ======================================================================
    # B. Manual (operator at the board)
    # ======================================================================
    def section_manual(self):
        S = "B"
        b, r = self.b, self.r
        print("\n=== B. Manual tests (you at the board) ===")
        print("  Do NOT press the STM32 reset button: the script clears every alarm itself.")
        self.remember_cfg()
        b.send("CLEAR_FAULT")
        b.send("STRESS 0")
        self.set_thresholds("40", "60")
        for ch, v in ((1, "25.0"), (2, "28.0"), (3, "32.0")):
            b.send("SET_SIM_CH %d %s" % (ch, v))
        t0txt = lambda q: "t0=%s  mode=%s  demand=%d%%" % (q["t"][0], q["mode"], q["demand"])

        # B1
        self.wait_enter("Turn the pot fully COUNTER-CLOCKWISE (minimum; it is a multi-turn pot).", live=t0txt)
        time.sleep(1.0)
        p = b.last_tel()
        rate = len(b.tel(time.monotonic() - 2.0)) / 2.0
        r.check(S, "B1 pot minimum: t0 '--' or < 3 C, telemetry running",
                p and (p["t"][0] is None or p["t"][0] < 3.0) and rate >= 8,
                ["last T: %s" % b.tel()[-1].text, "%.1f lines/s" % rate])

        # B2
        self.wait_enter("Turn the pot SLOWLY up past 40 C, watch the relay. Press Enter when t0 > 42.", live=t0txt)
        p = b.last_tel()
        r.check(S, "B2 t0 > 42 -> mode C", p and p["t"][0] is not None and p["t"][0] > 42 and p["mode"] == "C",
                b.tel()[-1].text)
        self.ask(S, "B2 relay clicked at about 40 C", "Did the relay click at about t0 = 40?")
        self.ask(S, "B2 PWM LED (Red2) dim and brightening", "Is Red2 (PWM LED) glowing dimly and getting brighter as t0 rises?")

        # B3 hysteresis
        self.wait_enter("Turn the pot DOWN slowly to 39.6-39.9 C. Do NOT go below 39.5 "
                        "(if you do, go back above 42 first).", live=t0txt)
        p = b.last_tel()
        in_band = p and p["t"][0] is not None and 39.5 <= p["t"][0] < 40.0
        r.check(S, "B3 t0 in 39.5..40.0 -> still mode C (hysteresis)", in_band and p["mode"] == "C", b.tel()[-1].text)
        self.ask(S, "B3 relay still ON in the hysteresis band", "Is the relay still ON?")
        self.wait_enter("Now go below 39.4 C.", live=t0txt)
        p = b.last_tel()
        r.check(S, "B3 t0 < 39.5 -> mode N", p and p["t"][0] is not None and p["t"][0] < 39.5 and p["mode"] == "N",
                b.tel()[-1].text)
        self.ask(S, "B3 relay turned OFF below 39.5", "Did the relay turn OFF?")

        # B4 sensor fault
        f0 = b.last_tel()["fSensor"]
        self.wait_enter("Turn the pot fully CLOCKWISE (maximum end) until t0 shows '--'.", live=t0txt)
        time.sleep(0.5)
        p = b.last_tel()
        r.check(S, "B4 pot at the end: t0 '--', fSensor increased, maxCh moved",
                p and p["t"][0] is None and p["fSensor"] > f0 and p["maxCh"] not in (None, 0),
                ["fSensor %d -> %d" % (f0, p["fSensor"]), b.tel()[-1].text])
        self.wait_enter("Turn the pot back to the middle (about 20-30 C).", live=t0txt)

        # B5 alarm outputs
        reply = b.send("INJECT_FAULT")[0]
        print("  sent INJECT_FAULT -> %s" % reply)
        self.ask(S, "B5 relay on, 3 beeps then silent, Red1 on, LCD shows ALRM",
                 "Relay ON, buzzer 3 beeps then silent, Red1 ON, LCD shows 'M:ALRM'?")
        reply = b.send("CLEAR_FAULT")[0]
        print("  sent CLEAR_FAULT -> %s" % reply)
        self.ask(S, "B5 CLEAR_FAULT turns Red1 off", "Is Red1 OFF now?")

        # B6 SW4 single press
        n0 = b.last_tel()["nUrgent"]
        self.wait_enter("Press SW4 ONCE (keypad in direct mode), then press Enter.")
        time.sleep(0.5)
        p = b.last_tel()
        r.check(S, "B6 SW4 -> nUrgent +1 exactly, mode A", p["nUrgent"] == n0 + 1 and p["mode"] == "A",
                ["nUrgent %d -> %d" % (n0, p["nUrgent"]), b.tel()[-1].text])
        b.send("CLEAR_FAULT")
        time.sleep(0.3)

        # B7 SW4 twice, second during the beeps
        n0 = b.last_tel()["nUrgent"]
        t_a = time.monotonic()
        self.wait_enter("Press SW4, then press it AGAIN about half a second later (while it beeps). Then Enter.")
        time.sleep(0.5)
        p = b.last_tel()
        gap = b.max_tel_gap_ms(t_a, time.monotonic())
        r.check(S, "B7 two SW4 presses -> nUrgent +2, no telemetry gap > 250 ms",
                p["nUrgent"] == n0 + 2 and gap < TEL_MAX_GAP_MS,
                ["nUrgent %d -> %d" % (n0, p["nUrgent"]), "max T gap %.0f ms" % gap])
        self.ask(S, "B7 beep pattern restarted on the 2nd press", "Did the beep pattern restart on the second press?")
        b.send("CLEAR_FAULT")
        time.sleep(0.6)

        # B8 LCD vs telemetry
        p = b.last_tel()
        mode_text = {"A": "ALRM", "F": "FALT", "C": "COOL", "N": "NORM"}.get(p["mode"], "?")
        print("  telemetry now: mode %s (LCD 'M:%s'), demand %d%%, max CH%s %s C" %
              (p["mode"], mode_text, p["demand"], p["maxCh"], p["maxT"]))
        self.ask(S, "B8 LCD matches telemetry", "Does the LCD show the same mode, demand and max channel/temperature?")

    # ======================================================================
    # SW4 diagnostic: count every urgent event the firmware registers
    # ======================================================================
    def section_sw4(self):
        S = "B-SW4"
        b, r = self.b, self.r
        print("\n=== SW4 diagnostic ===")
        if not self.interactive:
            r.add(S, "SW4 diagnostic", "SKIP", "needs a terminal")
            return
        b.send("CLEAR_FAULT")
        time.sleep(0.5)
        stop = threading.Event()
        events = []
        n_start = b.last_tel()["nUrgent"]

        def watch():
            last = n_start
            clear_at = None
            while not stop.is_set():
                p = b.last_tel()
                now = time.monotonic()
                if p and p["nUrgent"] < last:
                    print("\r      !! board rebooted (counters back to 0) - don't press reset      ")
                    last = p["nUrgent"]
                if p and p["nUrgent"] > last:
                    for _ in range(p["nUrgent"] - last):
                        events.append(now)
                    last = p["nUrgent"]
                    print("\r      event #%d registered (mode %s) - alarm auto-clears in 2 s      "
                          % (len(events), p["mode"]))
                    clear_at = now + 2.0
                if clear_at and now >= clear_at:
                    b.send_raw("CLEAR_FAULT")
                    clear_at = None
                stop.wait(0.05)
        th = threading.Thread(target=watch, daemon=True)
        th.start()
        print("  Do NOT press the STM32 reset button. The script clears every alarm itself.")
        print("  1) Press SW4 firmly, ONE press every ~4 s, about 5 times. Count your presses.")
        print("  2) Then, if you can, touch a jumper wire from header B0 to GND ~5 times instead")
        print("     (one touch every ~4 s). Count those too.")
        try:
            input("  Press Enter when done ")
        finally:
            stop.set()
            th.join()
        b.send("CLEAR_FAULT")
        pressed = input("  How many presses/touches did you make in total? ").strip()
        try:
            pressed_n = int(pressed)
        except ValueError:
            pressed_n = -1
        gaps = ["%.1f s" % (b2 - a) for a, b2 in zip(events, events[1:])]
        st = self.stats()
        r.check(S, "SW4/B0: every press registered once (%d pressed, %d registered)" % (pressed_n, len(events)),
                pressed_n == len(events),
                ["time between registered events: %s" % gaps] +
                [t for t in (st["raw"] if st else []) if "CPU" in t])

    # ======================================================================
    # C. Before / after
    # ======================================================================
    def one_alarm_run(self):
        b = self.b
        b.send("CLEAR_FAULT", timeout=3.0)
        b.send("STATS_RESET", timeout=3.0)
        time.sleep(1.0)
        t_inj = time.monotonic()
        b.send_raw("INJECT_FAULT")
        time.sleep(3.0)
        gap = b.max_tel_gap_ms(t_inj, t_inj + 3.0, edges=False)
        st = self.stats(timeout=4.0)
        return st, gap

    def section_beforeafter(self, build):
        S = "C-" + build
        b, r = self.b, self.r
        print("\n=== C. Before/after measurement on build '%s' ===" % build)
        self.remember_cfg()
        b.send("STRESS 0")
        runs = []
        for i in range(3):
            st, gap = self.one_alarm_run()
            if not st or "ACQ" not in st or "CTRL" not in st:
                r.add(S, "C run %d STATS" % (i + 1), "FAIL", st["raw"] if st else "no ACK STATS")
                continue
            runs.append({"acq": st["ACQ"], "ctrl": st["CTRL"], "cpu_peak": st.get("cpu_peak"),
                         "lat_max": st.get("lat_max"), "tel_gap_ms": round(gap, 1), "raw": st["raw"]})
            print("    run %d: ACQ %s..%s us miss %d | CTRL %s..%s us miss %d | T gap %.0f ms | cpu peak %s"
                  % (i + 1, st["ACQ"]["gap_min"], st["ACQ"]["gap_max"], st["ACQ"]["miss"],
                     st["CTRL"]["gap_min"], st["CTRL"]["gap_max"], st["CTRL"]["miss"], gap, st.get("cpu_peak")))
        # 2nd urgent event during the sequence
        b.send("CLEAR_FAULT", timeout=3.0)
        b.send("STATS_RESET", timeout=3.0)
        time.sleep(0.5)
        b.send_raw("INJECT_FAULT")
        time.sleep(0.5)
        b.send_raw("INJECT_FAULT")
        time.sleep(3.5)
        st2 = self.stats(timeout=4.0)
        b.send("CLEAR_FAULT", timeout=3.0)
        if not runs:
            r.add(S, "C measurement", "FAIL", "no usable runs")
            return
        worst = {
            "acq_gap_min": min(x["acq"]["gap_min"] for x in runs),
            "acq_gap_max": max(x["acq"]["gap_max"] for x in runs),
            "ctrl_gap_min": min(x["ctrl"]["gap_min"] for x in runs),
            "ctrl_gap_max": max(x["ctrl"]["gap_max"] for x in runs),
            "acq_miss": max(x["acq"]["miss"] for x in runs),
            "ctrl_miss": max(x["ctrl"]["miss"] for x in runs),
            "tel_gap_ms": max(x["tel_gap_ms"] for x in runs),
            "cpu_peak": max(x["cpu_peak"] for x in runs if x["cpu_peak"] is not None),
            "second_event_lat_max_us": st2.get("lat_max") if st2 else None,
        }
        blocking_seen = worst["tel_gap_ms"] > 1000
        if (build == "blocking") != blocking_seen:
            r.add(S, "C build matches --build", "FAIL",
                  "--build %s but max telemetry gap %.0f ms - is the right firmware flashed?" % (build, worst["tel_gap_ms"]))
        else:
            r.add(S, "C build matches --build", "PASS", "max telemetry gap %.0f ms" % worst["tel_gap_ms"])
        r.add(S, "C worst of 3 runs recorded", "PASS", json.dumps(worst))
        data = json.loads(BEFORE_AFTER_JSON.read_text()) if BEFORE_AFTER_JSON.exists() else {}
        data[build] = {"date": datetime.datetime.now().isoformat(timespec="seconds"), "worst": worst,
                       "runs": runs, "second_event_stats": st2["raw"] if st2 else None}
        BEFORE_AFTER_JSON.write_text(json.dumps(data, indent=2))
        print("  saved %s" % BEFORE_AFTER_JSON.relative_to(ROOT))
        if "blocking" in data and "state-machine" in data:
            fill_before_after_table(data)


def fill_before_after_table(data):
    before = data["blocking"]["worst"]
    after = data["state-machine"]["worst"]

    def rng(w, k):
        return "%s..%s" % (w[k + "_gap_min"], w[k + "_gap_max"])

    rows = [
        ("ACQ gap min..max (µs)", rng(before, "acq"), rng(after, "acq")),
        ("CTRL gap min..max (µs)", rng(before, "ctrl"), rng(after, "ctrl")),
        ("ACQ / CTRL misses per event", "%d / %d" % (before["acq_miss"], before["ctrl_miss"]),
         "%d / %d" % (after["acq_miss"], after["ctrl_miss"])),
        ("Telemetry gap on host (ms)", "%.0f" % before["tel_gap_ms"], "%.0f" % after["tel_gap_ms"]),
        ("2nd urgent event during sequence: latency (µs)", str(before["second_event_lat_max_us"]),
         str(after["second_event_lat_max_us"])),
        ("CPU peak (%)", str(before["cpu_peak"]), str(after["cpu_peak"])),
    ]
    header = "| Metric during alarm sequence | Before (blocking) | After (state machine) |"
    text = REFACTOR_MD.read_text(encoding="utf-8")
    lines = text.split("\n")
    try:
        i = next(k for k, l in enumerate(lines) if l.strip() == header)
    except StopIteration:
        print("  table header not found in Task3_Refactor.md - not filled")
        return
    j = i + 2
    while j < len(lines) and lines[j].startswith("|"):
        j += 1
    lines[i + 2:j] = ["| %s | %s | %s |" % row for row in rows]
    REFACTOR_MD.write_text("\n".join(lines), encoding="utf-8")
    print("  filled the before/after table in %s" % REFACTOR_MD.relative_to(ROOT))


# --------------------------------------------------------------------------
# Report
# --------------------------------------------------------------------------

def write_report(results, run_sections, log_lines, port):
    DOCS.mkdir(exist_ok=True)
    stored = json.loads(RESULTS_JSON.read_text(encoding="utf-8")) if RESULTS_JSON.exists() else {}
    stamp = datetime.datetime.now().isoformat(timespec="seconds")
    for sec in run_sections:
        items = [i for i in results.items if i["section"] == sec]
        if items:
            stored[sec] = {"date": stamp, "port": port, "items": items}
    RESULTS_JSON.write_text(json.dumps(stored, indent=2), encoding="utf-8")

    titles = {"A": "A. Automatic", "B": "B. Manual (operator)",
              "C-state-machine": "C. Before/after - state-machine build",
              "C-blocking": "C. Before/after - blocking build",
              "B-SW4": "B. SW4 diagnostic"}
    out = ["# Thermal ECU hardware-in-the-loop test report", "",
           "Generated by `tools/hil_test.py`. Each section shows its latest run.", "",
           "| Section | Run | PASS | FAIL | SKIP |", "|---|---|---|---|---|"]
    for sec in sorted(stored):
        items = stored[sec]["items"]
        cnt = {s: sum(1 for i in items if i["status"] == s) for s in ("PASS", "FAIL", "SKIP")}
        out.append("| %s | %s | %d | %d | %d |" % (titles.get(sec, sec), stored[sec]["date"],
                                                   cnt["PASS"], cnt["FAIL"], cnt["SKIP"]))
    for sec in sorted(stored):
        out += ["", "## %s" % titles.get(sec, sec), "", "| Check | Result |", "|---|---|"]
        for i in stored[sec]["items"]:
            out.append("| %s | **%s** |" % (i["name"].replace("|", "/"), i["status"]))
        out += ["", "<details><summary>Evidence</summary>", "", "```"]
        for i in stored[sec]["items"]:
            out.append("[%s] %s" % (i["status"], i["name"]))
            out += ["    " + e for e in i["evidence"] if e]
        out += ["```", "", "</details>"]
    REPORT_MD.write_text("\n".join(out) + "\n", encoding="utf-8")
    with LOG_TXT.open("a", encoding="utf-8") as f:
        f.write("\n===== %s  port %s  sections %s =====\n" % (stamp, port, ",".join(run_sections)))
        f.write("\n".join(log_lines) + "\n")
    print("\nReport: %s   Log: %s" % (REPORT_MD.relative_to(ROOT), LOG_TXT.relative_to(ROOT)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="COM7 on Windows, /dev/ttyUSB0 on Linux/WSL")
    ap.add_argument("--section", default="all",
                    choices=["all", "auto", "alarm", "manual", "beforeafter", "sw4"])
    ap.add_argument("--build", choices=["state-machine", "blocking"], default="state-machine",
                    help="which firmware is flashed (section beforeafter)")
    ap.add_argument("--yes-all", action="store_true", help="skip the y/n questions (SKIP)")
    args = ap.parse_args()

    try:
        board = Board(args.port)
    except serial.SerialException as e:
        sys.exit("Cannot open %s: %s\nClose CLion's Serial Monitor / PuTTY and retry." % (args.port, e))
    results = Results()
    tester = Tester(board, results, args.yes_all)
    sections = []
    time.sleep(1.0)  # collect some telemetry first
    if not board.tel():
        print("WARNING: no telemetry in 1 s - is the board running and the TX/RX DIP switches on?")
    try:
        if args.section in ("all", "auto"):
            sections.append("A")
            tester.section_auto()
        elif args.section == "alarm":
            sections.append("A")
            tester.remember_cfg()
            tester.alarm_uart("A")
        if args.section in ("all", "manual"):
            sections.append("B")
            tester.section_manual()
        if args.section == "sw4":
            sections.append("B-SW4")
            tester.section_sw4()
        if args.section in ("all", "beforeafter"):
            sections.append("C-" + args.build)
            tester.section_beforeafter(args.build)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            tester.restore()
        except Exception as e:  # keep the report even if the board went away
            print("restore failed: %s" % e)
        board.close()
        write_report(results, sections, board.log, args.port)
        for sec in sections:
            items = [i for i in results.items if i["section"] == sec]
            print("%-18s PASS %d  FAIL %d  SKIP %d" % (sec, sum(i["status"] == "PASS" for i in items),
                                                       sum(i["status"] == "FAIL" for i in items),
                                                       sum(i["status"] == "SKIP" for i in items)))


if __name__ == "__main__":
    main()
