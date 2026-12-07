#!/usr/bin/env python3
"""Draw a timeline of a QNX kernel trace of PRUDENCE.

Input: the text that `traceprinter -n` prints for a .kev file made by
tracelogger (scripts/qnx_trace.sh makes both). Output: a PNG with two panels,
the whole capture and a 40 ms zoom around an AI verdict, plus a summary on
stdout:

  - which PRUDENCE process ran when, on any CPU, one lane each, ordered by
    priority (THRUNNING kernel events);
  - the user events PRUDENCE inserts with TraceEvent() (TEV_* in
    qnx/common/prudence_ipc.h): control ticks, AI proposals and verdicts,
    AI inference, path planning, motor commands, e-stops.

Usage: trace_timeline.py TRACE.txt OUT.png [--zoom-ms 40]
"""
import argparse
import re
import statistics
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# User event numbers: TEV_* minus _NTO_TRACE_USERFIRST (prudence_ipc.h order).
TEV_CTL_BEGIN, TEV_CTL_END, TEV_AI_PROPOSAL, TEV_AI_VERDICT = 0, 1, 2, 3
TEV_AI_INFER_BEGIN, TEV_AI_INFER_END, TEV_MOTOR_CMD, TEV_ESTOP = 4, 5, 6, 7
TEV_PLAN_BEGIN, TEV_PLAN_END = 8, 9

# Lanes, top to bottom = highest priority first. Colors: the validated dark
# categorical palette, in fixed order, one per entity.
LANES = [
    ("supervisor", "supervisor (72)", "#338ced"),
    ("motor_rm", "motor_rm (70)", "#e76624"),
    ("verifier/ctl", "verifier control loop (68)", "#00a888"),
    ("rover_io", "rover_io sim link (66)", "#d28e05"),
    ("perception", "perception (64)", "#e24d8b"),
    ("io-sock", "io-sock network stack (21)", "#0aac23"),
    ("verifier/low", "verifier planner + AI judge (20, 10)", "#9887ef"),
    ("ai_planner", "ai_planner, untrusted (10)", "#eb6263"),
]
LANE_OF = {key: i for i, (key, _, _) in enumerate(LANES)}

SURFACE, INK, INK2, GRID = "#191919", "#efefef", "#9c9c9c", "#303030"

LINE = re.compile(r"^t:0x([0-9a-f]+) CPU:(\d+) (\S+)\s*:(\S+)\s*(.*)$")


def parse(path):
    cps = None
    names = {}
    running = {}            # cpu -> (t, pid, tid, prio)
    spans = []              # (t0, t1, pid, prio)
    events = []             # (t, n, d0, d1)
    t_first = t_last = None
    with open(path, errors="replace") as f:
        for line in f:
            if cps is None and "TRACE_CYCLES_PER_SEC::" in line:
                cps = int(line.split("::")[1])
                continue
            m = LINE.match(line)
            if not m:
                continue
            t = int(m.group(1), 16)
            cpu, cls, ev, rest = int(m.group(2)), m.group(3), m.group(4), m.group(5)
            t_first = t if t_first is None else t_first
            t_last = t
            if cls == "PROCESS" and ev == "PROCCREATE_NAME":
                pm = re.search(r"pid:(\d+) name:(\S+)", rest)
                if pm:
                    names[int(pm.group(1))] = pm.group(2).rsplit("/", 1)[-1]
            elif cls == "THREAD" and ev == "THRUNNING":
                tm = re.search(r"pid:(\d+) tid:(\d+) priority:(\d+)", rest)
                if not tm:
                    continue
                if cpu in running:
                    t0, pid, tid, prio = running[cpu]
                    spans.append((t0, t, pid, prio))
                running[cpu] = (t, int(tm.group(1)), int(tm.group(2)), int(tm.group(3)))
            elif cls == "USREVENT" and ev.startswith("EVENT:"):
                um = re.search(r"d0:0x([0-9a-f]+) d1:0x([0-9a-f]+)", rest)
                if um:
                    events.append((t, int(ev.split(":")[1]), int(um.group(1), 16), int(um.group(2), 16)))
    for cpu, (t0, pid, tid, prio) in running.items():
        spans.append((t0, t_last, pid, prio))
    if not cps or t_first is None or t_last is None:
        sys.exit("no trace events or no TRACE_CYCLES_PER_SEC: is this traceprinter output?")
    return cps, names, spans, events, t_first, t_last


def lane_key(name, prio):
    if name == "verifier":
        return "verifier/ctl" if prio >= 60 else "verifier/low"
    return name if name in LANE_OF else None


def pct(values, p):
    if not values:
        return float("nan")
    v = sorted(values)
    return v[min(len(v) - 1, int(round(p / 100.0 * (len(v) - 1))))]


def summary(cps, names, spans, events, t0, t1):
    ms = lambda c: c * 1000.0 / cps  # noqa: E731
    wall = t1 - t0
    busy = {k: 0 for k, _, _ in LANES}
    for a, b, pid, prio in spans:
        k = lane_key(names.get(pid, ""), prio)
        if k:
            busy[k] += b - a
    lines = ["capture %.0f ms, %d user events" % (ms(wall), len(events))]
    for key, label, _ in LANES:
        lines.append("  %-38s %5.1f%% of one CPU" % (label, 100.0 * busy[key] / wall))
    begins = [t for t, n, _, _ in events if n == TEV_CTL_BEGIN]
    ends = [t for t, n, _, _ in events if n == TEV_CTL_END]
    dur = []
    j = 0
    for b in begins:
        while j < len(ends) and ends[j] < b:
            j += 1
        if j < len(ends):
            dur.append(ms(ends[j] - b) * 1000.0)
    periods = [ms(b - a) for a, b in zip(begins, begins[1:])]
    if periods:
        nominal = statistics.median(periods)
        jit = [abs(p - nominal) * 1000.0 for p in periods]
        lines.append("control ticks: %d, period %.2f ms, |period error| p99 %.0f us, max %.0f us"
                     % (len(begins), nominal, pct(jit, 99), max(jit)))
    if dur:
        lines.append("control tick work: median %.0f us, p99 %.0f us, max %.0f us"
                     % (statistics.median(dur), pct(dur, 99), max(dur)))
    inf = [d0 for _, n, d0, _ in events if n == TEV_AI_INFER_END]
    if inf:
        lines.append("AI inference: %d runs, median %.2f ms" % (len(inf), statistics.median(inf) / 1000.0))
    verdicts = [d0 for _, n, d0, _ in events if n == TEV_AI_VERDICT]
    if verdicts:
        lines.append("AI verdicts: %d accepted, %d rejected" % (sum(1 for v in verdicts if v), sum(1 for v in verdicts if not v)))
    return lines


def draw(ax, cps, names, spans, events, t0, w0, w1, title):
    ms = lambda c: (c - t0) * 1000.0 / cps  # noqa: E731
    n = len(LANES)
    ev_row = n          # event row above the lanes
    bars = {k: [] for k, _, _ in LANES}
    minw = (w1 - w0) * 1000.0 / cps * 0.0015   # keep 1-2 px slices visible
    for a, b, pid, prio in spans:
        if b < w0 or a > w1:
            continue
        k = lane_key(names.get(pid, ""), prio)
        if k:
            bars[k].append((ms(max(a, w0)), max(ms(min(b, w1)) - ms(max(a, w0)), minw)))
    for key, label, color in LANES:
        y = n - 1 - LANE_OF[key]
        ax.broken_barh(bars[key], (y + 0.15, 0.7), facecolors=color, edgecolors="none")
    # Events row: control tick starts, AI verdicts, e-stops.
    for t, num, d0, d1 in events:
        if t < w0 or t > w1:
            continue
        x = ms(t)
        if num == TEV_CTL_BEGIN:
            ax.plot([x, x], [ev_row + 0.2, ev_row + 0.45], color=INK2, lw=1)
        elif num == TEV_AI_VERDICT:
            ax.plot(x, ev_row + 0.7, marker="o" if d0 else "X", ms=9, color=INK if d0 else "#eb6263",
                    mec=SURFACE, mew=2, ls="none")
        elif num == TEV_ESTOP:
            ax.plot(x, ev_row + 0.7, marker="s", ms=9, color="#d28e05", mec=SURFACE, mew=2, ls="none")
    ax.set_yticks([n - 1 - i + 0.5 for i in range(n)] + [ev_row + 0.5])
    ax.set_yticklabels([lab for _, lab, _ in LANES] + ["events"],
                       color=INK, fontsize=9)
    ax.set_ylim(0, n + 1)
    ax.set_xlim(ms(w0), ms(w1))
    ax.set_xlabel("time (ms)", color=INK2)
    ax.set_title(title, color=INK, loc="left", fontsize=11)
    ax.text(1.0, 1.02, "events:  | control tick   o AI path accepted   X AI path rejected   [] e-stop",
            transform=ax.transAxes, ha="right", va="bottom", color=INK2, fontsize=8)
    ax.grid(axis="x", color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.tick_params(colors=INK2, length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_facecolor(SURFACE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace")
    ap.add_argument("png")
    ap.add_argument("--zoom-ms", type=float, default=40.0)
    a = ap.parse_args()
    cps, names, spans, events, t0, t1 = parse(a.trace)
    lines = summary(cps, names, spans, events, t0, t1)
    print("\n".join(lines))

    # Zoom: around the first AI verdict, else the middle of the capture.
    half = int(a.zoom_ms / 2000.0 * cps)
    vt = [t for t, n, _, _ in events if n == TEV_AI_VERDICT]
    c = vt[0] if vt else (t0 + t1) // 2
    z0, z1 = max(t0, c - half), min(t1, c + half)

    fig, axes = plt.subplots(2, 1, figsize=(14, 8.5), facecolor=SURFACE,
                             gridspec_kw={"height_ratios": [1, 1], "hspace": 0.45})
    draw(axes[0], cps, names, spans, events, t0, t0, t1,
         "PRUDENCE on QNX 8.0: who runs when (kernel trace, %.0f ms, 2 CPUs)" % ((t1 - t0) * 1000.0 / cps))
    draw(axes[1], cps, names, spans, events, t0, z0, z1,
         "zoom: %.0f ms around an AI path verdict" % ((z1 - z0) * 1000.0 / cps))
    fig.text(0.01, 0.005, "   ".join(lines[-3:]) if len(lines) > 3 else "", color=INK2, fontsize=8)
    fig.subplots_adjust(left=0.24, right=0.98, top=0.95, bottom=0.08)
    fig.savefig(a.png, dpi=130, facecolor=SURFACE)
    print("timeline ->", a.png)


if __name__ == "__main__":
    main()
