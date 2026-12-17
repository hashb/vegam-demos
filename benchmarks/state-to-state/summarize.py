"""Summarize results.csv from the state-to-state benchmark into Markdown tables."""

import collections
import csv
import statistics
import sys

SCENARIOS = ["v0.1", "v0.1_a0.1", "v0.3", "v0.3_a0.3", "v0.5_a0.5"]


def pct(values, q):
    values = sorted(values)
    return values[min(len(values) - 1, int(q * len(values)))] if values else float("nan")


def ms(rows):
    return [float(r["compute_us"]) / 1000 for r in rows]


def main(path):
    rows = list(csv.DictReader(open(path)))
    by = collections.defaultdict(dict)
    for r in rows:
        by[(r["scenario"], r["algorithm"], r["boundary"])][r["problem"]] = r

    print("### Solver cost on the same path: moving ends vs rest-to-rest\n")
    print("| States | Solver | Solved, moving / rest | Median ms, moving / rest | p95 ms, moving / rest |")
    print("|---|---|---|---|---|")
    for sc in SCENARIOS:
        for alg in ["TOPPRA", "TOPPRA3"]:
            s, r = by[(sc, alg, "state")], by[(sc, alg, "rest")]
            sok = [x for x in s.values() if x["ok"] == "1"]
            rok = [x for x in r.values() if x["ok"] == "1"]
            print(
                f"| {sc} | {alg} | {len(sok)}/{len(s)} / {len(rok)}/{len(r)} | "
                f"{statistics.median(ms(sok)):.2f} / {statistics.median(ms(rok)):.2f} | "
                f"{pct(ms(sok), 0.95):.2f} / {pct(ms(rok), 0.95):.2f} |"
            )

    print("\n### Ruckig-style states: which path\n")
    print(
        "| States | Ruckig solved | Ruckig median µs | TOPPRA3 on stateToStatePath solved | "
        "TOPPRA3 on Ruckig's path solved | its median ms | its p95 ms | its duration / Ruckig's (median, max) |"
    )
    print("|---|---|---|---|---|---|---|---|")
    for sc in SCENARIOS:
        rk = by[(sc, "Ruckig", "state")]
        rkok = [x for x in rk.values() if x["ok"] == "1"]
        own = by[(sc, "TOPPRA3", "state")]
        ownok = [x for x in own.values() if x["ok"] == "1"]
        rp = by[(sc, "TOPPRA3 on Ruckig path", "state")]
        rpok = [x for x in rp.values() if x["ok"] == "1"]
        ratio = [float(x["duration"]) / float(rk[p]["duration"]) for p, x in rp.items() if x["ok"] == "1"]
        print(
            f"| {sc} | {len(rkok)}/{len(rk)} | {statistics.median([float(x['compute_us']) for x in rkok]):.0f} | "
            f"{len(ownok)}/{len(own)} | {len(rpok)}/{len(rk)} | {statistics.median(ms(rpok)):.2f} | "
            f"{pct(ms(rpok), 0.95):.2f} | {statistics.median(ratio):.4f}, {max(ratio):.4f} |"
        )

    print("\n### Checks on solved moving-end trajectories\n")
    err = max(float(x["state_error"]) for x in rows if x["ok"] == "1" and x["algorithm"] != "Ruckig")
    lim = max(
        max(float(x["v_ratio"]), float(x["a_ratio"]), float(x["j_ratio"]) if "TOPPRA3" in x["algorithm"] else 0)
        for x in rows
        if x["ok"] == "1" and x["algorithm"] != "Ruckig"
    )
    print(f"- Largest end-state error (position, velocity, acceleration): {err:.1e}")
    print(f"- Largest sampled limit ratio: {lim:.5f}")
    print("\n### Why moving-end solves failed (stateToStatePath)\n")
    reasons = collections.Counter()
    for x in rows:
        if x["boundary"] == "state" and x["ok"] != "1" and x["algorithm"] in ("TOPPRA", "TOPPRA3"):
            reasons[(x["algorithm"], x["reason"])] += 1
    print("| Solver | Reason | Count |\n|---|---|---|")
    for (alg, reason), n in sorted(reasons.items()):
        print(f"| {alg} | {reason} | {n} |")
    for alg in ["TOPPRA", "TOPPRA3", "TOPPRA3 on Ruckig path"]:
        f = [
            float(x["compute_us"]) / 1000
            for x in rows
            if x["algorithm"] == alg and x["boundary"] == "state" and x["ok"] != "1"
        ]
        if f:
            print(f"\n{alg}: {len(f)} failed solves, median {statistics.median(f):.1f} ms, p95 {pct(f, 0.95):.1f} ms")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "results.csv")
