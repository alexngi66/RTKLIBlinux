#!/usr/bin/env python3
"""Linux-native RTKLIB benchmark, false-fix, TTFF, and A/B report suite."""

import argparse
import csv
import datetime
import html
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Optional

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
GPS_EPOCH = datetime.datetime(1980, 1, 6, 0, 0, 0)


def llh_to_ecef(lat_deg: float, lon_deg: float, h: float) -> tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    slat = math.sin(lat)
    clat = math.cos(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * slat * slat)
    return (
        (n + h) * clat * math.cos(lon),
        (n + h) * clat * math.sin(lon),
        (n * (1.0 - WGS84_E2) + h) * slat,
    )


def ecef_to_llh(x: float, y: float, z: float) -> tuple[float, float, float]:
    p = math.hypot(x, y)
    if p < 1e-12:
        return (90.0 if z >= 0 else -90.0, 0.0, abs(z) - WGS84_A * math.sqrt(1.0 - WGS84_E2))
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    for _ in range(8):
        slat = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * slat * slat)
        lat = math.atan2(z + WGS84_E2 * n * slat, p)
    slat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * slat * slat)
    h = p / math.cos(lat) - n
    return (math.degrees(lat), math.degrees(math.atan2(y, x)), h)


def ecef_to_enu(ref_llh: tuple[float, float, float], dx: float, dy: float, dz: float) -> tuple[float, float, float]:
    lat = math.radians(ref_llh[0])
    lon = math.radians(ref_llh[1])
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    e = -so * dx + co * dy
    n = -sl * co * dx - sl * so * dy + cl * dz
    u = cl * co * dx + cl * so * dy + sl * dz
    return (e, n, u)


def parse_gpst_timestamp(tok0: str, tok1: str) -> float:
    if "/" in tok0:
        dt = datetime.datetime.strptime(f"{tok0} {tok1}", "%Y/%m/%d %H:%M:%S.%f")
        return (dt - GPS_EPOCH).total_seconds()
    week = int(float(tok0))
    tow = float(tok1)
    return week * 604800.0 + tow


def read_rtklib_pos(path: Path) -> list[dict]:
    rows = []
    coord_mode = "llh"
    with path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            s = line.strip()
            if not s:
                continue
            if s.startswith("%"):
                if "x-ecef(m)" in s:
                    coord_mode = "xyz"
                elif "latitude(deg)" in s:
                    coord_mode = "llh"
                continue
            parts = s.split()
            if len(parts) < 7:
                continue
            try:
                t = parse_gpst_timestamp(parts[0], parts[1])
                c1, c2, c3 = float(parts[2]), float(parts[3]), float(parts[4])
                q = int(parts[5])
                ns = int(parts[6])
                ratio = float(parts[14]) if len(parts) >= 15 else 0.0
            except ValueError:
                continue
            if coord_mode == "xyz":
                xyz = (c1, c2, c3)
                llh = ecef_to_llh(c1, c2, c3)
            else:
                llh = (c1, c2, c3)
                xyz = llh_to_ecef(c1, c2, c3)
            rows.append({"t": t, "xyz": xyz, "llh": llh, "q": q, "ns": ns, "ratio": ratio})
    rows.sort(key=lambda r: r["t"])
    return rows


def read_reference(path: Path) -> list[dict]:
    if path.suffix.lower() == ".pos":
        return [{"t": r["t"], "xyz": r["xyz"], "llh": r["llh"]} for r in read_rtklib_pos(path)]

    refs = []
    with path.open("r", newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        fields = set(reader.fieldnames or [])
        for row in reader:
            if "GPS TOW (s)" in fields:
                tow = float(row["GPS TOW (s)"])
                week = float(row["GPS Week"]) if "GPS Week" in fields else 0.0
                t = week * 604800.0 + tow
                lat = float(row["Latitude (deg)"])
                lon = float(row["Longitude (deg)"])
                h = float(row["Ellipsoid Height (m)"])
                xyz = llh_to_ecef(lat, lon, h)
                refs.append({"t": t, "xyz": xyz, "llh": (lat, lon, h)})
            else:
                # Generic CSV fallback: look for week/tow or time, lat/lon/h or x/y/z
                t_key = next((k for k in fields if k.lower() in ("gpst", "gps_s", "time", "tow")), None)
                if t_key is None:
                    raise ValueError(f"Unsupported CSV reference schema in {path}: {sorted(fields)}")
                t = float(row[t_key])
                if "GPS Week" in fields or "week" in fields:
                    wk = float(row.get("GPS Week") or row.get("week") or 0.0)
                    t += wk * 604800.0
                if "x" in fields and "y" in fields and "z" in fields:
                    xyz = (float(row["x"]), float(row["y"]), float(row["z"]))
                    llh = ecef_to_llh(*xyz)
                else:
                    lat = float(row.get("lat") or row.get("latitude") or row["Latitude"])
                    lon = float(row.get("lon") or row.get("longitude") or row["Longitude"])
                    h = float(row.get("h") or row.get("height") or row.get("Height") or 0.0)
                    llh = (lat, lon, h)
                    xyz = llh_to_ecef(*llh)
                refs.append({"t": t, "xyz": xyz, "llh": llh})
    refs.sort(key=lambda r: r["t"])
    return refs


def parse_stat_summary(stat_path: Path) -> Optional[dict]:
    if not stat_path.exists():
        return None
    ar_ratios = []
    ar_bsrs = []
    sep_fail = 0
    sep_pass = 0
    max_jam_ind = 0
    obs_count = 0
    with stat_path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("$AR,"):
                p = line.strip().split(",")
                if len(p) >= 16:
                    try:
                        ratio = float(p[6])
                        bsr = float(p[8])
                        sp = int(p[15])
                        if ratio > 0:
                            ar_ratios.append(ratio)
                        if bsr > 0:
                            ar_bsrs.append(bsr)
                        if sp == 1:
                            sep_pass += 1
                        elif sp == 0:
                            sep_fail += 1
                    except ValueError:
                        pass
            elif line.startswith("$RF,"):
                p = line.strip().split(",")
                if len(p) >= 4:
                    try:
                        nb = int(p[3])
                        for b in range(nb):
                            idx = 4 + b * 4 + 3
                            if idx < len(p):
                                max_jam_ind = max(max_jam_ind, int(p[idx]))
                    except ValueError:
                        pass
            elif line.startswith("$OBS,"):
                obs_count += 1
    return {
        "ar_epochs": len(ar_ratios),
        "ar_mean_ratio": round(statistics.mean(ar_ratios), 3) if ar_ratios else 0.0,
        "ar_mean_bsr": round(statistics.mean(ar_bsrs), 5) if ar_bsrs else 0.0,
        "sep_pass": sep_pass,
        "sep_fail": sep_fail,
        "rf_max_jam_ind": max_jam_ind,
        "obs_records": obs_count,
    }


def quantile(vals: list[float], q: float) -> float:
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = (len(s) - 1) * q
    lo = int(math.floor(idx))
    hi = min(lo + 1, len(s) - 1)
    frac = idx - lo
    return s[lo] * (1.0 - frac) + s[hi] * frac


def match_epochs(sol: list[dict], ref: list[dict], tol_s: float) -> list[tuple[dict, dict]]:
    # If ref uses TOW-only (< 604800) while sol uses full week*604800+tow, normalize sol t modulo week
    sol_mod = [(r["t"] % 604800.0, r) for r in sol] if ref and ref[0]["t"] < 604800.0 and sol and sol[0]["t"] >= 604800.0 else [(r["t"], r) for r in sol]
    pairs = []
    j = 0
    for rr in ref:
        rt = rr["t"]
        while j + 1 < len(sol_mod) and abs(sol_mod[j + 1][0] - rt) <= abs(sol_mod[j][0] - rt):
            j += 1
        if j < len(sol_mod) and abs(sol_mod[j][0] - rt) <= tol_s:
            pairs.append((sol_mod[j][1], rr))
    return pairs


def score_solution(
    label: str,
    sol_path: Path,
    truth_xyz: Optional[tuple[float, float, float]] = None,
    ref_rows: Optional[list[dict]] = None,
    bar_sol: Optional[list[dict]] = None,
    bar_length: Optional[float] = None,
    tol_s: float = 0.05,
    qc_json_path: Optional[Path] = None,
) -> dict:
    sol = read_rtklib_pos(sol_path)
    if not sol:
        raise ValueError(f"No valid epochs in {sol_path}")

    n_sol = len(sol)
    q_counts = {q: 0 for q in range(8)}
    for r in sol:
        q_counts[r["q"]] = q_counts.get(r["q"], 0) + 1

    # TTFF & re-fix latency (from sol timeline)
    t0 = sol[0]["t"]
    ttff_s = None
    refix_latencies = []
    gap_start = None
    in_fix = False
    for r in sol:
        if r["q"] == 1:
            if ttff_s is None:
                ttff_s = r["t"] - t0
            if gap_start is not None:
                dt_gap = r["t"] - gap_start
                if dt_gap >= 2.0:
                    refix_latencies.append(dt_gap)
                gap_start = None
            in_fix = True
        else:
            if in_fix and gap_start is None:
                gap_start = r["t"]
            in_fix = False

    # Epoch-to-epoch step smoothness
    step_norms = []
    for k in range(1, n_sol):
        dt = sol[k]["t"] - sol[k - 1]["t"]
        if 0.0 < dt <= 2.5:
            dx = sol[k]["xyz"][0] - sol[k - 1]["xyz"][0]
            dy = sol[k]["xyz"][1] - sol[k - 1]["xyz"][1]
            dz = sol[k]["xyz"][2] - sol[k - 1]["xyz"][2]
            step_norms.append(math.sqrt(dx * dx + dy * dy + dz * dz))

    err3d_all: list[float] = []
    err2d_all: list[float] = []
    err_u_all: list[float] = []
    err3d_fix: list[float] = []
    err2d_fix: list[float] = []
    ppc_good_dist = 0.0
    ppc_tot_dist = 0.0
    n_eval = 0

    if truth_xyz is not None:
        truth_llh = ecef_to_llh(*truth_xyz)
        for r in sol:
            dx = r["xyz"][0] - truth_xyz[0]
            dy = r["xyz"][1] - truth_xyz[1]
            dz = r["xyz"][2] - truth_xyz[2]
            e, n, u = ecef_to_enu(truth_llh, dx, dy, dz)
            e2 = math.hypot(e, n)
            e3 = math.sqrt(dx * dx + dy * dy + dz * dz)
            err3d_all.append(e3)
            err2d_all.append(e2)
            err_u_all.append(abs(u))
            if r["q"] == 1:
                err3d_fix.append(e3)
                err2d_fix.append(e2)
        n_eval = len(sol)
    elif ref_rows is not None:
        pairs = match_epochs(sol, ref_rows, tol_s)
        n_eval = len(pairs)
        prev_ref = None
        for sr, rr in pairs:
            dx = sr["xyz"][0] - rr["xyz"][0]
            dy = sr["xyz"][1] - rr["xyz"][1]
            dz = sr["xyz"][2] - rr["xyz"][2]
            e, n, u = ecef_to_enu(rr["llh"], dx, dy, dz)
            e2 = math.hypot(e, n)
            e3 = math.sqrt(dx * dx + dy * dy + dz * dz)
            err3d_all.append(e3)
            err2d_all.append(e2)
            err_u_all.append(abs(u))
            if sr["q"] == 1:
                err3d_fix.append(e3)
                err2d_fix.append(e2)
            if prev_ref is not None:
                w = math.sqrt(sum((rr["xyz"][k] - prev_ref["xyz"][k]) ** 2 for k in range(3)))
                ppc_tot_dist += w
                if e3 <= 0.50:
                    ppc_good_dist += w
            prev_ref = rr
    elif bar_sol is not None and bar_length is not None:
        pairs = match_epochs(sol, bar_sol, tol_s)
        n_eval = len(pairs)
        for s1, s2 in pairs:
            dist = math.sqrt(sum((s1["xyz"][k] - s2["xyz"][k]) ** 2 for k in range(3)))
            e3 = abs(dist - bar_length)
            err3d_all.append(e3)
            err2d_all.append(e3)
            err_u_all.append(0.0)
            if s1["q"] == 1 and s2["q"] == 1:
                err3d_fix.append(e3)
                err2d_fix.append(e3)

    n_fix = q_counts.get(1, 0)
    ff_5  = sum(1 for e in err3d_fix if e > 0.05)
    ff_10 = sum(1 for e in err3d_fix if e > 0.10)
    ff_50 = sum(1 for e in err3d_fix if e > 0.50)

    qc_summary = None
    if qc_json_path and qc_json_path.exists():
        qc_summary = json.loads(qc_json_path.read_text(encoding="utf-8"))

    stat_summary = parse_stat_summary(Path(str(sol_path) + ".stat"))

    return {
        "label": label,
        "sol_path": str(sol_path),
        "n_sol": n_sol,
        "n_eval": n_eval,
        "fix_pct": round(100.0 * n_fix / n_sol, 2),
        "float_pct": round(100.0 * q_counts.get(2, 0) / n_sol, 2),
        "ppp_pct": round(100.0 * q_counts.get(6, 0) / n_sol, 2),
        "dgps_single_pct": round(100.0 * (q_counts.get(4, 0) + q_counts.get(5, 0)) / n_sol, 2),
        "n_fix": n_fix,
        "ff_5cm_cnt": ff_5,
        "ff_10cm_cnt": ff_10,
        "ff_50cm_cnt": ff_50,
        "ff_5cm_pct": round(100.0 * ff_5 / len(err3d_fix), 3) if err3d_fix else 0.0,
        "ff_10cm_pct": round(100.0 * ff_10 / len(err3d_fix), 3) if err3d_fix else 0.0,
        "ff_50cm_pct": round(100.0 * ff_50 / len(err3d_fix), 3) if err3d_fix else 0.0,
        "all_le_50cm_pct": round(100.0 * sum(1 for e in err3d_all if e <= 0.50) / n_eval, 2) if n_eval else 0.0,
        "ppc_dist_score_pct": round(100.0 * ppc_good_dist / ppc_tot_dist, 2) if ppc_tot_dist > 0 else None,
        "ttff_s": round(ttff_s, 2) if ttff_s is not None else None,
        "refix_p50_s": round(quantile(refix_latencies, 0.50), 2) if refix_latencies else None,
        "refix_p95_s": round(quantile(refix_latencies, 0.95), 2) if refix_latencies else None,
        "smooth_rms_m": round(math.sqrt(sum(s * s for s in step_norms) / len(step_norms)), 4) if step_norms else 0.0,
        "smooth_p95_m": round(quantile(step_norms, 0.95), 4),
        "all_p50_m": round(quantile(err3d_all, 0.50), 4),
        "all_p95_m": round(quantile(err3d_all, 0.95), 4),
        "all_p99_m": round(quantile(err3d_all, 0.99), 4),
        "fix_p50_m": round(quantile(err3d_fix, 0.50), 4) if err3d_fix else None,
        "fix_p95_m": round(quantile(err3d_fix, 0.95), 4) if err3d_fix else None,
        "fix_p99_m": round(quantile(err3d_fix, 0.99), 4) if err3d_fix else None,
        "stat": stat_summary,
        "qc": qc_summary,
    }


def render_markdown(results: list[dict]) -> str:
    lines = [
        "# RTKLIB Benchmark Scorecard",
        "",
        "| Run | Epochs | Fix % | Float % | PPP % | False-Fix >5cm | False-Fix >10cm | False-Fix >50cm | <=50cm % | TTFF (s) | 3D P50 (m) | 3D P95 (m) | 3D P99 (m) | Step P95 (m) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in results:
        lines.append(
            f"| {r['label']} | {r['n_sol']} | {r['fix_pct']:.2f}% | {r['float_pct']:.2f}% | {r['ppp_pct']:.2f}% | "
            f"{r['ff_5cm_cnt']} ({r['ff_5cm_pct']:.2f}%) | {r['ff_10cm_cnt']} ({r['ff_10cm_pct']:.2f}%) | "
            f"{r['ff_50cm_cnt']} ({r['ff_50cm_pct']:.2f}%) | {r['all_le_50cm_pct']:.2f}% | "
            f"{r['ttff_s'] if r['ttff_s'] is not None else '-'} | "
            f"{r['all_p50_m']:.4f} | {r['all_p95_m']:.4f} | {r['all_p99_m']:.4f} | {r['smooth_p95_m']:.4f} |"
        )
    stat_rows = [r for r in results if r.get("stat")]
    if stat_rows:
        lines += [
            "",
            "## Diagnostic Telemetry ($AR / $RF / $OBS)",
            "",
            "| Run | AR Epochs | Mean Ratio | Mean BSR | Sep Pass/Fail | Max Jam Ind | $OBS Records |",
            "|---|---:|---:|---:|---|---:|---:|",
        ]
        for r in stat_rows:
            st = r["stat"]
            lines.append(
                f"| {r['label']} | {st['ar_epochs']} | {st['ar_mean_ratio']:.3f} | {st['ar_mean_bsr']:.5f} | "
                f"{st['sep_pass']}/{st['sep_fail']} | {st['rf_max_jam_ind']} | {st['obs_records']} |"
            )
    return "\n".join(lines) + "\n"


def render_html(results: list[dict]) -> str:
    rows_html = []
    for r in results:
        rows_html.append(
            "<tr>"
            f"<td>{html.escape(r['label'])}</td>"
            f"<td>{r['n_sol']}</td>"
            f"<td>{r['fix_pct']:.2f}%</td>"
            f"<td>{r['float_pct']:.2f}%</td>"
            f"<td>{r['ppp_pct']:.2f}%</td>"
            f"<td>{r['ff_5cm_cnt']} ({r['ff_5cm_pct']:.2f}%)</td>"
            f"<td>{r['ff_10cm_cnt']} ({r['ff_10cm_pct']:.2f}%)</td>"
            f"<td>{r['ff_50cm_cnt']} ({r['ff_50cm_pct']:.2f}%)</td>"
            f"<td>{r['all_le_50cm_pct']:.2f}%</td>"
            f"<td>{r['ttff_s'] if r['ttff_s'] is not None else '-'}</td>"
            f"<td>{r['all_p50_m']:.4f}</td>"
            f"<td>{r['all_p95_m']:.4f}</td>"
            f"<td>{r['all_p99_m']:.4f}</td>"
            "</tr>"
        )
    return f"""<!DOCTYPE html>
<html lang="en">
<head><meta charset="utf-8"><title>RTKLIB Benchmark Report</title>
<style>
body {{ font-family: system-ui, sans-serif; margin: 24px; color: #1a1d21; }}
table {{ border-collapse: collapse; width: 100%; font-size: 13px; }}
th, td {{ border: 1px solid #d0d7de; padding: 6px 10px; text-align: right; }}
th:first-child, td:first-child {{ text-align: left; font-weight: 600; }}
th {{ background: #f6f8fa; }}
</style></head>
<body>
<h2>RTKLIB Benchmark Scorecard</h2>
<table>
<thead><tr>
<th>Run</th><th>Epochs</th><th>Fix %</th><th>Float %</th><th>PPP %</th>
<th>False-Fix &gt;5cm</th><th>False-Fix &gt;10cm</th><th>False-Fix &gt;50cm</th>
<th>&le;50cm %</th><th>TTFF (s)</th><th>3D P50 (m)</th><th>3D P95 (m)</th><th>3D P99 (m)</th>
</tr></thead>
<tbody>{"".join(rows_html)}</tbody>
</table>
</body></html>
"""


def main() -> int:
    ap = argparse.ArgumentParser(description="Score RTKLIB .pos solutions against static, kinematic, or rigid-bar truth")
    ap.add_argument("solutions", nargs="*", help="Solution inputs as label=path.pos or path.pos")
    ap.add_argument("--sol", action="append", default=[], help="Additional solution label=path.pos")
    ap.add_argument("--truth-xyz", help="Static truth ECEF X,Y,Z (m)")
    ap.add_argument("--truth-llh", help="Static truth Lat,Lon,H (deg,deg,m)")
    ap.add_argument("--ref", type=Path, help="Kinematic reference CSV or .pos")
    ap.add_argument("--bar-sol", type=Path, help="Second receiver .pos for rigid-bar baseline check")
    ap.add_argument("--bar-length", type=float, help="Known rigid-bar baseline length L0 (m)")
    ap.add_argument("--tol", type=float, default=0.05, help="Epoch matching tolerance (s)")
    ap.add_argument("--qc", type=Path, help="Optional obs_qc JSON summary")
    ap.add_argument("--out-json", type=Path, help="Write JSON results")
    ap.add_argument("--out-md", type=Path, help="Write Markdown table")
    ap.add_argument("--out-html", type=Path, help="Write HTML report")
    args = ap.parse_args()

    sol_specs = args.sol + args.solutions
    if not sol_specs:
        ap.error("Provide at least one .pos solution")

    truth_xyz = None
    ref_rows = None
    bar_sol = None
    if args.truth_xyz:
        parts = [float(x) for x in args.truth_xyz.split(",")]
        truth_xyz = (parts[0], parts[1], parts[2])
    elif args.truth_llh:
        parts = [float(x) for x in args.truth_llh.split(",")]
        truth_xyz = llh_to_ecef(parts[0], parts[1], parts[2])
    elif args.ref:
        ref_rows = read_reference(args.ref)
    elif args.bar_sol and args.bar_length is not None:
        bar_sol = read_rtklib_pos(args.bar_sol)
    else:
        ap.error("Specify one of --truth-xyz, --truth-llh, --ref, or (--bar-sol and --bar-length)")

    results = []
    for spec in sol_specs:
        if "=" in spec:
            label, path_str = spec.split("=", 1)
        else:
            path_str = spec
            label = Path(path_str).stem
        results.append(
            score_solution(
                label=label,
                sol_path=Path(path_str),
                truth_xyz=truth_xyz,
                ref_rows=ref_rows,
                bar_sol=bar_sol,
                bar_length=args.bar_length,
                tol_s=args.tol,
                qc_json_path=args.qc,
            )
        )

    md = render_markdown(results)
    print(md)
    if args.out_json:
        args.out_json.write_text(json.dumps(results, indent=2), encoding="utf-8")
    if args.out_md:
        args.out_md.write_text(md, encoding="utf-8")
    if args.out_html:
        args.out_html.write_text(render_html(results), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
