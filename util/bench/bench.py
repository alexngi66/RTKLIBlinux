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


def parse_stat_series(stat_path: Path) -> Optional[dict]:
    if not stat_path.exists():
        return None
    ar_ratios = []
    ar_bsrs = []
    ar_ts = []
    rf_ts = []
    rf_jam = []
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
                        wk = int(float(p[1]))
                        tow = float(p[2])
                        ratio = float(p[6])
                        bsr = float(p[8])
                        sp = int(p[15])
                        ar_ts.append(wk * 604800.0 + tow)
                        ar_ratios.append(ratio)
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
                        wk = int(float(p[1]))
                        tow = float(p[2])
                        nb = int(p[3])
                        ep_jam = 0
                        for b in range(nb):
                            idx = 4 + b * 4 + 3
                            if idx < len(p):
                                jv = int(p[idx])
                                max_jam_ind = max(max_jam_ind, jv)
                                ep_jam = max(ep_jam, jv)
                        rf_ts.append(wk * 604800.0 + tow)
                        rf_jam.append(ep_jam)
                    except ValueError:
                        pass
            elif line.startswith("$OBS,"):
                obs_count += 1
    pos_ratios = [v for v in ar_ratios if v > 0]
    pos_bsrs = [v for v in ar_bsrs if v > 0]
    return {
        "summary": {
            "ar_epochs": len(pos_ratios),
            "ar_mean_ratio": round(statistics.mean(pos_ratios), 3) if pos_ratios else 0.0,
            "ar_mean_bsr": round(statistics.mean(pos_bsrs), 5) if pos_bsrs else 0.0,
            "sep_pass": sep_pass,
            "sep_fail": sep_fail,
            "rf_max_jam_ind": max_jam_ind,
            "obs_records": obs_count,
        },
        "ar_ts": ar_ts,
        "ar_ratios": ar_ratios,
        "ar_bsrs": ar_bsrs,
        "rf_ts": rf_ts,
        "rf_jam": rf_jam,
    }


def parse_stat_summary(stat_path: Path) -> Optional[dict]:
    res = parse_stat_series(stat_path)
    return res["summary"] if res else None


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
    traj_pts: list[tuple[float, float, float, float, int, float, float]] = []  # t, e, n, err3d, q, ratio, err2d
    ref_track: list[tuple[float, float, float]] = []  # t, e, n relative to origin_llh
    ppc_good_dist = 0.0
    ppc_tot_dist = 0.0
    n_eval = 0

    origin_llh = ecef_to_llh(*truth_xyz) if truth_xyz is not None else (ref_rows[0]["llh"] if ref_rows else sol[0]["llh"])
    origin_xyz = truth_xyz if truth_xyz is not None else (ref_rows[0]["xyz"] if ref_rows else sol[0]["xyz"])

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
            traj_pts.append((r["t"], e, n, e3, r["q"], r["ratio"], e2))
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
            te, tn, _ = ecef_to_enu(origin_llh, sr["xyz"][0] - origin_xyz[0], sr["xyz"][1] - origin_xyz[1], sr["xyz"][2] - origin_xyz[2])
            re, rn, _ = ecef_to_enu(origin_llh, rr["xyz"][0] - origin_xyz[0], rr["xyz"][1] - origin_xyz[1], rr["xyz"][2] - origin_xyz[2])
            err3d_all.append(e3)
            err2d_all.append(e2)
            err_u_all.append(abs(u))
            traj_pts.append((sr["t"], te, tn, e3, sr["q"], sr["ratio"], e2))
            ref_track.append((rr["t"], re, rn))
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
            te, tn, _ = ecef_to_enu(origin_llh, s1["xyz"][0] - origin_xyz[0], s1["xyz"][1] - origin_xyz[1], s1["xyz"][2] - origin_xyz[2])
            err3d_all.append(e3)
            err2d_all.append(e3)
            err_u_all.append(0.0)
            traj_pts.append((s1["t"], te, tn, e3, s1["q"], s1["ratio"], e3))
            if s1["q"] == 1 and s2["q"] == 1:
                err3d_fix.append(e3)
                err2d_fix.append(e3)
    else:
        for r in sol:
            te, tn, _ = ecef_to_enu(origin_llh, r["xyz"][0] - origin_xyz[0], r["xyz"][1] - origin_xyz[1], r["xyz"][2] - origin_xyz[2])
            traj_pts.append((r["t"], te, tn, 0.0, r["q"], r["ratio"], 0.0))

    n_fix = q_counts.get(1, 0)
    ff_5  = sum(1 for e in err3d_fix if e > 0.05)
    ff_10 = sum(1 for e in err3d_fix if e > 0.10)
    ff_50 = sum(1 for e in err3d_fix if e > 0.50)

    qc_summary = None
    if qc_json_path and qc_json_path.exists():
        qc_summary = json.loads(qc_json_path.read_text(encoding="utf-8"))

    stat_full = parse_stat_series(Path(str(sol_path) + ".stat"))
    stat_summary = stat_full["summary"] if stat_full else None

    def downsample(seq: list, limit: int = 800) -> list:
        if len(seq) <= limit:
            return seq
        step = (len(seq) - 1) / float(limit - 1)
        return [seq[int(round(i * step))] for i in range(limit)]

    ds_traj = downsample(traj_pts, 800)
    ds_ref = downsample(ref_track, 800) if ref_track else []
    cdf_pcts = [i * 2 for i in range(51)]  # 0..100%
    cdf_3d = [round(quantile(err3d_all, p / 100.0), 4) for p in cdf_pcts] if err3d_all else []
    cdf_2d = [round(quantile(err2d_all, p / 100.0), 4) for p in cdf_pcts] if err2d_all else []

    plot_data = {
        "t0": t0,
        "has_err": bool(err3d_all),
        "ts_rel": [round(p[0] - t0, 2) for p in ds_traj],
        "e": [round(p[1], 4) for p in ds_traj],
        "n": [round(p[2], 4) for p in ds_traj],
        "err3d": [round(p[3], 4) for p in ds_traj],
        "err2d": [round(p[6], 4) for p in ds_traj],
        "q": [p[4] for p in ds_traj],
        "ratio": [round(p[5], 2) for p in ds_traj],
        "ref_e": [round(p[1], 4) for p in ds_ref],
        "ref_n": [round(p[2], 4) for p in ds_ref],
        "cdf_pct": cdf_pcts,
        "cdf_3d": cdf_3d,
        "cdf_2d": cdf_2d,
        "ar_ts": [round(t - t0, 2) for t in downsample(stat_full["ar_ts"], 600)] if stat_full and stat_full["ar_ts"] else [],
        "ar_bsr": [round(v, 5) for v in downsample(stat_full["ar_bsrs"], 600)] if stat_full and stat_full["ar_bsrs"] else [],
        "rf_ts": [round(t - t0, 2) for t in downsample(stat_full["rf_ts"], 600)] if stat_full and stat_full["rf_ts"] else [],
        "rf_jam": downsample(stat_full["rf_jam"], 600) if stat_full and stat_full["rf_jam"] else [],
    }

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
        "_plot": plot_data,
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


def load_skygrid_payload(label: str, path: Path) -> Optional[dict]:
    if not path.exists():
        return None
    metrics = ["mean_snr", "mp_rms_m", "completeness_pct", "slip_pct"]
    sums = {m: [[0.0] * 72 for _ in range(18)] for m in metrics}
    cnts = {m: [[0.0] * 72 for _ in range(18)] for m in metrics}
    with path.open("r", newline="", encoding="utf-8", errors="ignore") as f:
        for row in csv.DictReader(f):
            try:
                az = float(row["az_deg"])
                el = float(row["el_deg"])
                w = max(float(row.get("n_obs", 1.0)), 1.0)
            except (KeyError, ValueError):
                continue
            ai = min(max(int(math.floor(az / 5.0)), 0), 71)
            ei = min(max(int(math.floor(el / 5.0)), 0), 17)
            for m in metrics:
                if m not in row:
                    continue
                if m == "mp_rms_m" and float(row.get("n_mp", 1.0)) == 0:
                    continue
                try:
                    val = float(row[m])
                except ValueError:
                    continue
                sums[m][ei][ai] += val * w
                cnts[m][ei][ai] += w
    grids = {}
    for m in metrics:
        g = []
        for ei in range(18):
            row_vals = []
            for ai in range(72):
                c = cnts[m][ei][ai]
                row_vals.append(round(sums[m][ei][ai] / c, 3) if c > 0 else None)
            g.append(row_vals)
        grids[m] = g
    return {"label": label, "grids": grids}


def render_html(results: list[dict], skygrids: Optional[list[dict]] = None) -> str:
    palette = ["#38bdf8", "#34d399", "#fbbf24", "#f87171", "#a78bfa", "#fb923c", "#2dd4bf", "#f472b6"]
    rows_html = []
    for idx, r in enumerate(results):
        col = palette[idx % len(palette)]
        ff_cls = "badge-ok" if r["ff_5cm_cnt"] == 0 else ("badge-warn" if r["ff_10cm_cnt"] == 0 else "badge-err")
        rows_html.append(
            "<tr>"
            f"<td><span class='swatch' style='background:{col}'></span>{html.escape(r['label'])}</td>"
            f"<td>{r['n_sol']}</td>"
            f"<td><strong>{r['fix_pct']:.2f}%</strong></td>"
            f"<td>{r['float_pct']:.2f}%</td>"
            f"<td>{r['ppp_pct']:.2f}%</td>"
            f"<td><span class='badge {ff_cls}'>{r['ff_5cm_cnt']} ({r['ff_5cm_pct']:.2f}%)</span></td>"
            f"<td>{r['ff_10cm_cnt']} ({r['ff_10cm_pct']:.2f}%)</td>"
            f"<td>{r['ff_50cm_cnt']} ({r['ff_50cm_pct']:.2f}%)</td>"
            f"<td>{r['all_le_50cm_pct']:.2f}%</td>"
            f"<td>{r['ttff_s'] if r['ttff_s'] is not None else '-'}</td>"
            f"<td>{r['all_p50_m']:.4f}</td>"
            f"<td>{r['all_p95_m']:.4f}</td>"
            f"<td>{r['all_p99_m']:.4f}</td>"
            f"<td>{r['smooth_p95_m']:.4f}</td>"
            "</tr>"
        )

    stat_rows_html = []
    for r in results:
        st = r.get("stat")
        if not st:
            continue
        stat_rows_html.append(
            "<tr>"
            f"<td>{html.escape(r['label'])}</td>"
            f"<td>{st['ar_epochs']}</td>"
            f"<td>{st['ar_mean_ratio']:.3f}</td>"
            f"<td>{st['ar_mean_bsr']:.5f}</td>"
            f"<td>{st['sep_pass']}/{st['sep_fail']}</td>"
            f"<td>{st['rf_max_jam_ind']}</td>"
            f"<td>{st['obs_records']}</td>"
            "</tr>"
        )
    stat_section = ""
    if stat_rows_html:
        stat_section = (
            "<section class='card'>"
            "<h3>Diagnostic Telemetry ($AR / $RF / $OBS)</h3>"
            "<div class='tbl-wrap'><table><thead><tr>"
            "<th>Run</th><th>AR Epochs</th><th>Mean Ratio</th><th>Mean BSR</th>"
            "<th>Sep Pass/Fail</th><th>Max Jam Ind</th><th>$OBS Records</th>"
            "</tr></thead><tbody>" + "".join(stat_rows_html) + "</tbody></table></div></section>"
        )

    best_fix = max(results, key=lambda x: x["fix_pct"])
    best_ff = min(results, key=lambda x: (x["ff_5cm_pct"], -x["fix_pct"]))
    best_p50 = min(results, key=lambda x: x["all_p50_m"])

    payload = {
        "runs": [
            {
                "label": r["label"],
                "color": palette[i % len(palette)],
                "fix_pct": r["fix_pct"],
                "all_p50_m": r["all_p50_m"],
                "all_p95_m": r["all_p95_m"],
                "plot": r.get("_plot", {}),
            }
            for i, r in enumerate(results)
        ],
        "skygrids": skygrids or [],
    }
    safe_json = json.dumps(payload).replace("<", "\\u003c")

    sky_card = ""
    if skygrids:
        opts = "".join(
            f"<option value='{i}'>{html.escape(sg['label'])}</option>"
            for i, sg in enumerate(skygrids)
        )
        sky_card = f"""
        <section class="card">
          <div class="card-head">
            <h3>Obs-QC Polar Sky Heatmap</h3>
            <div class="controls">
              <select id="skySelect" aria-label="Skygrid dataset">{opts}</select>
              <select id="skyMetric" aria-label="Skygrid metric">
                <option value="mean_snr">Mean SNR (dB-Hz)</option>
                <option value="mp_rms_m">Multipath RMS (m)</option>
                <option value="completeness_pct">Completeness (%)</option>
                <option value="slip_pct">Slip Rate (%)</option>
              </select>
            </div>
          </div>
          <canvas id="cvSky" height="320" aria-label="Polar sky heatmap"></canvas>
        </section>"""

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>RTKLIB Visual Benchmark Dashboard</title>
<style>
:root {{
  color-scheme: dark light;
  --bg: #0b1324; --card: #121e36; --border: #253659; --fg: #e2e8f0;
  --muted: #94a3b8; --accent: #38bdf8; --ok: #10b981; --warn: #f59e0b; --err: #ef4444;
  --grid: rgba(148, 163, 184, 0.16);
}}
html[data-theme="light"] {{
  --bg: #f8fafc; --card: #ffffff; --border: #cbd5e1; --fg: #0f172a;
  --muted: #475569; --accent: #0284c7; --ok: #059669; --warn: #d97706; --err: #dc2626;
  --grid: rgba(71, 85, 105, 0.14);
}}
* {{ box-sizing: border-box; }}
body {{ font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; margin: 0; padding: 20px; background: var(--bg); color: var(--fg); }}
.wrap {{ max-width: 1400px; margin: 0 auto; display: flex; flex-direction: column; gap: 16px; }}
.topbar {{ display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 12px; }}
h1 {{ margin: 0; font-size: 1.35rem; letter-spacing: -0.01em; }}
.sub {{ color: var(--muted); font-size: 0.88rem; margin-top: 2px; }}
.kpis {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 12px; }}
.kpi {{ background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 14px 16px; }}
.kpi .lbl {{ font-size: 0.78rem; text-transform: uppercase; letter-spacing: 0.05em; color: var(--muted); }}
.kpi .val {{ font-size: 1.45rem; font-weight: 700; margin-top: 4px; color: var(--accent); }}
.kpi .note {{ font-size: 0.82rem; color: var(--muted); margin-top: 2px; }}
.card {{ background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 14px 16px; }}
.card-head {{ display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 8px; margin-bottom: 10px; }}
h3 {{ margin: 0 0 10px 0; font-size: 1rem; }}
.card-head h3 {{ margin: 0; }}
.grid2 {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 16px; }}
.controls {{ display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }}
button, select {{ background: var(--bg); color: var(--fg); border: 1px solid var(--border); border-radius: 6px; padding: 5px 10px; font-size: 0.82rem; cursor: pointer; }}
button.pill {{ display: inline-flex; align-items: center; gap: 6px; font-weight: 600; }}
button.pill.off {{ opacity: 0.42; }}
.swatch {{ display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 6px; }}
.tbl-wrap {{ overflow-x: auto; }}
table {{ border-collapse: collapse; width: 100%; font-size: 0.82rem; }}
th, td {{ border-bottom: 1px solid var(--border); padding: 7px 10px; text-align: right; white-space: nowrap; }}
th:first-child, td:first-child {{ text-align: left; font-weight: 600; }}
th {{ color: var(--muted); font-weight: 600; }}
.badge {{ padding: 2px 7px; border-radius: 999px; font-weight: 600; font-size: 0.78rem; }}
.badge-ok {{ background: rgba(16,185,129,0.18); color: var(--ok); }}
.badge-warn {{ background: rgba(245,158,11,0.18); color: var(--warn); }}
.badge-err {{ background: rgba(239,68,68,0.18); color: var(--err); }}
canvas {{ width: 100%; display: block; border-radius: 6px; }}
.tooltip {{ position: fixed; pointer-events: none; background: var(--card); border: 1px solid var(--border); padding: 6px 9px; border-radius: 6px; font-size: 0.78rem; display: none; box-shadow: 0 6px 20px rgba(0,0,0,0.3); z-index: 20; }}
</style>
</head>
<body>
<main class="wrap">
  <header class="topbar">
    <div>
      <h1>RTKLIB Visual Benchmark Dashboard</h1>
      <div class="sub">Interactive A/B accuracy, false-fix integrity, Q-timeline, and GNSS telemetry diagnostics</div>
    </div>
    <div class="controls">
      <div id="runToggles" class="controls"></div>
      <button id="themeBtn" type="button">Toggle Theme</button>
    </div>
  </header>

  <section class="kpis">
    <div class="kpi"><div class="lbl">Evaluated Runs</div><div class="val">{len(results)}</div><div class="note">Total epochs max {max(r['n_sol'] for r in results)}</div></div>
    <div class="kpi"><div class="lbl">Best Fix Rate</div><div class="val">{best_fix['fix_pct']:.2f}%</div><div class="note">{html.escape(best_fix['label'])}</div></div>
    <div class="kpi"><div class="lbl">Lowest False-Fix (&gt;5 cm)</div><div class="val">{best_ff['ff_5cm_pct']:.2f}%</div><div class="note">{html.escape(best_ff['label'])} ({best_ff['ff_5cm_cnt']} epochs)</div></div>
    <div class="kpi"><div class="lbl">Best 3D P50 Error</div><div class="val">{best_p50['all_p50_m']*100:.2f} cm</div><div class="note">{html.escape(best_p50['label'])}</div></div>
  </section>

  <section class="card">
    <h3>Benchmark Scorecard</h3>
    <div class="tbl-wrap"><table>
      <thead><tr>
        <th>Run</th><th>Epochs</th><th>Fix %</th><th>Float %</th><th>PPP %</th>
        <th>False-Fix &gt;5cm</th><th>False-Fix &gt;10cm</th><th>False-Fix &gt;50cm</th>
        <th>&le;50cm %</th><th>TTFF (s)</th><th>3D P50 (m)</th><th>3D P95 (m)</th><th>3D P99 (m)</th><th>Step P95 (m)</th>
      </tr></thead>
      <tbody>{"".join(rows_html)}</tbody>
    </table></div>
  </section>

  <div class="grid2">
    <section class="card">
      <div class="card-head">
        <h3>2D Horizontal Trajectory (East vs. North)</h3>
        <span class="sub">Origin = truth / start (meters)</span>
      </div>
      <canvas id="cvTraj" height="300" aria-label="2D East-North trajectory plot"></canvas>
    </section>

    <section class="card">
      <div class="card-head">
        <h3>Cumulative Error Distribution (CDF)</h3>
        <div class="controls">
          <button id="cdfModeBtn" type="button">Metric: 3D Error</button>
          <button id="cdfScaleBtn" type="button">Scale: Log</button>
        </div>
      </div>
      <canvas id="cvCdf" height="300" aria-label="Error CDF chart"></canvas>
    </section>

    <section class="card">
      <div class="card-head">
        <h3>3D Error &amp; Solution Mode (Q) Timeline</h3>
        <span class="sub">Q=1 Fix (green) | Q=2 Float (amber) | Q=6 PPP (cyan) | Q=4/5 (red)</span>
      </div>
      <canvas id="cvTime" height="300" aria-label="Time-series error and Q status"></canvas>
    </section>

    <section class="card">
      <div class="card-head">
        <h3>AR Ratio, BSR &amp; RF Telemetry</h3>
        <button id="telemBtn" type="button">Show: Ratio</button>
      </div>
      <canvas id="cvTelem" height="300" aria-label="AR Ratio BSR and RF jamming timeline"></canvas>
    </section>
    {sky_card}
  </div>

  {stat_section}
</main>
<div id="tip" class="tooltip"></div>

<script id="benchData" type="application/json">{safe_json}</script>
<script>
(function() {{
  const DATA = JSON.parse(document.getElementById("benchData").textContent);
  const runs = DATA.runs.map((r, i) => ({{ ...r, visible: true, idx: i }}));
  let cdfMetric = "3d";
  let cdfLog = true;
  let telemMode = "ratio"; // ratio | bsr | jam

  const themeBtn = document.getElementById("themeBtn");
  themeBtn.addEventListener("click", () => {{
    const cur = document.documentElement.getAttribute("data-theme");
    const next = cur === "light" ? "dark" : "light";
    document.documentElement.setAttribute("data-theme", next);
    drawAll();
  }});

  const toggleHost = document.getElementById("runToggles");
  runs.forEach(r => {{
    const b = document.createElement("button");
    b.type = "button";
    b.className = "pill";
    b.innerHTML = `<span class="swatch" style="background:${{r.color}}"></span>${{r.label}}`;
    b.addEventListener("click", () => {{
      r.visible = !r.visible;
      b.classList.toggle("off", !r.visible);
      drawAll();
    }});
    toggleHost.appendChild(b);
  }});

  document.getElementById("cdfModeBtn").addEventListener("click", e => {{
    cdfMetric = cdfMetric === "3d" ? "2d" : "3d";
    e.target.textContent = "Metric: " + (cdfMetric === "3d" ? "3D Error" : "2D Error");
    drawCdf();
  }});
  document.getElementById("cdfScaleBtn").addEventListener("click", e => {{
    cdfLog = !cdfLog;
    e.target.textContent = "Scale: " + (cdfLog ? "Log" : "Linear");
    drawCdf();
  }});
  document.getElementById("telemBtn").addEventListener("click", e => {{
    const order = ["ratio", "bsr", "jam"];
    telemMode = order[(order.indexOf(telemMode) + 1) % order.length];
    const lbl = telemMode === "ratio" ? "Ratio" : (telemMode === "bsr" ? "BSR" : "RF Jam Ind");
    e.target.textContent = "Show: " + lbl;
    drawTelem();
  }});
  const skySel = document.getElementById("skySelect");
  const skyMet = document.getElementById("skyMetric");
  if (skySel && skyMet) {{
    skySel.addEventListener("change", drawSky);
    skyMet.addEventListener("change", drawSky);
  }}

  function cssVar(name) {{
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }}
  function prepCanvas(id) {{
    const cv = document.getElementById(id);
    if (!cv) return null;
    const dpr = window.devicePixelRatio || 1;
    const w = cv.clientWidth || 500;
    const h = parseInt(cv.getAttribute("height"), 10) || 300;
    cv.width = Math.round(w * dpr);
    cv.height = Math.round(h * dpr);
    const ctx = cv.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return {{ cv, ctx, w, h }};
  }}
  function niceTicks(min, max, count) {{
    if (max <= min) return [min];
    const span = max - min;
    const step = Math.pow(10, Math.floor(Math.log10(span / count)));
    const err = (span / count) / step;
    const mult = err >= 5 ? 5 : (err >= 2 ? 2 : 1);
    const s = step * mult;
    const out = [];
    for (let v = Math.ceil(min / s) * s; v <= max + 1e-9; v += s) out.push(v);
    return out;
  }}

  function drawTraj() {{
    const C = prepCanvas("cvTraj");
    if (!C) return;
    const {{ ctx, w, h }} = C;
    const pad = {{ l: 52, r: 16, t: 16, b: 34 }};
    let minE = -0.2, maxE = 0.2, minN = -0.2, maxN = 0.2;
    let any = false;
    runs.filter(r => r.visible && r.plot.e && r.plot.e.length).forEach(r => {{
      any = true;
      for (let i = 0; i < r.plot.e.length; i++) {{
        if (r.plot.e[i] < minE) minE = r.plot.e[i];
        if (r.plot.e[i] > maxE) maxE = r.plot.e[i];
        if (r.plot.n[i] < minN) minN = r.plot.n[i];
        if (r.plot.n[i] > maxN) maxN = r.plot.n[i];
      }}
      if (r.plot.ref_e) for (let i = 0; i < r.plot.ref_e.length; i++) {{
        minE = Math.min(minE, r.plot.ref_e[i]); maxE = Math.max(maxE, r.plot.ref_e[i]);
        minN = Math.min(minN, r.plot.ref_n[i]); maxN = Math.max(maxN, r.plot.ref_n[i]);
      }}
    }});
    if (!any) return;
    const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;
    const span = Math.max(maxE - minE, maxN - minN, 0.2) * 1.1;
    const cE = 0.5 * (minE + maxE), cN = 0.5 * (minN + maxN);
    const scale = Math.min(pw, ph) / span;
    const toX = e => pad.l + pw / 2 + (e - cE) * scale;
    const toY = n => pad.t + ph / 2 - (n - cN) * scale;

    ctx.strokeStyle = cssVar("--grid");
    ctx.fillStyle = cssVar("--muted");
    ctx.font = "11px system-ui, sans-serif";
    const e0 = cE - (pw / 2) / scale, e1 = cE + (pw / 2) / scale;
    const n0 = cN - (ph / 2) / scale, n1 = cN + (ph / 2) / scale;
    niceTicks(e0, e1, 5).forEach(t => {{
      const x = toX(t);
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
      ctx.fillText(t.toFixed(1), x - 10, h - pad.b + 14);
    }});
    niceTicks(n0, n1, 5).forEach(t => {{
      const y = toY(t);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
      ctx.fillText(t.toFixed(1), 6, y + 4);
    }});
    ctx.fillText("East (m)", w / 2 - 20, h - 4);

    // Truth crosshair
    const ox = toX(0), oy = toY(0);
    ctx.strokeStyle = cssVar("--muted");
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(ox - 6, oy); ctx.lineTo(ox + 6, oy); ctx.moveTo(ox, oy - 6); ctx.lineTo(ox, oy + 6); ctx.stroke();

    // Reference track if available
    const refRun = runs.find(r => r.plot.ref_e && r.plot.ref_e.length);
    if (refRun) {{
      ctx.strokeStyle = cssVar("--fg");
      ctx.setLineDash([4, 3]);
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      refRun.plot.ref_e.forEach((ev, i) => {{
        const x = toX(ev), y = toY(refRun.plot.ref_n[i]);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }});
      ctx.stroke();
      ctx.setLineDash([]);
    }}

    runs.filter(r => r.visible && r.plot.e && r.plot.e.length).forEach(r => {{
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 1.7;
      ctx.beginPath();
      for (let i = 0; i < r.plot.e.length; i++) {{
        const x = toX(r.plot.e[i]), y = toY(r.plot.n[i]);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }}
      ctx.stroke();
    }});
  }}

  function drawCdf() {{
    const C = prepCanvas("cvCdf");
    if (!C) return;
    const {{ ctx, w, h }} = C;
    const pad = {{ l: 46, r: 16, t: 16, b: 34 }};
    const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;
    const key = cdfMetric === "3d" ? "cdf_3d" : "cdf_2d";
    const vis = runs.filter(r => r.visible && r.plot[key] && r.plot[key].length);
    if (!vis.length) {{
      ctx.fillStyle = cssVar("--muted"); ctx.font = "12px system-ui";
      ctx.fillText("No truth/reference data for CDF", w / 2 - 90, h / 2);
      return;
    }}
    let maxVal = 1.0;
    vis.forEach(r => {{ maxVal = Math.max(maxVal, r.plot[key][r.plot[key].length - 1] || 1.0); }});
    const minLog = -3, maxLog = Math.max(1, Math.ceil(Math.log10(maxVal)));
    const toX = v => cdfLog
      ? pad.l + ((Math.log10(Math.max(v, 0.001)) - minLog) / (maxLog - minLog)) * pw
      : pad.l + Math.min(v / maxVal, 1.0) * pw;
    const toY = pct => pad.t + (1.0 - pct / 100.0) * ph;

    ctx.strokeStyle = cssVar("--grid");
    ctx.fillStyle = cssVar("--muted");
    ctx.font = "11px system-ui";
    [0, 25, 50, 75, 95, 100].forEach(p => {{
      const y = toY(p);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
      ctx.fillText(p + "%", 6, y + 4);
    }});
    if (cdfLog) {{
      for (let e = minLog; e <= maxLog; e++) {{
        const v = Math.pow(10, e);
        const x = toX(v);
        ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
        const lbl = v < 1 ? (v * 100).toFixed(v < 0.01 ? 1 : 0) + "cm" : v + "m";
        ctx.fillText(lbl, x - 12, h - pad.b + 14);
      }}
    }} else {{
      niceTicks(0, maxVal, 5).forEach(v => {{
        const x = toX(v);
        ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
        ctx.fillText(v.toFixed(1) + "m", x - 12, h - pad.b + 14);
      }});
    }}
    [0.05, 0.10, 0.50].forEach((th, idx) => {{
      const x = toX(th);
      if (x >= pad.l && x <= w - pad.r) {{
        ctx.strokeStyle = ["#10b981", "#f59e0b", "#ef4444"][idx];
        ctx.setLineDash([3, 3]);
        ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
        ctx.setLineDash([]);
      }}
    }});

    vis.forEach(r => {{
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      r.plot[key].forEach((v, i) => {{
        const x = toX(v), y = toY(r.plot.cdf_pct[i]);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }});
      ctx.stroke();
    }});
  }}

  function drawTime() {{
    const C = prepCanvas("cvTime");
    if (!C) return;
    const {{ ctx, w, h }} = C;
    const pad = {{ l: 46, r: 16, t: 16, b: 50 }};
    const vis = runs.filter(r => r.visible && r.plot.ts_rel && r.plot.ts_rel.length);
    if (!vis.length) return;
    const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;
    let maxT = 1.0, maxE = 0.5;
    vis.forEach(r => {{
      maxT = Math.max(maxT, r.plot.ts_rel[r.plot.ts_rel.length - 1] || 1);
      if (r.plot.has_err) r.plot.err3d.forEach(e => {{ maxE = Math.max(maxE, Math.min(e, 20.0)); }});
    }});
    const toX = t => pad.l + (t / maxT) * pw;
    const toY = e => pad.t + (1.0 - Math.min(e, maxE) / maxE) * ph;

    ctx.strokeStyle = cssVar("--grid");
    ctx.fillStyle = cssVar("--muted");
    ctx.font = "11px system-ui";
    niceTicks(0, maxE, 4).forEach(v => {{
      const y = toY(v);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
      ctx.fillText(v.toFixed(1) + "m", 4, y + 4);
    }});
    niceTicks(0, maxT, 5).forEach(t => {{
      const x = toX(t);
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
      ctx.fillText(Math.round(t) + "s", x - 10, h - pad.b + 14);
    }});

    vis.forEach((r, idx) => {{
      if (r.plot.has_err) {{
        ctx.strokeStyle = r.color;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        r.plot.ts_rel.forEach((t, i) => {{
          const x = toX(t), y = toY(r.plot.err3d[i]);
          if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
        }});
        ctx.stroke();
      }}
      // Q status ribbon at bottom
      const ry = h - 26 + Math.min(idx, 3) * 5;
      for (let i = 0; i < r.plot.ts_rel.length - 1; i++) {{
        const q = r.plot.q[i];
        ctx.fillStyle = q === 1 ? "#10b981" : (q === 2 ? "#f59e0b" : (q === 6 ? "#38bdf8" : "#ef4444"));
        const x1 = toX(r.plot.ts_rel[i]), x2 = Math.max(x1 + 1, toX(r.plot.ts_rel[i + 1]));
        ctx.fillRect(x1, ry, x2 - x1, 4);
      }}
    }});
  }}

  function drawTelem() {{
    const C = prepCanvas("cvTelem");
    if (!C) return;
    const {{ ctx, w, h }} = C;
    const pad = {{ l: 46, r: 16, t: 16, b: 34 }};
    const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;
    const vis = runs.filter(r => r.visible);
    let maxT = 1.0, minV = 0.0, maxV = 1.0;
    const series = [];
    vis.forEach(r => {{
      let ts = [], ys = [];
      if (telemMode === "ratio") {{ ts = r.plot.ts_rel || []; ys = r.plot.ratio || []; maxV = 10; }}
      else if (telemMode === "bsr") {{ ts = r.plot.ar_ts || []; ys = r.plot.ar_bsr || []; maxV = 1.0; }}
      else {{ ts = r.plot.rf_ts || []; ys = r.plot.rf_jam || []; maxV = 50; }}
      if (ts.length && ys.length) {{
        maxT = Math.max(maxT, ts[ts.length - 1]);
        ys.forEach(v => {{ maxV = Math.max(maxV, Math.min(v, telemMode === "ratio" ? 50 : 255)); }});
        series.push({{ color: r.color, ts, ys }});
      }}
    }});
    if (!series.length) {{
      ctx.fillStyle = cssVar("--muted"); ctx.font = "12px system-ui";
      ctx.fillText("No telemetry records in selected mode (-y 3 .stat optional)", 40, h / 2);
      return;
    }}
    const toX = t => pad.l + (t / maxT) * pw;
    const toY = v => pad.t + (1.0 - Math.min(v, maxV) / maxV) * ph;
    ctx.strokeStyle = cssVar("--grid");
    ctx.fillStyle = cssVar("--muted");
    ctx.font = "11px system-ui";
    niceTicks(minV, maxV, 4).forEach(v => {{
      const y = toY(v);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
      ctx.fillText(v.toFixed(telemMode === "bsr" ? 2 : 0), 6, y + 4);
    }});
    niceTicks(0, maxT, 5).forEach(t => {{
      const x = toX(t);
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, h - pad.b); ctx.stroke();
      ctx.fillText(Math.round(t) + "s", x - 10, h - pad.b + 14);
    }});
    series.forEach(s => {{
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      s.ts.forEach((t, i) => {{
        const x = toX(t), y = toY(s.ys[i]);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }});
      ctx.stroke();
    }});
  }}

  function drawSky() {{
    const C = prepCanvas("cvSky");
    if (!C || !DATA.skygrids.length) return;
    const {{ ctx, w, h }} = C;
    const sg = DATA.skygrids[parseInt(skySel.value, 10) || 0];
    const metric = skyMet.value;
    const g = sg.grids[metric];
    const cx = w / 2, cy = h / 2 + 6, R = Math.min(w, h) * 0.40;
    let vmin = 1e9, vmax = -1e9;
    for (let ei = 0; ei < 18; ei++) for (let ai = 0; ai < 72; ai++) {{
      const v = g[ei][ai];
      if (v !== null) {{ vmin = Math.min(vmin, v); vmax = Math.max(vmax, v); }}
    }}
    if (vmax <= vmin) {{ vmin = 0; vmax = 1; }}
    for (let ei = 0; ei < 18; ei++) {{
      const rOuter = R * (90 - ei * 5) / 90.0;
      const rInner = R * (90 - (ei + 1) * 5) / 90.0;
      for (let ai = 0; ai < 72; ai++) {{
        const v = g[ei][ai];
        if (v === null) continue;
        const frac = Math.max(0, Math.min(1, (v - vmin) / (vmax - vmin)));
        const hue = metric === "mp_rms_m" || metric === "slip_pct" ? (1 - frac) * 120 : frac * 140 + 180;
        ctx.fillStyle = `hsl(${{hue.toFixed(0)}}, 78%, 48%)`;
        const a0 = (ai * 5 - 90) * Math.PI / 180, a1 = ((ai + 1) * 5 - 90) * Math.PI / 180;
        ctx.beginPath();
        ctx.arc(cx, cy, rOuter, a0, a1);
        ctx.arc(cx, cy, rInner, a1, a0, true);
        ctx.closePath();
        ctx.fill();
      }}
    }}
    ctx.strokeStyle = cssVar("--muted");
    ctx.lineWidth = 1;
    [30, 60, 90].forEach(rdeg => {{
      ctx.beginPath(); ctx.arc(cx, cy, R * rdeg / 90, 0, 2 * Math.PI); ctx.stroke();
    }});
    ctx.fillStyle = cssVar("--fg"); ctx.font = "11px system-ui";
    ctx.fillText("N", cx - 4, cy - R - 6);
    ctx.fillText("E", cx + R + 6, cy + 4);
    ctx.fillText("S", cx - 4, cy + R + 13);
    ctx.fillText("W", cx - R - 16, cy + 4);
    ctx.fillStyle = cssVar("--muted");
    ctx.fillText(`Range: ${{vmin.toFixed(2)}} - ${{vmax.toFixed(2)}}`, 10, h - 8);
  }}

  function drawAll() {{ drawTraj(); drawCdf(); drawTime(); drawTelem(); drawSky(); }}
  window.addEventListener("resize", drawAll);
  drawAll();
}})();
</script>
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
    ap.add_argument("--skygrid", action="append", default=[], help="Optional obs_qc *_skygrid.csv (label=path.csv or path.csv) for HTML polar heatmap")
    ap.add_argument("--out-json", type=Path, help="Write JSON results")
    ap.add_argument("--out-md", type=Path, help="Write Markdown table")
    ap.add_argument("--out-html", type=Path, help="Write interactive visual HTML dashboard")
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

    skygrids = []
    for sspec in args.skygrid:
        if "=" in sspec:
            slabel, spath = sspec.split("=", 1)
        else:
            spath = sspec
            slabel = Path(spath).stem
        sg = load_skygrid_payload(slabel, Path(spath))
        if sg:
            skygrids.append(sg)

    md = render_markdown(results)
    print(md)
    if args.out_json:
        clean_results = [{k: v for k, v in r.items() if k != "_plot"} for r in results]
        args.out_json.write_text(json.dumps(clean_results, indent=2), encoding="utf-8")
    if args.out_md:
        args.out_md.write_text(md, encoding="utf-8")
    if args.out_html:
        args.out_html.write_text(render_html(results, skygrids=skygrids), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
