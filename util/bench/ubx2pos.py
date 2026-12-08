#!/usr/bin/env python3
"""Convert UBX-NAV-PVT (and optional UBX-NAV-HPPOSLLH) from .ubx logs to RTKLIB .pos format."""

import argparse
import datetime
import math
import struct
import sys
from pathlib import Path

GPS_EPOCH = datetime.datetime(1980, 1, 6, 0, 0, 0)
# GPST - UTC leap seconds (18 s since 2017-01-01)
DEFAULT_LEAP_SEC = 18


def ubx_checksum(payload_with_hdr: bytes) -> tuple[int, int]:
    ck_a = 0
    ck_b = 0
    for b in payload_with_hdr:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return ck_a, ck_b


def utc_to_gpst_week_tow(year: int, month: int, day: int, itow_ms: int, nano: int) -> tuple[int, float]:
    dt_utc = datetime.datetime(year, month, day, 0, 0, 0) + datetime.timedelta(seconds=DEFAULT_LEAP_SEC)
    days = (dt_utc.date() - GPS_EPOCH.date()).days
    week = days // 7
    tow = itow_ms * 1e-3 + nano * 1e-9
    # Handle Saturday-midnight rollover where UTC date lags/leads GPST day near week boundary
    if tow < 0.0:
        tow += 604800.0
        week -= 1
    elif tow >= 604800.0:
        tow -= 604800.0
        week += 1
    return week, tow


def gpst_to_str(week: int, tow: float) -> str:
    dt = GPS_EPOCH + datetime.timedelta(weeks=week, seconds=tow)
    return dt.strftime("%Y/%m/%d %H:%M:%S.") + f"{dt.microsecond // 1000:03d}"


def iter_ubx_frames(path: Path):
    data = path.read_bytes()
    n = len(data)
    i = 0
    while i + 8 <= n:
        if data[i] != 0xB5 or data[i + 1] != 0x62:
            i += 1
            continue
        cls_id = data[i + 2]
        msg_id = data[i + 3]
        length = struct.unpack_from("<H", data, i + 4)[0]
        if i + 8 + length > n:
            break
        ck_a, ck_b = ubx_checksum(data[i + 2 : i + 6 + length])
        if ck_a == data[i + 6 + length] and ck_b == data[i + 7 + length]:
            yield cls_id, msg_id, data[i + 6 : i + 6 + length]
            i += 8 + length
        else:
            i += 2


def parse_ubx_pvt(path: Path) -> list[dict]:
    records = []
    hp_by_itow: dict[int, tuple[float, float, float, float, float]] = {}

    # First pass / inline merge for NAV-HPPOSLLH (0x01 0x14) and NAV-PVT (0x01 0x07)
    raw_frames = list(iter_ubx_frames(path))
    for cls_id, msg_id, p in raw_frames:
        if cls_id == 0x01 and msg_id == 0x14 and len(p) >= 36:
            # NAV-HPPOSLLH: version(1), reserved(2), flags(1), iTOW(U4), lon(I4), lat(I4), height(I4),
            # hMSL(I4), lonHp(I1), latHp(I1), heightHp(I1), hMSLHp(I1), hAcc(U4), vAcc(U4)
            flags = p[3]
            if flags & 0x01:  # invalidLlh
                continue
            itow = struct.unpack_from("<I", p, 4)[0]
            lon, lat, h, _hmsl, lon_hp, lat_hp, h_hp, _hmsl_hp, hacc, vacc = struct.unpack_from(
                "<iiiibbbbII", p, 8
            )
            lon_deg = lon * 1e-7 + lon_hp * 1e-9
            lat_deg = lat * 1e-7 + lat_hp * 1e-9
            h_m = h * 1e-3 + h_hp * 1e-4
            hp_by_itow[itow] = (lat_deg, lon_deg, h_m, hacc * 1e-4, vacc * 1e-4)

    for cls_id, msg_id, p in raw_frames:
        if cls_id != 0x01 or msg_id != 0x07 or len(p) < 92:
            continue
        itow, year, month, day, hour, minute, sec, valid = struct.unpack_from("<IHBBBBBB", p, 0)
        _tacc, nano, fix_type, flags, _flags2, num_sv = struct.unpack_from("<IiBBBB", p, 12)
        lon_i, lat_i, height_i, _hmsl_i, hacc_u, vacc_u = struct.unpack_from("<iiiiII", p, 24)
        if fix_type < 2 or not (valid & 0x03) or month < 1 or month > 12 or day < 1 or day > 31:
            continue

        carr_soln = (flags >> 6) & 0x03
        diff_soln = (flags >> 1) & 0x01
        if carr_soln == 2:
            q = 1  # Fixed
        elif carr_soln == 1:
            q = 2  # Float
        elif diff_soln:
            q = 4  # DGPS / SBAS
        else:
            q = 5  # Single

        lat_deg = lat_i * 1e-7
        lon_deg = lon_i * 1e-7
        h_m = height_i * 1e-3
        sd_h = (hacc_u * 1e-3) / math.sqrt(2.0)
        sd_u = vacc_u * 1e-3
        if itow in hp_by_itow:
            lat_deg, lon_deg, h_m, hp_h, hp_u = hp_by_itow[itow]
            sd_h = hp_h / math.sqrt(2.0)
            sd_u = hp_u

        week, tow = utc_to_gpst_week_tow(year, month, day, itow, nano)
        records.append({
            "week": week,
            "tow": tow,
            "tstr": gpst_to_str(week, tow),
            "lat": lat_deg,
            "lon": lon_deg,
            "h": h_m,
            "q": q,
            "ns": num_sv,
            "sdn": sd_h,
            "sde": sd_h,
            "sdu": sd_u,
        })
    return records


def write_pos(records: list[dict], out_path: Path, src_name: str) -> None:
    with out_path.open("w", encoding="utf-8") as f:
        f.write(f"% program   : ubx2pos.py (UBX-NAV-PVT/HPPOSLLH)\n")
        f.write(f"% inp file  : {src_name}\n")
        f.write(f"% obs start : {records[0]['tstr'] if records else 'N/A'}\n")
        f.write("%  GPST                  latitude(deg) longitude(deg)  height(m)   Q  ns   sdn(m)   sde(m)   sdu(m)  sdne(m)  sdeu(m)  sdun(m) age(s)  ratio\n")
        for r in records:
            f.write(
                f"{r['tstr']}  {r['lat']:13.9f}  {r['lon']:13.9f}  {r['h']:9.4f}  "
                f"{r['q']:2d}  {r['ns']:2d}  {r['sdn']:7.4f}  {r['sde']:7.4f}  {r['sdu']:7.4f}   "
                f"0.0000   0.0000   0.0000   0.00    0.0\n"
            )


def main() -> int:
    ap = argparse.ArgumentParser(description="Convert UBX-NAV-PVT/HPPOSLLH to RTKLIB .pos")
    ap.add_argument("input", type=Path, help="Input .ubx file")
    ap.add_argument("-o", "--output", type=Path, help="Output .pos file (default: <input>.pvt.pos)")
    args = ap.parse_args()

    out = args.output or args.input.with_suffix(".pvt.pos")
    recs = parse_ubx_pvt(args.input)
    if not recs:
        print(f"No valid UBX-NAV-PVT records found in {args.input}", file=sys.stderr)
        return 1
    write_pos(recs, out, str(args.input))
    print(f"Wrote {len(recs)} UBX-NAV-PVT epochs to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
