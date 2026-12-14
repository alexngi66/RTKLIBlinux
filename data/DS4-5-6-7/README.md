# Combined Walking Dataset (DS4 + DS5 + DS6) — 2026-12-14

> **Scope:** Combined 5 Hz neighborhood walking dataset fulfilling **DS4** (near-wall pauses), **DS5** (under-evergreen canopy), and **DS6** (repeatable loop & parallel passes) from [GNSS_Data_Collection_Plan.pdf](../../plans/GNSS_Data_Collection_Plan.pdf). **DS7** (dual-receiver rigid-bar walk) is **not** included in this capture—only one rover (`ZED-X20P`) walked while `NEO-F9P` (`HPGL1L5 1.40`) logged as a stationary local base.

---

## 1. Files & Quick Metadata

| File | Receiver / Antenna | Size | Span (UTC) | Span (GPST = UTC+18s) | Epochs & Rate | Notes |
|---|---|---:|---|---|---|---|
| `F9PL5 Parking Static base_20261214_0848.ubx` | `NEO-F9P` (`FW HPGL1L5 1.40`) + `ANN-MB1` (Static Base) | 63.5 MB | `08:48:25.8` – `10:04:38.2` | `08:48:43.805` – `10:04:56.207` | 22,863 @ 5 Hz (`0.200 s`) | 0 gaps, 0 bad UBX checksums, static (`max gSpeed = 0.02 m/s`) |
| `X20P 180 walls tree dynamic 2026-12-14_095621_1-serial-COM3.ubx` | `ZED-X20P` (`FW HPG 2.12`) + `ANN-MB2` (Walking Rover) | 74.4 MB | `08:58:37.2` – `10:00:48.2` *(valid 3D)* | `08:58:55.237` – `10:01:06.191` | 18,591 valid `RAWX` (18,534 RINEX) @ 5 Hz | 630 pre-lock indoor-start epochs (`08:56:21–08:58:38` UTC); 87 gaps / 122 missing epochs (`0.65%`) from COM3 drops |
| `timestamp.txt` | Field log | 548 B | `08:59:52` – `09:50` | — | — | Field timestamps are in **UTC** |

### Timezone & Logging Caveats
1. **Filename vs. `timestamp.txt` timezones:** `F9PL5 ... _0848.ubx` and `timestamp.txt` use **UTC**; `X20P ... _095621_...ubx` uses local **CET (UTC+1)** (`09:56:21` CET = `08:56:21` UTC).
2. **Indoor start before moving outdoors (X20P):** The first ~126 s (`08:56:21–08:58:38` UTC, 630 `RXM-RAWX` epochs with `week=0` / `1980-01-06`) occurred because recording was started indoors to verify proper logging before walking outside to `P0` (not due to slow X20P cold-start acquisition). `convbin` skips pre-lock epochs automatically (`rover.obs` starts at `08:58:55.237` GPST). For PPK, start processing at **`-ts 2026/12/14 08:59:50`** (once static on `P0`).
3. **COM3 serial buffer drops (X20P):** 140 truncated UBX frames (`0.35%` of bytes, mostly 2–3 KB `RXM-RAWX`/`NAV-SIG` packets) cause 87 `RAWX` gaps (122 missing epochs, `0.65%`). `convbin` handles these cleanly.
4. **Hardware & Firmware Provenance (`data/monver/`):** Neither capture `.ubx` embeds `UBX-MON-VER` (`NMEA` is cleanly disabled on both), so receiver identities and persistent Flash configs are documented in [`data/monver/README.md`](../monver/README.md) from standalone `UBX-MON-VER` logs: `COM7` base is **`NEO-F9P`** (`FWVER=HPGL1L5 1.40`, `PROTVER=27.40`, `swVersion=EXT CORE 1.00 (8d3640)`, `hwVersion=00190000`) and `COM3` rover is **`ZED-X20P`** (`FWVER=HPG 2.12`, `PROTVER=50.12`, `swVersion=EXT HPG 2.12 (3f1e2d)`, `hwVersion=000B0000`).

---

## 2. Tracked Signals & Messages

- **Base (`F9PL5`):** `G(1C, 5X)`, `E(1X, 5X)`, `C(2I, 5X)`, `R(1C)`, `S(1C)`; QZSS/NavIC disabled.
  - Messages: `RXM-RAWX` (5 Hz), `RXM-SFRBX`, `NAV-PVT` (5 Hz), `NAV-HPPOSLLH` (5 Hz), `NAV-SAT` (1 Hz), `NAV-SIG` (1 Hz), `MON-RF` (1 Hz; `antStatus=2`, `antPower=1`, `jamInd <= 13`).
- **Rover (`X20P`):** `G(1C, 2X, 5X)`, `E(1X, 5X, 6X)`, `C(1X, 5X, 6I)` (`B1I` off), `R(1C, 2C)`, `S(1C)`; QZSS/NavIC disabled.
  - Messages: `RXM-RAWX` (5 Hz), `RXM-SFRBX` (incl. 21,544 GAL E6-B HAS & 12,107 GAL E1-B OSNMA frames), `NAV-PVT` (5 Hz, internal HAS-PPP float active), `NAV-HPPOSLLH` (5 Hz), `NAV-SAT`/`NAV-SIG`/`MON-RF` (1 Hz, `jamInd <= 32`), `RXM-COR` (446), `SEC-OSNMA` (3,858).
- **Cross-receiver DD overlap (`X20P` ↔ `F9PL5`):** `G(1C, 5X)` + `E(1X, 5X)` + `C(5X)` (+ `R(1C)`).
- **Galileo HAS SSR:** `convbin -ssr` extracts **421 GPS** (`1060/1059`) and **421 Galileo** (`1243/1242`) RTCM3 SSR updates covering the walk.

---

## 3. Reference Coordinates

- **Base (`F9PL5` Parking Static) SPP Mean** (22,863 epochs, ~204 m north of `P0`):
  - LLH (WGS84): `47.196749703° N, 8.486859548° E, 481.5990 m`
  - *(Note: `convbin` RINEX header `APPROX POSITION XYZ` is `4294444.5103, 640801.6210, 4657003.4790`, ~5 m from the SPP mean; pass `-l 47.196749703 8.486859548 481.5990` to `rnx2rtkp` or let it use the single-pos average.)*
- **Open-Sky Anchor `P0` (Static PPK `-p 3 -f 3 -sys G,E,C` anchored to base SPP mean):**
  - `P0_start` (`09:00:00–09:03:30` GPST): `47.194867708° N, 8.486228149° E, 475.4521 m`
  - `P0_end` (`09:57:30–10:00:48` GPST): `47.194867746° N, 8.486228177° E, 475.4420 m`
  - **Start-to-end closure:** `(+2.1 mm E, +4.2 mm N, -10.1 mm U)`

---

## 4. Annotated Segment Timeline (UTC & GPST)

All stationary intervals below were verified from `UBX-NAV-PVT` (`median speed < 0.08 m/s`). Approximate `(E, N)` offsets are relative to `P0`.

| Segment | Dataset / Phase | `timestamp.txt` (UTC) | Observed Stationary / Active Span (UTC) | GPST Span (`UTC + 18 s`) | Duration | Approx `(E, N)` from `P0` |
|---|---|---|---|---|---:|---|
| **P0 start** (open sky) | Anchor | `8:59:52` | `08:59:28` – `09:03:37` | `08:59:46` – `09:03:55` | 250 s (4.17 min) | `(0.0, 0.0) m` |
| **P1** (180° wall, 1 m away) | **DS4** (5B, 5C) | `9:04:24` | `09:04:10` – `09:12:56` | `09:04:28` – `09:13:14` | 527 s (8.78 min) | `(+29.5, +8.5) m` |
| **P2** (between 2 walls, 1 m) | **DS4** (5B, 5C) | `9:14:25` | `09:14:09` – `09:22:08` | `09:14:27` – `09:22:26` | 480 s (8.00 min) | `(+75.7, -43.1) m` |
| **Pre-canopy open pause 1** | **DS5** (5A–5C) | *(20 s pause)* | `09:23:57` – `09:24:19` | `09:24:15` – `09:24:37` | 23 s | `(+121.6, +26.0) m` |
| **P3** (under 2 pine trees, 50% sky) | **DS5** (5A–5C) | `9:24:44` | `09:24:33` – `09:32:37` | `09:24:51` – `09:32:55` | 485 s (8.08 min) | `(+124.4, +39.0) m` |
| **Lap 2 — P1** | **DS6** (5A–6B) | `9:34:38` | `09:34:29` – `09:35:38` | `09:34:47` – `09:35:56` | 70 s | `(+29.5, +8.5) m` |
| **Lap 2 — P2** | **DS6** (5A–6B) | `9:37:06` | `09:36:58` – `09:37:41` | `09:37:16` – `09:37:59` | 44 s | `(+75.7, -43.1) m` |
| **Lap 2 — Pre-canopy pause** | **DS6** (5A–6B) | *(unlisted)* | `09:39:32` – `09:40:19` | `09:39:50` – `09:40:37` | 48 s | `(+121.6, +26.0) m` |
| **Lap 2 — P3** *(missing in log)* | **DS6** (5A–6B) | `unknown` | **`09:40:36` – `09:41:16`** | **`09:40:54` – `09:41:34`** | 41 s | `(+124.4, +39.0) m` |
| **Lap 3 — P1** | **DS6** (5A–6B) | `9:43:26` | `09:43:17` – `09:44:03` | `09:43:35` – `09:44:21` | 47 s | `(+29.5, +8.5) m` |
| **Lap 3 — P2** | **DS6** (5A–6B) | `9:45:32` | `09:45:23` – `09:46:00` | `09:45:41` – `09:46:18` | 38 s | `(+75.7, -43.1) m` |
| **Lap 3 — Pre-canopy pause** | **DS6** (5A–6B) | *(unlisted)* | `09:47:54` – `09:48:21` | `09:48:12` – `09:48:39` | 28 s | `(+121.6, +26.0) m` |
| **Lap 3 — P3** | **DS6** (5A–6B) | `9:48:47` | `09:48:37` – `09:49:24` | `09:48:55` – `09:49:42` | 48 s | `(+124.4, +39.0) m` |
| **Parallel passes** (4 passes near P0) | **DS6** (6B swath) | `parallel 9:50` | `09:51:25` – `09:56:45` | `09:51:43` – `09:57:03` | ~5.3 min | 4 back-and-forth passes (~50–90 m long, ~1.4 m spacing; turns at `09:52:43`, `09:54:14`, `09:55:50` UTC) |
| **P0 end** (open sky) | Anchor / Closure | *(end of walk)* | `09:57:23` – `10:00:48` | `09:57:41` – `10:01:06` | 206 s (3.43 min) | `(0.0, 0.0) m` |

---

## 5. Ready-to-Use Commands

### A. Convert to RINEX 3.04, Extract HAS SSR & Run Observable QC (`Phase 4A`)
```bash
mkdir -p /tmp/ds456
./bin/convbin -r ubx -v 3.04 -ro -RCVSTDS -os -od \
  -d /tmp/ds456 -o base.obs -n base.nav -qc /tmp/ds456/base_qc \
  "data/DS4-5-6-7/F9PL5 Parking Static base_20261214_0848.ubx"

./bin/convbin -r ubx -v 3.04 -ro -RCVSTDS -os -od \
  -d /tmp/ds456 -o rover.obs -n rover.nav -qc /tmp/ds456/rover_qc -ssr /tmp/ds456/rover_has.rtcm3 \
  "data/DS4-5-6-7/X20P 180 walls tree dynamic 2026-12-14_095621_1-serial-COM3.ubx"

./util/bench/ubx2pos.py "data/DS4-5-6-7/X20P 180 walls tree dynamic 2026-12-14_095621_1-serial-COM3.ubx" \
  -o /tmp/ds456/x20p_pvt.pos

./util/bench/skyplot.py /tmp/ds456/rover_qc_skygrid.csv \
  --diff /tmp/ds456/base_qc_skygrid.csv --metric mean_snr -o /tmp/ds456/rover_vs_base_snr.png
```

### B. Post-Process PPK (`rnx2rtkp`) & Galileo HAS-PPP Replay
```bash
# Static P0 anchor check (start or end window):
./bin/rnx2rtkp -k data/config/f9p_ppk.conf -p 3 -f 3 -h -t -sys G,E,C \
  -ts 2026/12/14 09:00:00 -te 2026/12/14 09:03:30 \
  -l 47.196749703 8.486859548 481.5990 \
  -o /tmp/ds456/p0_start_static.pos \
  /tmp/ds456/rover.obs /tmp/ds456/base.obs /tmp/ds456/rover.nav /tmp/ds456/base.nav

# Full kinematic PPK walk (start at 08:59:50 GPST to skip indoor-start / walk-in):
./bin/rnx2rtkp -k data/config/f9p_ppk.conf -p 2 -f 3 -c -h -t -sys G,E,C \
  -ts 2026/12/14 08:59:50 \
  -l 47.196749703 8.486859548 481.5990 \
  -o /tmp/ds456/rover_ppk.pos \
  /tmp/ds456/rover.obs /tmp/ds456/base.obs /tmp/ds456/rover.nav /tmp/ds456/base.nav

# Post-processed Galileo HAS-PPP replay (L1+L5, E6-B SSR):
# (Copy app/consapp/rtkrcv/conf/rtk.conf -> /tmp/ds456/has_ppp.conf with
#  pos1-posmode=ppp-kine, pos1-frequency=l1+l5, pos1-ionoopt=est-stec,
#  pos1-tropopt=est-ztd, pos1-sateph=brdc+ssrcom, pos1-navsys=9)
./bin/rnx2rtkp -k /tmp/ds456/has_ppp.conf -t -o /tmp/ds456/rover_has_ppp.pos \
  /tmp/ds456/rover.obs /tmp/ds456/rover.nav /tmp/ds456/rover_has.rtcm3
```

> **Cross-receiver PPK note:** Static `P0` (`-p 3 -f 3 -sys G,E,C`) fixes cleanly and closes `P0_start` vs. `P0_end` within `1 cm`. Full-track kinematic `rnx2rtkp -p 2 -f 3` with `f9p_ppk.conf` stays mostly Float (`Q=2`, elevated LAMBDA `s0` also observed on `data/DS1` 5 Hz `X20P + F9PL5`), whereas `x20p_pvt.pos` (`UBX-NAV-HPPOSLLH` + internal HAS-PPP) provides a smooth `2–5 cm` open-sky trajectory for parallel-swath and canopy diagnostics.
