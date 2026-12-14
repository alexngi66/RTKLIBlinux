# RTKLIB-EX-LINUX Upgrade Report: Baseline to Phase 7 (Phases 1–7 Verification & Replay Results)

This report summarizes the engineering improvements implemented across **Phases 1–7** on top of the `rtklibexplorer` v2.5.1 baseline (`HEAD = 38875383`), targeting the **Europe `u-blox ZED-X20P` (`HPG 2.12`)** all-band platform (`GPS L1/L2C/L5`, `GAL E1/E5a/E6`, `BDS-3 B1C/B2a/B3I`, `GLO G1/G2`), along with quantitative A/B replay results from `DOY 337` (`2026-12-03`), `Corner-HAS` (`2026-12-03/04`), and [DS4-5-6-7](file:///home/alex/github/RTKLIBlinux/data/DS4-5-6-7/README.md) (`2026-12-14`, 5 Hz cross-receiver `ZED-X20P + ZED-F9P-15B` walking capture).

> **Scope note:** Phase 8 (`MON-VER`/`CFG-VALSET` automation, `unicore.c` parity, and hardware-gated MEMS IMU aiding) is excluded per project scope. Live Galileo HAS SL2 phase-bias fixing (`pbias`) and over-the-air Galileo OSNMA cryptographic replay await operational live HAS SL2 broadcasts and GSC OSNMA public-key/Merkle XML provisioning.

---

## 1. Executive Comparison: Baseline vs. Upgraded Engine

| Capability Area | Baseline (`v2.5.1` Sync, `38875383`) | Upgraded Engine (`Phases 1–7` + `DS4-5-6-7` Tuning) | Verified Impact |
| :--- | :--- | :--- | :--- |
| **X20P All-Band & BDS-3 Support** | `MAXPRNCMP = 50` (drops `C56–C61`); `NFREQ = 3` (drops `B1C`, `B3I`, `E6`); hardcoded slot-0 primary; drops `B-CNAV1/2`, `CNAV`, `E6-B` HAS, `E1-B` OSNMA. | `MAXPRNCMP = 63`, canonical `NFREQ = 6`, dynamic `sel_primary_freq()` / `sel_iflc_pair()`, `B-CNAV1/2`, `CNAV`, `E6-B` HAS, `E1-B` OSNMA hooks, `MON-RF`/`RXM-COR`. | `7,235/7,235` multi-GNSS epochs decoded cleanly; BDS IFLC mean error dropped `32.9 m -> 9.94 m` via `B-CNAV1/2` TGDs. |
| **Galileo HAS PPP (`E6-B`)** | No native E6-B HAS decoder, `90 s` SSR timeout, BRDC clock/orbit without native SSR export, no `I/NAV` SSR matching. | `RS(255,32)` HAS MT1 decoder ([gal_has.c](file:///home/alex/github/RTKLIBlinux/src/gal_has.c)), `convbin -ssr`, `300 s` HAS validity + `I/NAV` matching, EGNOS/IONEX/Klobuchar iono priors, multi-band `ND(opt)` IFBs, EWL/WL/NL `ppp_ar.c`. | 3D GPS orbit RMS vs `IGS0OPSULT`: **`1.272 m -> 0.071 m` (18x)**. 2 h `ZIM/PFA` HAS-PPP error: **`5.084 m -> 0.424 m` 2D** (`10.174 m -> 0.491 m` 3D). |
| **RTK Integrity (85 km Baseline)** | No `valpos()` fixed validation, circular `Qb` asymmetry in `LD()`, unguarded `IONOOPT_IFLC` AR, round-robin `excsat`, `holdamb()` covariance collapse. | `LD()` symmetrization, `lambda_ex()` BSR + FF-RT + `nb >= 3` `chi2` gate, `valpos()` fixed carrier validation, `GPS+QZS` vs `GAL+BDS` + LRO/Azimuth separation, `flush_holdamb()`, independent non-ref DD count `>= 3`, `bsr` urban floor. | False `Q=1` fixes on `ZIM200CHE` 85 km replays: **`408–739 -> 0`** across all 4 static/kinematic runs; `100%` fix on `opts1`/`opts2`. |
| **5 Hz Walk: Wall & Canopy (`DS4-5-6-7`)** | Binary outlier checks, `pos2-robust=off`, no TDCP/slip repair, no wall/canopy adaptation (`f9p_ppk` L1+L2 / L1+L5 baselines). | 3-zone IGG-III (code-safe `!code`), velocity-only TDCP, 3-band EWL/WL slip repair, zenith-exempt `env_classify_epoch()`, SNR/NLOS ref scoring, 5 Hz `Qb_s` multipath regularization. | 1 h static-mark false-fix rate (`>5 cm`): **`71.70%` / `78.25%` -> `0.00%` (`0/3,683` epochs)**; overall Q1 (`L1+L5`): **`11.1% -> 47.6%`** (`Swaths 100%`, `P1 wall 100%`, `1.57 cm` 1 h closure). |
| **Field Continuity & Base Outages (`Phase 6`)** | Hard `maxtdiff`/`maxage` cliff dropping straight to SPP (`~0.9 m` ETRF↔ITRF jump and meter-level outages); `udion()` random walk; single-band/F-pair BRDC jumps. | `datum_bridge` `Δr_frame` tracking & slewing, physics-based SSR outage coasting (`600 s`), Hybrid 4-constellation HAS-PPP + GLIDE `IODE` jump absorption, OU (`τ=900 s`) iono + cascaded WL/NL RTK AR. | `DS6` 180 s base outage gap error: **`76.6 cm` -> `48.7 cm`** (`100%` solved vs `160 s` blackout w/o HAS); `DOY 337` fallback step `8.23 m -> 0.39 m`; HAS `PPP-Kine` w/ GLIDE **`-26%` to `-29%`** 2D error. |
| **PNT Resilience (`Phase 7`)** | No L5-only single-freq mode, no automated L1 jamming fallback, no OSNMA authentication or EWSS CAMF decoder. | `pos1-l5only` (`off/on/auto`) w/ `(f_L1/f_L5)²` iono & `ISC/TGD`, `MON-RF` fallback, `gal_osnma.c` SIS ICD v1.1 engine + `pos2-osnma`, `gal_ewss.c` 122-bit CAMF decoder. | `pos1-l5only=on` on `DS4-5-6-7` (zero L1): `82.0–94.2%` open-sky/swath fix with **`0` false fixes**; `pos1-l5only=auto` preserves `84.9–96.0%`. |
| **Regression Suite (`ctest`)** | Baseline CTest suite. | Added `t_phase4`, `t_phase5`, `t_phase6`, `t_phase7` + `util/bench/` (`bench.py`, `skyplot.py`, `ubx2pos.py`) + `obs_qc` (`convbin -qc`). | **74/74 `ctest` passing (`100%`, `8.79 s`)**. |

---

## 2. Phase-by-Phase Architecture & Replays

### Phase 1: ZED-X20P All-Band Architecture (`57ce4f71`)
- **What was built:** Restored `MAXPRNCMP = 63` in [rtklib.h](file:///home/alex/github/RTKLIBlinux/src/rtklib.h) (fixing BeiDou-3 C56–C61 rejection), expanded canonical bands to `NFREQ = 6` (`B1I=0, B2I/B2b=1, B2a=2, B3I=3, B1C=4, B2ab=5`), replaced hardcoded slot-0/1 indexing with `sel_primary_freq()` and `sel_iflc_pair()`, added `bds_tgd()`, implemented **B-CNAV1/2**, **GPS CNAV**, **Galileo E6-B C/NAV HAS** and full **E1-B I/NAV + OSNMA** `decode_rxmsfrbx()` hooks, scoped the BDS GEO `0.5`-cycle shift to legacy `B1I/B2I`, and added `UBX-MON-RF` / `UBX-RXM-COR` decoders in [ublox.c](file:///home/alex/github/RTKLIBlinux/src/rcv/ublox.c).
- **Replay evidence (`2026-12-03_074255` 1 Hz & `103246` 5 Hz):**
  - `convbin` RINEX 3.04 retained `G: 1C/2X/5X`, `R: 1C/2C`, `E: 1X/5X/6X`, `C: 5X/6I/1X` across `7,235` (1 Hz) and `1,615` (5 Hz) epochs.
  - **`35,573 / 35,573`** E6-B HAS pages and **`22,635 / 22,635`** E1-B OSNMA frames passed CRC-24Q; `B-CNAV1` (62 checks) & `B-CNAV2` (58 checks) matched `B3I-D1` orbits within `<= 0.189 m` 3D and `<= 2.05 ns` clock, cutting direct BDS IFLC mean offset from **`32.9 m` to `9.94 m`**.

### Phase 2: Native Galileo HAS PPP, Iono Priors & Multi-Band PPP-AR (`68d11c85`, `229d92d8`)
- **What was built:** `GF(2^8)` systematic `RS(255,32)` HAS MT1 decoder in [gal_has.c](file:///home/alex/github/RTKLIBlinux/src/gal_has.c), live `rtkrcv` SSR ingestion in [rtksvr.c](file:///home/alex/github/RTKLIBlinux/src/rtksvr.c), `convbin -ssr` RTCM3 SSR (`1060/1059/1243/1242`) export in [convrnx.c](file:///home/alex/github/RTKLIBlinux/src/convrnx.c), `300 s` HAS validity + Galileo `I/NAV` matching in [ephemeris.c](file:///home/alex/github/RTKLIBlinux/src/ephemeris.c), hierarchical `ionvtec()` -> `sbsioncorr()` -> `iontec()` -> `ionmodel()` priors and `ND(opt)` per-band IFBs in [ppp.c](file:///home/alex/github/RTKLIBlinux/src/ppp.c), EWL/WL/NL fixing in [ppp_ar.c](file:///home/alex/github/RTKLIBlinux/src/ppp_ar.c), and automatic RTK-to-HAS-PPP outage fallback.
- **Replay evidence (`DOY 337` 2 h `ZED-X20P` vs. Consensus ITRF2020 Truth across `ZIM200CHE` 85 km & `PFA300AUT` 99 km):**
  - GPS 3D orbit RMS vs `IGS0OPSULT`: **`1.272 m` (BRDC) -> `0.071 m` (HAS)**.
  - Galileo `I/NAV` enforcement eliminated the `E16` `IODnav=110` `+47.3 cm` `F/NAV` vs `I/NAV` step.
  - 2 h forward HAS-PPP (`brdc+ssrapc` + `igs20.atx`): **`0.424 m` 2D / `0.491 m` 3D** (`2.65 cm` GPS / `5.04 cm` GAL phase RMS) vs BRDC **`5.084 m` 2D / `10.174 m` 3D**.
  - On `Corner.ubx`, `1,798` EGNOS iono initializations improved `est-stec` convergence (`2.76 m` @ 1 min / `1.11 m` @ 5 min vs `IFLC` `4.20 m` / `1.65 m`).
  - During a simulated 10-min `ZIM200CHE` base outage, `564` fallback `Q=6` epochs bridged smoothly and resumed RTK at `0.343 m` 3D.

### Phase 3: RTK False-Fix Elimination (`cb6bbd7e`)
- **What was built:** `Q` symmetrization in `LD()` & Bootstrapped Success Rate (`lambda_ex()`) in [lambda.c](file:///home/alex/github/RTKLIBlinux/src/lambda.c), `IONOOPT_IFLC` AR guard in `manage_amb_LAMBDA()`, `ddidx()` / `restamb()` alignment, quality-sorted Partial AR, `valpos()` fixed carrier residual/`chi2` gating, `nb >= 3` FF-RT/BSR + ambiguity `chi2` checks, `GPS+QZS` vs `GAL+BDS` `subset_sep_check()`, and `holdamb()` stability gate + `flush_holdamb()` watchdog in [rtkpos.c](file:///home/alex/github/RTKLIBlinux/src/rtkpos.c).
- **Replay evidence (`DOY 337` `ZIM200CHE` 85 km):** Eliminated all false `Q=1` fixes across all four 2-hour `dual-freq` static/kinematic runs (`501 / 561 / 408 / 739` pre-Phase-3 false fixes -> **`0` post-Phase-3**), while retaining **`100.0%` `Q=1`** on short-baseline `opts1`/`opts2`.

### Phase 4 & Phase 5: Telemetry/QC, Adaptive Urban/Canopy Engine & DS4-5-6-7 Refinement (`7d0e193f` + Latest Fixes)
- **What was built in Phase 4 & 5 (`7d0e193f`):** Linux benchmarking suite (`util/bench/{bench.py,ubx2pos.py,skyplot.py}`), `$OBS`/`$RF`/`$AR` telemetry, `obs_qc` ([obs_qc.c](file:///home/alex/github/RTKLIBlinux/src/obs_qc.c)), `zero-base` (`-p 10`) exact calibration (`0.0000` across 11 bins), 3-source satellite quality ([sat_qual.c](file:///home/alex/github/RTKLIBlinux/src/sat_qual.c)), shared 3-zone IGG-III, multi-constellation TDCP, and 3-band EWL/WL slip repair ([robust.c](file:///home/alex/github/RTKLIBlinux/src/robust.c)), `env_classify_epoch()`, LRO/azimuth-interleaved solution separation, and stateless hold validators.
- **Additional bottlenecks uncovered & fixed on `DS4-5-6-7` (18,432 epochs @ 5 Hz, `ZED-X20P` + `ZED-F9P-15B`):**
  1. **`ddres()` code outlier bypass:** `threshadj = 10` previously inflated `maxinno` for `code == 1` too, letting a `-90.3 m` `C29` glitch shift float position by `5 m`. Scoped to `!code`.
  2. **5 Hz `Qb` covariance collapse & unscaled `hold_fail_cnt`:** Added a search-only diagonal floor `Qb_s` (`0.022`/`0.030` cyc) and scaled `max_hfail` to sample interval (`~3 s / |tt|`).
  3. **NLOS reference selection & classifier blind spots:** Updated `sat_qual_ref_score()` to penalize low `SNR` / `nlos_var` (so attenuated NLOS satellites behind a 1 m wall lose ref-sat selection), excluded zenith satellites (`el >= 65°`) from `az_asym` in `env_classify_epoch()` (`100%` `ENV_WALL` detection on `P2`), and updated high-elevation attenuation thresholds (`mean_snr_sv < 40.0 || min_snr_sv < 37.0`).
  4. **TDCP absolute-position collapse (`udpos()`):** Replaced absolute `filter(..., Rt=0.02²)` (which locked initial indoor/corridor SPP errors and oscillated on float→fix steps) with velocity-only `v_tdcp = dr / tt` updates (`> 0.25 m/s` delta).
  5. **Rank-deficient AR (`2 GPS + 2 GAL` -> `nb = 2`) & low-BSR corridor bypass (`P2`):** Required `nb >= 3` and independent non-reference DD geometries `n_indep_sv >= MAX(minfixsats-1, 3)` in `resamb_LAMBDA()`, enforced `bsr >= 0.88` for non-open-sky/small-subset AR, raised `thres >= 3.5` for all `env != ENV_OPENSKY`, and added a `>= 1.0 m` `P_pos` floor to `flush_holdamb()`.

- **Replay Evidence on `DS4-5-6-7` (1-Hour Continuous 5 Hz Walk, `08:59:00–10:00:50` GPST, vs. Fixed-Mode Verified Truth `P0–P3`):**

| Segment / Metric | Baseline `f2_GREC` (`robust=off`) | Baseline `f3_GREC` (`robust=off`) | Refined 1 h Continuous `fix4c_walk_fwd` | Refined Standalone `fix4c` |
| :--- | :---: | :---: | :---: | :---: |
| **Overall Fix Rate** (`n=18,077`) | `31.9%` (`5,762`) | `11.1%` (`2,000`) | **`47.6%` (`8,601`)** | — |
| **`P0s` (open sky + indoor start)** | `93.0%` (`0.24 cm`) | `0.0%` (`41.2 cm` float) | **`100.0%` (`0.93 cm`, `0` FF)** | **`100.0%` (`0.93 cm`, `0` FF)** |
| **`P1` (180° wall, 1 m away)** | `97.7%` (**`21.1 cm`, `1455` FF>10**) | `0.0%` (`69.1 cm` float) | **`100.0%` (`0.73 cm`, `0` FF)** | **`84.9%` (`0.55 cm`, `0` FF)** |
| **`P2` (between two walls, 1 m)** | `48.8%` (**`183.0 cm`, `947` FF>50**) | `41.6%` (**`264.0 cm`, `806` FF>50**) | `0.0%` (`136.2 cm` float, **`0` FF**) | `0.0%` (`916.9 cm` float, **`0` FF**) |
| **`P3` (under 2 pine trees)** | `0.0%` (`223.3 cm` float) | `0.0%` (`17.9 cm` float) | `0.0%` (`53.1 cm` float, **`0` FF**) | **`35.8%` (`2.17 cm`, `0` FF)** |
| **`Swaths` (4 parallel passes)** | `0.0%` | `25.1%` | **`100.0%` (`2,143/2,143`)** | — |
| **`P0e` (open-sky return)** | `0.0%` (`55.6 cm` float) | `24.5%` (`0.31 cm`) | **`92.5%` (`0.71 cm`, `0` FF)** | **`89.2%` (`0.73 cm`, `0` FF)** |
| **Static False Fixes (`>5 cm / >10 cm`)** | **`71.70%` / `65.31%`** | **`78.25%` / `78.25%`** | **`0.00%` / `0.00%`** (`n=3,683`, `max=2.27 cm`) | **`0.00%` / `0.00%`** (`n=4,052`, `max=4.75 cm`) |
| **`P0s -> P0e` Loop Closure** | No end fix | `1` end seg | **`1.57 cm` 2D** (`+1.38 E, +0.76 N, -0.62 U cm`) | — |

### Phase 6: Datum Bridging, SSR Outage Coasting, Hybrid HAS-PPP & Long-Baseline RTK (`e1857f89`)
- **What was built:** Shadow HAS-PPP `datum_dr = r_RTK - r_SSR` tracking & rate-limited slewing (`pos2-datumbridge`), physics-based SSR outage coasting (`satpos_ssr_set_coast()`, `pos2-ssrcoast=on`, `pos2-ssrcoastmax=600 s`) in [ephemeris.c](file:///home/alex/github/RTKLIBlinux/src/ephemeris.c), Hybrid 4-constellation HAS-PPP + GLIDE `IODE` jump absorption (`pos2-hybridppp`, `pos2-glide`) in [ppp.c](file:///home/alex/github/RTKLIBlinux/src/ppp.c), and OU (`τ=900 s`) Gauss–Markov ionosphere + relative `ΔZWD` + cascaded EWL/WL/NL AR (`pos2-longbasear`) in [rtkpos.c](file:///home/alex/github/RTKLIBlinux/src/rtkpos.c).
- **Replay Evidence (`DOY 337`, `Corner-HAS`, & `DS4-5-6-7` Swaths):**
  - `DOY 337` (`ZIM200CHE` 85 km / `PFA300AUT` 99 km): `p50` reduced `-18%` to `-29%`; `DatumBridge` max 1 s step during base outage cut from **`8.229 m -> 0.394 m`**; `SSRCoast` increased solved blackout epochs by **`+33.5%`**; `HAS_PPP_kine_GE` `p50` dropped **`7.110/15.737 m -> 3.736/8.451 m`**; `CornerHAS_GLIDE` 1 s step dropped `0.1158 m -> 0.0995 m`.
  - `DS6` (`Swaths + P0e`, `09:50:18–10:00:48` GPST with `rover_has.rtcm3` and injected base outages, `maxage=10 s`):
    - **60 s outage (`09:53:00–09:54:00`):** `noSSR` failed after 10 s (`49/246` epochs, `29.26 m` median); unbridged HAS `75.4 cm`; **`datumbridge+ssrcoast+hybridppp` achieved `35.6 cm` median (`245/245`, `-52.8%`)**.
    - **180 s outage (`09:53:00–09:56:00`):** `noSSR` blacked out for 160 s (`50/843`); unbridged HAS `76.6 cm`; **Phase 6 enabled achieved `48.7 cm` median (`843/843`, `-36.4%`, `refix = 6.4 s`)**.
    - **HAS `PPP-Kine` (`Swaths + P0e`):** Enabling `hybridppp + glide` cut median 2D error by **`-26.3%`** in `est-stec` (`200.8 cm -> 148.0 cm`) and **`-28.7%`** in `dual-freq` (`100.9 cm -> 71.9 cm`, reaching `18.6 cm` at `09:52`).

### Phase 7: PNT Resilience — L5-Only Fallback, Galileo OSNMA & EWSS (`636b9102`, updated for EWSS ICD 2.3 / CAMF 1.2)
- **What was built:** Runtime `pos1-l5only` (`off | on | auto`) + `(f_L1/f_L5)²` iono/TGD scaling & `UBX-MON-RF` L1-jamming fallback; native C OSNMA state machine (`DSM-PKR`, `DSM-KROOT`, TESLA walkback, `ADKD=0/4/12/2`, `pos2-osnma`) in [gal_osnma.c](file:///home/alex/github/RTKLIBlinux/src/gal_osnma.c); and OS SIS ICD Issue 2.3 (8-part E1-B `SAR/EWSS` + 20-bit column LRC parity) & CAMF Issue 1.2 122-bit EWSS/EWM alert decoder + geo-fencing in [gal_ewss.c](file:///home/alex/github/RTKLIBlinux/src/gal_ewss.c).
- **Replay & Test Evidence:**
  - **`pos1-l5only=on` on `DS4-5-6-7` (without L1):** Achieved **`82.0%` (`1.79 cm`)** on `P0s`, **`12.3%` (`0.66 cm`)** on `P3`, **`94.2%`** on `Swaths`, and **`86.9%` (`1.07 cm`)** on `P0e`, with **`0` false fixes**. `pos1-l5only=auto` preserved `84.9–96.0%` across `P0s/P1/Swaths/P0e`.
  - **OSNMA & EWSS (`t_phase7` + `rover.ubx`):** All synthetic ICD v1.1 `DSM-PKR`/`DSM-KROOT`/TESLA/`ADKD=0` authentication and OS SIS ICD Issue 2.3 8-part `SAR/EWSS` + CAMF Issue 1.2 geo-fencing tests (including `WT=22` ISM non-triggering and LRC corruption rejection) pass in `t_phase7`; `DS4-5-6-7` confirmed clean capture of `12,035` Galileo E1-B `sigId=1` `RXM-SFRBX` frames alongside `21,449` E6-B HAS frames.

---

## 3. Configuration & Build Summary

- Verified tuned cross-receiver PPK profile saved to [data/config/x20p_ppk.conf](file:///home/alex/github/RTKLIBlinux/data/config/x20p_ppk.conf).
- Full build (`make -j$(nproc)`) and regression test suite (`ctest --output-on-failure`) pass **74/74 (`100%`)** after all edits.
