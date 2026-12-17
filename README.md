# RTKLIB-EX-LINUX

A Linux-focused fork of **RTKLIB-EX** (`rtklibexplorer`, based on RTKLIB 2.4.3 / 2.5.x) optimized for multi-constellation, all-band low-cost GNSS receivers (single, dual, triple, and 6-band — especially u-blox `ZED-F9P` / `NEO-F9P` and `ZED-X20P`).

> **Disclaimer:** This software is provided *"AS IS"* without warranties of any kind. Exercise caution before using it in safety-critical or real-time navigation applications.
>
> Recent upgrades (Phases 1–7) were developed with Google Antigravity (`neon` and `hydrogen` models) using European / Swiss multi-GNSS field recordings (`ZED-X20P` `HPG 2.12` and `NEO-F9P` `HPGL1L5 1.40`).

---

## Recent Upgrades Overview (Phases 1–7)

See [doc/upgrade_report.md](doc/upgrade_report.md) for architecture details, baseline-vs-upgraded A/B replay benchmarks, and verification (`74/74` CTest passing).

### Phase 1: All-Band Multi-GNSS & u-blox ZED-X20P Support
- Canonical 6-band frequency architecture (`NFREQ=6`, `MAXPRNCMP=63`, `pos1-frequency=all`, plus `L7/L8` SNR masks and `stats-eratio7/8`) preserving simultaneous legacy and modern bands (e.g., BeiDou `B1I` and `B1C`) without slot collisions.
- Observation-driven band selection (`sel_primary_freq()`, `sel_iflc_pair()`, and per-signal BDS group delays) across `pntpos`, `rtkpos`, and `ppp` for BeiDou-3 `B1C`-only (`B1C/B2a/B3I`), Galileo `E1/E5a/E6` (without `E5b`), GPS `L1/L2C/L5/L1C`, and GLONASS `G1/G2`.
- u-blox `ZED-X20P` `UBX-RXM-SFRBX` decoders for BDS-3 `B-CNAV1` (`B1C`) & `B-CNAV2` (`B2a`) with `Adot`/`ndot` orbit propagation and merged `tgd[0..5]`, Galileo `E6-B` C/NAV HAS pages (`CRC-24Q`), full Galileo `E1-B` I/NAV words + OSNMA/`SAR/EWSS` hooks, and GPS/QZSS `CNAV` (`MT30`/`MT33`); scoped BDS GEO `+0.5`-cycle shift to legacy `B1I/B2I` only; and read-only `UBX-MON-RF` / `UBX-RXM-COR` telemetry.

### Phase 2: Galileo HAS E6-B, Ionospheric Priors & Multi-Band PPP-AR
- Native `GF(2^8)` systematic Reed-Solomon `RS(255,32)` Galileo `E6-B` HAS MT1 decoder ([src/gal_has.c](src/gal_has.c)) for GPS + Galileo orbit, clock (full-set and sub-set), and signal code bias corrections, implemented from the European Union Galileo HAS SIS ICD (Issue 1.0, May 2022) on top of upstream RTKLIB (T. Takasu) and RTKLIB-EX (`rtklibexplorer`).
- Real-time SSR ingestion in `rtkrcv` (`update_ssr()` in [src/rtksvr.c](src/rtksvr.c)) alongside standard RTCM3 SSR streams, and offline RTCM3 SSR export via `convbin -ssr <file>` (`MT 1060/1059` GPS and `1243/1242` Galileo in [src/convrnx.c](src/convrnx.c)) for native `rnx2rtkp` PPP replay.
- HAS `300 s` validity interval support and automatic Galileo `I/NAV` ephemeris selection when matching SSR `IODnav` in `satpos_ssr()`/`seleph()` ([src/ephemeris.c](src/ephemeris.c)), eliminating `F/NAV`-vs-`I/NAV` BGD clock steps.
- Hierarchical ionospheric initialization in [src/ppp.c](src/ppp.c) (`udiono_ppp()`/`model_iono()`): SSR VTEC (`ionvtec()`) → SBAS/EGNOS/WAAS IGP grid (`sbsioncorr()`) → IONEX (`iontec()`) → broadcast Klobuchar (`ionmodel()`) prior to dual-frequency code fallback.
- Expanded per-(constellation, frequency) receiver IFB estimation (`ND(opt) = NSYS * nf` in [src/ppp.c](src/ppp.c)) anchored to each satellite's `sel_iflc_pair()` primary bands so 3rd+ bands (`L5`, `E6`, `B3I`) estimate independent IFBs cleanly.
- Between-satellite `EWL -> WL -> NL` (`lambda()`) PPP ambiguity resolution in [src/ppp_ar.c](src/ppp_ar.c) for both uncombined (`IONOOPT_EST`) and ionosphere-free (`IONOOPT_IFLC`) modes across GPS, Galileo, and BeiDou (gated by SSR phase bias `t0[5]` by default; opt-in `-AR_NOPBIAS` for experimental best-effort fixing without phase biases).
- Automatic RTK-to-HAS-PPP fallback in [src/rtkpos.c](src/rtkpos.c) (`rtk_ppp_fallback()`): switches to HAS-PPP (`Q=6`) seeded from the last RTK position during base station outages (`nr == 0` or `age > pos2-maxage`) whenever `>= 4` rover satellites have valid SSR corrections, and resumes RTK when base data returns.

### Phase 3: RTK Reliability & False-Fix Elimination
- Covariance symmetrization in `LD()` and Teunissen Bootstrapped Success Rate (`BSR`) via `lambda_ex()` in [src/lambda.c](src/lambda.c), plus FF-RT threshold tightening and `nb >= 3` low-BSR / integer ambiguity chi-square rejection in `resamb_LAMBDA()` ([src/rtkpos.c](src/rtkpos.c)).
- Non-integer `IONOOPT_IFLC` AR guard in `manage_amb_LAMBDA()` (skipping IFLC meter-scaled states instead of running integer LAMBDA on them).
- Minimum-variance / highest-elevation DD reference satellite selection in `ddidx()`, direct `ix` mapping in `restamb()`, and quality-sorted Partial AR exclusion in `manage_amb_LAMBDA()` (variance, carrier residual, SNR, rejection history).
- Constellation-split solution separation cross-check (`subset_sep_check()`: `GPS+QZSS` vs `Galileo+BeiDou`) before accepting borderline or un-held fixes.
- Enforced post-fit fixed-solution carrier residual & chi-square validation in `valpos()`, pre-hold stability gating in `relpos()`, `varholdamb` covariance floor (`>= 1e-4`), and `flush_holdamb()` watchdog recovery on persistent post-hold residual failures.

### Phase 4 & 5: Measurement Harness, Adaptive Urban/Canopy Engine & 5 Hz X20P Profile
- Linux-native benchmarking & QC suite in [util/bench/](util/bench/) (`bench.py` interactive HTML dashboard `--out-html` with trajectory/CDF/Q-timeline/`$AR`/`$RF` charts & `--skygrid` embeds, `ubx2pos.py`, `skyplot.py --panel`), raw observable QC via `convbin -qc` ([src/obs_qc.c](src/obs_qc.c)), `$OBS`/`$RF`/`$AR` telemetry at `-y 3` ([src/rtkpos.c](src/rtkpos.c), [src/solution.c](src/solution.c)), zero-baseline calibration (`rnx2rtkp -p 10`), and `rtkplot_qt` `NFREQ=6` slot indexing + `Residual-Skyplot`, `Residual-Heatmap`, and `MP-Heatmap` views.
- Unified 3-source satellite & signal quality model ([src/sat_qual.c](src/sat_qual.c)) combining `igs20.atx` block/clock classes, URA/SISA, online empirical carrier residuals, and `obs->code` noise weighting across `pntpos()`, `rtkpos()`, and `ppp()`, plus NLOS/SNR-aware `sat_qual_ref_score()` reference selection.
- Shared robust primitives in [src/robust.c](src/robust.c): 3-zone IGG-III M-estimator, multi-constellation TDCP/Doppler displacement (`tdcp_delta_pos()`), and 3-band EWL/WL cycle-slip repair (`ewl_wl_repair_sat()`).
- Real-time sky/environment classifier (`env_classify_epoch()`, `env_state_t`) adapting `eratio`, elevation/SNR masks, `holdamb` damping, cross-frequency C/N0 & CMC weighting, and optional common-frequency inter-system DD (`pos1-isdd`).
- Hardened solution-separation integrity (LRO & azimuth-interleaved disjoint-sky `subset_sep_check()` with FDE feedback) and stateless hold validators (`ewl_wl_oneshot_pos()`, TDCP drift guard) driving `flush_holdamb()`.
- Verified 5 Hz cross-receiver PPK profile in [data/config/x20p_ppk.conf](data/config/x20p_ppk.conf) (validated on `ZED-X20P HPG 2.12` + `NEO-F9P HPGL1L5 1.40` / CORS in [data/DS4-5-6-7/](data/DS4-5-6-7/README.md)), paired with `!code`-scoped `ddres()` outlier guards, 5 Hz `Qb_s` ambiguity-search floor, zenith-exempt wall/canopy classification, velocity-only TDCP `udpos()`, and rank-deficient / low-BSR AR gating.

### Phase 6: Continuous Field Positioning & Long-Baseline RTK
- Seamless RTK ↔ HAS-PPP datum bridging (`pos2-datumbridge`, `rtk_ppp_shadow_update()`, `fb_prepare_epoch()`, `rtk_ppp_fallback()`): tracks `r_RTK - r_SSR` from unslewed RTK solutions, updates shadow PPP clocks via `pntpos()`, and rate-limits transition slewing across base outages.
- Physics-based SSR outage coasting (`pos2-ssrcoast`, `pos2-ssrcoastmax=600`, `satpos_ssr_set_coast()` in [src/ephemeris.c](src/ephemeris.c)) with damped orbit/clock extrapolation, `hrclk` decay, and constellation clock-drift variance growth up to `600 s`.
- Hybrid 4-constellation HAS-PPP & GLIDE pass-to-pass mode (`pos2-hybridppp`, `pos2-glide` in [src/ppp.c](src/ppp.c) & [src/pntpos.c](src/pntpos.c)): shared TDCP, 3-band slip repair (`ewl_wl_repair_sat_m()`), centered-median IGG-III, transmission-time `satposs()` BRDC fallback, and GLIDE `IODE` step absorption.
- Long-baseline (10–100 km) RTK optimization (`pos2-longbasear` in [src/rtkpos.c](src/rtkpos.c)): Ornstein–Uhlenbeck (`tau = 900 s`) Gauss–Markov ionosphere in `udion()`, convergence-gated height-aware relative ZWD prior in `ddres()`, cascaded EWL/WL/NL LAMBDA (`cascade_ewl_wl_ar()`), iono-aware PAR, and per-PRN SSR/BRDC fallback.

### Phase 7: PNT Resilience — L5-Only Fallback, Galileo OSNMA & EWSS
- **L5-only positioning & L1-jamming fallback (`pos1-l5only=off|on|auto`):** Scales ionospheric delay and TGD/ISC parameters by `(f_L1 / f_L5)^2` across single/RTK/PPP modes when L1 is denied or degraded, with `UBX-MON-RF` RF-jamming auto-switch.
- **Native C Galileo OSNMA engine ([src/gal_osnma.c](src/gal_osnma.c), `pos2-osnma`):** Implements OSNMA SIS ICD v1.1 `DSM-PKR`, `DSM-KROOT`, TESLA key-chain walkback, and `ADKD=0/4/12/2` I/NAV word authentication hooks from `E1-B` `RXM-SFRBX` frames.
- **Galileo EWSS / EWM alert decoder & geo-fencing ([src/gal_ewss.c](src/gal_ewss.c)):** Compliant with **Galileo OS SIS ICD Issue 2.3** and **EWSS CAMF Specification Issue 1.2** (`E1-B`-gated 8-part × 22-bit `SAR/EWSS` reassembly, `Message Code = 0101` + 20-bit column-wise even-parity LRC, 122-bit CAMF decoding with `B1` ellipse refinement, and counter-clockwise-from-East elliptical geo-fencing).

---

## Building & Installation

### Linux Dependencies (Qt6 GUI + CLI)

```bash
sudo apt install qt6-base-dev qt6-base-dev-tools qt6-serialport-dev qt6-svg-dev linguist-qt6
```
> Note: Without `qt6-svg-dev`, GUI icons will be missing.

Required Qt5/Qt6 modules for GUI targets: `Core`, `Gui`, `Widgets`, `SerialPort`, `Xml`, `Concurrent`, and optionally `WebEngineWidgets`/`WebKitWidgets` (maps) and `LinguistTools` (translations).

### CMake (CLI & Qt GUIs, Linux / Windows)

```bash
mkdir build && cd build
cmake ..
make -j$(nproc)
ctest --output-on-failure
```

Optional `.deb` package build and install:

```bash
cpack -G DEB
sudo dpkg -i rtklib-2.5.0-EXLINUX-Linux.deb
```

Alternatively, build binaries directly into `bin/`:

```bash
cmake -B build
cmake --build build --target rnx2rtkp convbin pos2kml rtkrcv str2str -j$(nproc)
cmake --build build --target rtkconv_qt rtkget_qt rtklaunch_qt rtknavi_qt rtkplot_qt rtkpost_qt srctblbrows_qt strsvr_qt -j$(nproc)
```

### Standalone CLI Make Build (`app/consapp`)

```bash
make -C app/consapp clean
make -C app/consapp                          # build in place
sudo make -C app/consapp install             # install to /usr/local/bin
# or install for local user:
make -C app/consapp install BINDIR="$HOME/.local/bin"
```

### Qt GUIs via `qmake` (`qmake6` / Qt 6.4.2)

Ensure `qmake` is in your `PATH`, then:

```bash
cd app/qtapp
qmake qtapp.pro
make -j$(nproc)
./install_qtapp
```

### Windows (Embarcadero)

- **GUIs:** Build `app/winapp/rtklib_winapp.groupproj`, then run `app/winapp/install_winapp.bat` to install executables and DLLs to `../RTKLIB/bin`.
- **CUIs:** Build `app/consapp/rtklib_consapp.groupproj`, then run `app/consapp/install_consapp.bat` to install executables to `../RTKLIB/bin`.

### Hatanaka RINEX Decompression (`crx2rnx`)

For compressed `.crx` / `.d` RINEX files, `crx2rnx` must be available on your `PATH` (download `CRX2RNX` from https://terras.gsi.go.jp/ja/crx2rnx.html and rename it to `crx2rnx` on Linux).

---

## Configuration Profiles & Legacy Regression Benchmarks

Configuration files are stored in `data/config/`:
- **`data/config/x20p_ppk.conf`** — Tuned 5 Hz urban/canopy cross-receiver PPK profile for `ZED-X20P`.
- **`data/config/f9p_ppk.conf`** — Recommended baseline post-processed RTK (`PPK`) config for typical conditions.
- **`data/config/{septentrio_urban,f9p_urban,trimble_urban}.conf`** — Real-time-compatible urban configs for evaluating the public **PPC-Dataset** and **UrbanNav Tokyo** benchmarks (official scoring as of `2026-08-24`):

| PPC-Dataset | Score | | UrbanNav Tokyo | Score |
| :--- | :---: | | :--- | :---: |
| Nagoya run 1 | `82.2%` | | F9P Odaiba | `83.6%` |
| Nagoya run 2 | `68.3%` | | F9P Shinjuku | `67.5%` |
| Nagoya run 3 | `93.6%` | | Trimble Odaiba | `81.8%` |
| Tokyo run 1 | `84.8%` | | Trimble Shinjuku | `72.1%` |
| Tokyo run 2 | `94.4%` | | **Overall** | **`75.7%`** |
| Tokyo run 3 | `93.3%` | | | |
| **Overall** | **`88.0%`** | | | |
