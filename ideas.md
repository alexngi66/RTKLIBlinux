# RTK Algorithm Improvement Ideas

Notes on potential enhancements to the RTK positioning engine (`src/rtkpos.c`, `src/lambda.c`, `src/ppp.c`, `src/rtklib.h`). All 11 tracks below are mapped into the adjusted **8-phase roadmap** in [`plans/RTKLIB_Major_Upgrade_Plan.md`](plans/RTKLIB_Major_Upgrade_Plan.md) (Phases 1–3 completed; Phases 4–8 active/planned).

---

## 1. Constellation, Signal, and Satellite Quality Weighting *(Target: Phase 4B & Phase 5A)*

**Current gap:**
- `EFACT_GPS`, `EFACT_GAL`, `EFACT_QZS`, and `EFACT_CMP` are all `1.0` in `src/rtklib.h`. Only GLONASS/IRNSS (`1.5`) and SBAS (`3.0`) are downweighted.
- `varerr()` in `src/rtkpos.c` only sees the frequency index `frq` (`eratio[frq]`), not the specific signal/observation code (`obs->code[frq]`).
- Ephemeris/clock URA variance (`var[i]` from `satposs()`) is only used for binary exclusion in `satexclude()`, not in `varerr()`.
- Outlier handling in `ddres()` is binary (`fabs(v[nv]) > maxinno * threshadj`), with no robust downweighting.
- Reference satellite selection in `ddres()` only considers highest elevation (among non-slipping satellites), ignoring SNR, `Lstd`/`Pstd`, lock count, or rejection history.

**Ideas:**
- **Signal/constellation-specific noise factors *(Phase 4B)*:** Differentiate constellations and signal modulations (e.g., Galileo E1/E5a/E5b, GPS L1 C/A vs. L2C/L5, BeiDou-3 MEO vs. GEO/IGSO) in `varerr()` rather than a single flat `EFACT = 1.0`.
- **Include ephemeris URA (`var[i]`) in `varerr()` *(Phase 4B)*:** Scale or include broadcast ephemeris uncertainty (weighted by baseline length if appropriate) instead of ignoring it after `satexclude()`.
- **Robust adaptive weighting (M-estimation / IGG-III) *(Phase 5A — shared across RTK/PPP/SPP)*:** Smoothly inflate measurement variance `R` for satellites with elevated standardized residuals instead of binary accept/reject.
- **Quality-aware DD reference satellite selection *(Phase 4B)*:** Rank candidate reference satellites by a composite score (elevation, rover/base SNR, lock count, `Lstd`/`Pstd`, absence of half-cycle/slip/rejection flags, hardware tier) rather than elevation alone.

---

## 2. Open-Sky vs. Obstructed Environment Detection & Adaptive Tuning *(Target: Phase 5B)*

**Current gap:**
- No environment classification exists; all masks (`elmin`, `elmaskar`, `snrmask`), `eratio`, process noise (`prn`), `maxinno`, and AR/hold parameters are static.
- `manage_amb_LAMBDA()` only adapts the AR ratio threshold by the number of ambiguity pairs (`nb` via `ar_poly_coeffs`) and uses reactive heuristics (`excsat`, `arfilter`).

**Ideas:**
- **Epoch-level sky/multipath state estimator:** Compute an environment score (e.g., open-sky, moderate/foliage, urban/obstructed) using observables such as:
  - Mean and spread of C/N0 (SNR) across high-elevation satellites and fraction of low-SNR signals
  - Code-minus-carrier (or geometry-free) multipath RMS / code innovation RMS
  - Cycle-slip frequency and outlier rejection rate
  - Satellite count / PDOP / geometry
- **Adaptive algorithm tuning based on environment score:**
  - **Open sky:** Tighter phase/code weighting, normal `eratio`, standard `minfix`, allow `ARMODE_FIXHOLD`.
  - **Obstructed / high multipath:** Inflate code variance (higher effective `eratio`), raise `elmaskar` / SNR thresholds for AR, tighten `thresar` or require higher `minfix`, and suppress or relax `holdamb()` (`varholdamb`) to avoid locking in false fixes.
  - **Dynamics / process noise:** Adjust `prn[3..4]` or fallback behavior when phase lock is unstable.

---

## 3. Multi-Subset Solution Cross-Validation (Solution Separation) *(Phase 3 Done; Remaining: Phase 5C)*

**Status (Partially Implemented in Phase 3 — `src/rtkpos.c`):**
- `valpos()` now enforces fixed-solution carrier residual (`> 4.5 cm` & `> thres * σ`) and normalized fixed-vs-float chi-square checks (returning `0` on failure).
- `subset_sep_check()` cross-validates `GPS+QZSS` vs `Galileo+BeiDou` ambiguity subsets (`8 cm` horizontal / `15 cm` vertical threshold) before accepting initial/un-held or borderline fixes.
- Remaining extensions scheduled in **Phase 5C**: Leave-Primary-Reference-Out (LRO), azimuth-balanced interleaved disjoint-sky subset checks when single constellations dominate (`< 3` pairs in a split group), Mahalanobis chi-square consistency scaling by `Q_A + Q_B`, and targeted FDE / partial AR feedback from subset disagreements.

**Ideas:**
- **Leave-Primary-Reference-Out (LRO) cross-check (against reference-satellite faults):**
  - *Key algebraic constraint:* Merely swapping the DD reference satellite (`A` → `B`) while keeping the exact same satellite set `{A, B, C, ...}` only performs an invertible linear transformation (`(B-C) = (A-C) - (A-B)`) and produces the exact same position/ambiguity problem with no new fault independence.
  - *Fault-independent check:* Re-solve with the #1-ranked primary reference satellite `A` **excluded** and the #2-ranked candidate (using a secondary selection rule such as hardware-tier / SNR / geometry diversity rather than pure variance) promoted as reference. Disagreement immediately exposes and isolates a corrupted reference satellite (`A`) without running full leave-one-out over every SV.
- **Azimuth-Interleaved Disjoint-Sky Split (zero shared satellites):**
  - When satellite count is abundant (e.g., 12+ SVs on an all-band receiver like ZED-X20P), sort satellites within each constellation by azimuth/elevation and interleave them into two completely disjoint groups: **Group A** (even indices, anchored on ref #1) and **Group B** (odd indices, anchored on ref #2), preserving full-sky DOP in both halves.
  - Because Group A and Group B share **zero satellites**, a fault on *any* single satellite—reference or non-reference—can only corrupt one subset, covering single-constellation-dominant skies where `GPS+QZS` vs `GAL+BDS` (`< 3` pairs in one group) skips the check.
- **Disjoint or split-constellation cross-check:** Continue extending `subset_sep_check()` across constellation splits (`GPS+QZSS` vs. `GAL+BDS`) and leave-one-out / leave-constellation-out subsets when a primary fix is suspect (low AR ratio, large `valpos` residuals, or obstructed environment).
- **Consistency test:** Compare the 3D position difference `||x_A - x_B||` against the combined covariance `Q_A + Q_B` (Mahalanobis distance / chi-square or scaled margin of error).
  - If consistent: increases confidence in the fix (and could allow fixing or holding sooner).
  - If inconsistent: flag/demote the fix to float (preventing false fixes and bad `holdamb()` feedback) and identify which subset/satellite is causing the discrepancy (FDE / partial AR).
- **Performance considerations:** Since `relpos()` already builds `y`, `H`, `v`, `R`, subset checks can be done efficiently on the already-computed DD linearized system or triggered selectively (e.g., on first fix, after re-convergence, when AR ratio is borderline, or in obstructed environments).

---

## 4. Galileo HAS (High Accuracy Service) Integration *(Phase 2A–2D Done; Remaining: Phase 6B & 6C)*

**Implemented in Phase 2A–2D (`src/gal_has.c`, `src/ephemeris.c`, `src/rtksvr.c`, `src/convrnx.c`, `src/ppp.c`, `src/ppp_ar.c`, `src/rtkpos.c`):**
- Native `GF(2^8)` systematic `RS(255,32)` E6-B C/NAV decoder & MT1 Mask/Orbit/Clock/Code-Bias parser populating `nav->ssr[]` (`gal_has.c`), live SSR ingestion in `rtkrcv` (`rtksvr.c`), `convbin -ssr` RTCM3 export (`convrnx.c`), `300 s` HAS validity, and Galileo `I/NAV` matching (`ephemeris.c`).
- Hierarchical `ionvtec()` -> `sbsioncorr()` (SBAS/EGNOS/WAAS) -> `iontec()` -> Klobuchar initialization in `ppp.c`, anchored per-(constellation, frequency) IFBs (`ND(opt)`), EWL/WL/NL `ppp_ar.c` (`pbias`-gated with `-AR_NOPBIAS` opt-in), and automatic RTK-to-HAS-PPP base-outage fallback (`rtkpos.c`).

**Remaining gaps & future ideas (scheduled in Phase 6B / 6C):**
- **Improved SPP / initialization (`pntpos`):** Unlike SBAS (`EPHOPT_SBAS`, `IONOOPT_SBAS`), `pntpos()` does not yet apply HAS orbit, clock, and code bias corrections for tighter standalone initialization.
- **Ongoing Soft Ionospheric Constraint for Uncombined `est-stec` PPP (`src/ppp.c`):**
  - *Problem:* Currently `est-stec` uses `ionvtec()` / `sbsioncorr()` only for one-shot initialization, so float `est-stec` converges more slowly than `IFLC` under HAS SL1 (`cbias`-only). However, naively adding an absolute `sbsioncorr()` / `ionvtec()` pseudo-measurement every epoch causes two issues: (1) uncombined `II(sat)` absorbs the receiver's 1–5 m hardware DCB (`L1–L2` / `E1–E5a`) while EGNOS/VTEC reflects only the pure physical ionosphere, leaking bias into height/clock/ambiguities; and (2) time-correlated 1 m EGNOS/VTEC errors applied at 1 Hz cause the EKF to over-average (`√N`) and override mm-level dual-frequency carrier phase in steady state.
  - *Idea:* Apply an ongoing soft constraint **only on between-satellite ionospheric differences** (`I(sat) - I(ref)` per constellation, canceling receiver DCBs) with a **throttled / fading variance** (e.g., applied every 30–60 s or weighted with inflated grid uncertainty only while position/ambiguity covariance is unconverged, fading out once carrier phase converges).
- **HAS Service Level 2 (`pbias`) & Long-Baseline Tuning:** Benchmark `ppp_ar.c` EWL/WL/NL fixing once live HAS SL2 or IGS SSR phase-bias streams are logged, and evaluate HAS-aided long-baseline RTK `ddres()` orbit-error reduction.

---

## 5. Long-Baseline Performance Tweaks *(Target: Phase 4B [URA] & Phase 6C [Atmo + WL/NL AR])*

**Current gap:**
- `IONOOPT_EST` attempts direct L1/L2/L5 fixing in `resamb_LAMBDA()`, while `IONOOPT_IFLC` is float-only (no integer AR).
- `udion()` uses `cos(el)` for process noise, a pure random walk, and no external a priori iono constraint.
- `udtrop()` initializes rover and base ZWD independently with no baseline-dependent relative constraint.
- `varerr()` ignores broadcast ephemeris URA (`var[i]`).
- `ddidx()` / `manage_amb_LAMBDA()` now select min-variance/high-elevation reference satellites and quality-sort Partial AR exclusions (`Phase 3`), though explicit iono-variance-aware EWL/WL/NL long-baseline AR cascading remains unimplemented.

**Ideas:**
- **Cascaded Widelane / Narrowlane (WL/NL) AR:** Resolve Widelane (~86 cm) ambiguities first (or via Melbourne–Wübbena), then use them to constrain Narrowlane / L1+L2 or ionosphere-free fixing.
- **Improved ionospheric modeling (`udion`, `ddres`):**
  - Use `ionmapf()` consistently for process noise instead of `cos(el)`.
  - Add a soft a priori iono constraint (from IONEX, Klobuchar/NeQuick, or SBAS/HAS) to speed up convergence for newly acquired satellites.
  - Model iono with a damped Gauss–Markov process rather than an unbounded random walk.
- **Relative tropospheric constraint (`udtrop`):** On medium baselines (10–50 km), correlate rover and base ZWD (or estimate differential `ΔZWD`) to avoid rank-deficiency and speed up convergence.
- **Baseline-scaled ephemeris URA in `varerr()`:** Incorporate `var[i]` scaled by `(bl / R_orbit)^2` (or use SSR/HAS/precise orbits when available).
- **Elevation/iono-aware Partial AR:** Prioritize high-elevation, high-SNR satellites and drop low-elevation/high-iono-variance ambiguities first instead of round-robin `excsat`.

---

## 6. Receiver Quality Control (QC) & Benchmarking Toolkit *(Target: Phase 4A [Core Harness/QC] & Phase 8 [Unicore Parity])*

**Current gap:**
- No built-in TEQC/Anubis-style raw observable quality control exists in RTKLIB (code multipath `MP`, cycle-slip and `LLI_HALFC` rates, C/N0-vs-elevation curves, tracking completeness, clock jumps, or empirical vs. reported `Pstd`/`Lstd` calibration).
- `rtkplot_qt` (`app/qtapp/rtkplot_qt/plotdraw.cpp`, `plotdata.cpp`) only renders raw satellite track dots in RAM (`Skyplot`, `Sol Sky`, `MP Sky`, `Iono Sky`) rather than `(az, el)` binned sky heatmaps for 24 h+ static multi-environment campaigns, lacks sky plots for tracking completeness, slip/`LLI_HALFC` rates, post-fit residuals, and `A − B` receiver differences, has no headless batch export, and still contains legacy 3-band slot/reference-pair assumptions in `updateMp()` / `drawMpSky()` despite `NFREQ=6`.
- `PMODE_FIXED` (`src/rtklib.h`) runs the full ambiguity EKF rather than providing a direct zero-baseline diagnostic mode to measure raw double-difference code/phase noise floors and cross-receiver inter-system/inter-frequency biases (DISB/IFB).
- `$SAT` in `rtkoutstat()` (`src/rtkpos.c`) omits exact RINEX signal code (`obs->code[j]`), `Pstd`/`Lstd`, separate `LLI_HALFC` status, receiver RF/jamming telemetry (`UBX-MON-RF`, Unicore `HWSTATUSB`), and AR integrity diagnostics.
- No built-in converter exports onboard receiver PVT logs (`UBX-NAV-PVT`, Unicore `BESTNAVB`/`PPPNAVB`) into `.pos` format for direct 2×2 comparisons (vendor internal engine vs. RTKLIB).
- `util/ppc-dataset/score_ppc_sol.py` has hardcoded Windows paths, evaluates only a single 50 cm threshold, and does not measure `Q=1` false-fix rates, TTFF/re-fix latency, or fixed-baseline rigid-bar truth.
- Build/driver parity limits (`MAXPRNCMP=50`, `NFREQ=3`, `NEXOBS=0` in `src/rtklib.h` *[updated to `MAXPRNCMP=63`, `NFREQ=6`, `NEXOBS=3` for u-blox/CLI in Phase 1]*, plus `src/rcv/unicore.c` gaps such as commented-out `LLI_HALFC`, `checkpri()` drops on E6B/B1C/B2b, F/NAV shadowing I/NAV, and unmapped `ID_BD3EPH`) hinder fair quad-band receiver evaluation.

**Ideas:**
- **Built-in Raw Observable QC (`src/obs_qc.c` + `rnx2qc` or `convbin -qc`):**
  - Run directly on raw binary logs (`.ubx`, `.uni`, `.sbf`) or RINEX to preserve receiver flags (`LLI_HALFC`, `Pstd`, `Lstd`, `lockt`).
  - Compute per-constellation, per-signal code multipath RMS (`MP1`/`MP2`/`MP5`/`MP6`) binned by 5° elevation and C/N0, multi-detector cycle-slip rates (receiver LLI vs. geometry-free, Melbourne–Wübbena, and Doppler residuals), sky-visibility completeness against broadcast ephemerides, clock-jump/gap statistics, and a `Pstd`/`Lstd` calibration check; export machine-readable JSON/CSV summaries.
- **24-Hour Binned Sky-Grid QC & Differential Polar Heatmaps (`src/obs_qc.c`, `util/bench/`, `app/qtapp/rtkplot_qt`):**
  - Add a streaming single-pass `(az, el)` sky-cell accumulator (e.g., `2°×2°` or `5°×5°` bins, constant memory for 24 h+ static logs across environments) per constellation and exact signal code (`obs->code[j]`) tracking: completeness (observed vs. ephemeris-predicted), mean/min C/N0, `MP` RMS/95th percentile (generalized across all 6 frequency lanes), flagged/unflagged slip & `LLI_HALFC` rates, `Pstd`/`Lstd` calibration ratio, RF/AGC telemetry, and post-fit residual RMS / rejection rates when paired with `$SAT`/`$OBS`.
  - Export compact CSV/JSON sky-grid tables and add a headless polar sky-heatmap generator in `util/bench/` supporting per-band, per-environment, and **differential (`Receiver A − Receiver B`)** sky plots from 24 h RF-splitter / static campaigns.
  - Optionally update `rtkplot_qt` (`plotdata.cpp`, `plotdraw.cpp`) to fix `NFREQ=6` multipath slot indexing and reference-pair selection in `updateMp()` / `drawMpSky()`, and add binned heatmap / residual-colored sky views in `drawSolSky()`.
- **Zero-Baseline & Cross-Receiver Diagnostic Mode (`src/rtkpos.c`, `rnx2rtkp`):**
  - Add a `zero-base` diagnostic mode (fixing baseline `[0, 0, 0]`) for shared-antenna RF-splitter tests that outputs raw double-difference code residuals (mean = DISB/IFB, std = code noise floor) and fractional double-difference / triple-difference carrier-phase noise per band to calibrate `err[]` and `-RCVSTDS`.
- **Extended Telemetry (`$OBS`, `$RF`, `$AR` at `outstat >= 3`):**
  - Keep `$SAT` backward-compatible while adding optional records for exact signal code, `Pstd`/`Lstd`, `LLI_HALFC`, `lockt`, normalized RF/jamming health, and AR validation stats (ratio, subset separation, fixed-vs-float chi-square).
- **Unified Benchmark & False-Fix Scoring Suite (`util/bench/`):**
  - Replace hardcoded scripts with a CLI scorer supporting static truth, kinematic reference CSV/POS, and dual-receiver rigid-bar baseline length (`||r_1 - r_2|| = L_0`), plus onboard-PVT-to-`.pos` converters (`UBX-NAV-PVT`, `BESTNAVB`/`PPPNAVB`) for 2×2 evaluation (onboard engine vs. RTKLIB).
  - Score Fix %, False-Fix % (at 5 cm, 10 cm, 50 cm), TTFF / post-outage re-fix distributions, and 3D/ENU error CDFs (50%/95%/99%), merging `obs_qc` metrics into side-by-side HTML/Markdown comparison reports.
- **Driver Parity & Multi-Receiver Readiness (`src/rtklib.h`, `src/rcv/ublox.c`, `src/rcv/unicore.c`) *(Phase 8 — Optional)*:**
  - *[Done for core/u-blox in Phase 1; Unicore deferred to Phase 8]* Restore `MAXPRNCMP = 63`, support `NFREQ = 6`, fix `unicore.c` half-cycle/`checkpri`/`decode_galephb`/`ID_BD3EPH` gaps, and validate `Pstd`/`Lstd` scaling across drivers. Useful immediately for ZED-X20P tuning and public multi-receiver datasets (e.g., PPC-Dataset, UrbanNav), and ready for future hardware comparisons (e.g., Unicore UM980 on a shared-antenna RF splitter).

---

## 7. L5-Only Acquisition & Positioning (`L5 / E5a / B2a` at 1176.45 MHz) *(Phase 1 Done; Remaining: Phase 7A & Phase 5B [Urban IS-DD])*

**Current gap:**
- Single-frequency SPP (`src/pntpos.c`), RTK (`src/rtkpos.c`), and PPP (`src/ppp.c`) now support dynamic primary-band selection (`sel_primary_freq()` added in Phase 1, removing hardcoded `slot 0` assumptions), though explicit `L5-only` user mode selection (`L5`/`E5a`/`B2a`) still needs a dedicated runtime frequency option.
- *[Done in Phase 1 for ZED-X20P]* Broadcast navigation decoding on the L5 band (`GPS L5 CNAV`, `Galileo E5a F/NAV`, and `BDS-3 B2a B-CNAV2`) is now implemented in `src/rcvraw.c` and `src/rcv/ublox.c`.
- Single-frequency broadcast ionospheric scaling and group-delay (`TGD`/`ISC`/`BGD`) handling in `src/pntpos.c` are geared toward L1-band operation rather than `1176.45 MHz` (`(f_L1 / f_L5)^2` ionospheric scaling and L5/E5a/B2a-specific code biases).

**Ideas:**
- **Self-contained L5-band navigation acquisition:** Decode `GPS L5 CNAV`, `Galileo E5a F/NAV`, and `BDS-3 B2a B-CNAV2` subframes so a receiver operating purely on `1176.45 MHz` can acquire orbits, clocks, and L5-band group delays (`ISC_L5I5`/`ISC_L5Q5`, `BGD_E1E5a`, `TGD_B2ap`/`ISC_B2ad`) without needing any L1-band signal.
- **L5-only SPP & single-frequency RTK mode:** Build on canonical `NFREQ = 6` dynamic band selection (no hardcoded `slot 0`) and add an `L5-only` runtime frequency option so `pntpos` and `rtkpos` can run purely on `slot 2` (`GPS L5` + `Galileo E5a` + `BDS-3 B2a`) with proper `1176.45 MHz` ionospheric scaling, group-delay/SSR bias application, and the wider `25.5 cm` carrier wavelength.
- **L1-band jamming/interference fallback:** Automatically fall back to L5/E5a/B2a-only positioning if RF monitoring (`UBX-MON-RF`) or residual checks indicate severe interference in the `1575 MHz` L1 band.
- **Urban multipath & common-frequency inter-system DD:** Because `GPS L5`, `Galileo E5a`, and `BDS-3 B2a` share `1176.45 MHz` with a 10.23 Mcps wideband code (stronger multipath rejection than `L1 C/A`), evaluate L5-only performance in urban/near-wall scenarios and explore tight inter-system double-differencing across all three constellations (while accounting for GPS L5 satellite availability and health/pre-operational flags in Europe).

---

## 8. One-Shot (Stateless) Independent Hold Validation *(Target: Phase 5C)*

**Current gap:**
- Phase 3's `holdamb()` watchdog (`valpos()` + `flush_holdamb()` in `src/rtkpos.c`) monitors residuals generated inside the same EKF that holds the fixed ambiguities; a wrongly held integer can still pull the EKF's own state slightly so residuals stay muted for several epochs.

**Ideas (Memoryless, EKF-Independent Hold Validators to Trigger `flush_holdamb()`):**
- **One-shot wideband code DGNSS check:** Solve a stateless single-epoch weighted least-squares DD pseudorange solution (or evaluate held `xa` directly against single-epoch DD code residuals) prioritizing wideband, multipath-resistant signals (`GPS L5`, `Galileo E5a`/`E6`, `BDS-3 B2a`/`B3I`) rather than noisy L1 C/A; immediately flush `holdamb()` if the held position disagrees beyond a `> 3σ` code bound (~0.5–1.5 m).
- **One-shot multi-band EWL / Widelane carrier fix:** Combine ZED-X20P multi-frequency carrier/code observables within a single epoch (`L2C–L5`, `E5a–E6`, `B2a–B3I` Extra-Widelane and `L1–L2C`, `E1–E5a`, `B1C–B2a` Widelane) to resolve a memoryless ~5–15 cm check position using third-frequency bands rather than the narrowlane ambiguities held in the EKF, catching decimeter (~15–50 cm) false holds in one shot (reusing Phase 5A's shared EWL/WL helper).
- **Single-epoch instantaneous disjoint subset fix:** Run stateless (`ARMODE_INST`-style) integer AR on a disjoint constellation or frequency subset (e.g., validating a GPS+BDS hold with a fresh 1-epoch Galileo `E1+E5a+E6` fix, or an L1/L2 hold with `L5/E5a/B2a + E6/B3I`) when sky visibility permits, giving a zero-history ~5–10 cm consistency check.
- **Ambiguity-free TDCP / Doppler displacement check (adjacent-epoch):** Compare held trajectory displacement `r_held(t) - r_held(t-1)` against Time-Differenced Carrier Phase (`Δφ`, which cancels integer ambiguities completely) and Doppler velocity `v(t)` to expose slow false-hold drift (~10–30 cm over seconds as satellite geometry rotates) without relying on any ambiguity state—reusing Phase 5A's shared TDCP module.

---

## 9. Per-Satellite Hardware, Clock & Orbit-Class Modeling *(Target: Phase 4B)*

**Current gap:**
- Weighting, SSR age inflation, reference-satellite selection, and ambiguity resolution treat all satellites within a constellation identically (no distinction between satellite blocks, clock payloads, or `GEO`/`IGSO`/`MEO` orbit classes).

**Hardware Characteristics to Leverage (Most Impactful in SPP / PPP / HAS-PPP & Long-Baseline RTK):**
- **GPS (`Block IIR / IIR-M / IIF / III`):** Account for the ~10–20 cm eclipse-driven L5 thermal Inter-Frequency Clock Bias (IFCB) on `Block IIF` (which `Block III` eliminated), and weight newer Rubidium clocks (`Block III`) tighter than older `IIR`/`IIF` or Cesium-clocked vehicles.
- **Galileo (`IOV` vs. `FOC` vs. Eccentric `E14/E18`):** Differentiate `FOC` Passive Hydrogen Maser (PHM) payloads (low SSR clock growth over 300 s HAS latency) from backup Rubidium (`RAFS`), lower-power `IOV`, and eccentric `E14`/`E18` orbits.
- **BeiDou (`BDS-2` vs. `BDS-3`; `GEO / IGSO / MEO`):** Strongly downweight `GEO` orbits (stationary geometry, ~1–2 m broadcast orbit error) and `BDS-2` satellite-induced elevation code bias relative to `BDS-3 MEO` (`B1C/B2a/B3I`).
- **GLONASS (`GLONASS-M` vs. `GLONASS-K/K2`):** Downweight older Cesium `GLONASS-M` clocks and inflate SSR latency variance faster relative to newer `K`/`K2` payloads.

**Non-Stale Three-Source Architecture (No Hardcoded PRN Tables):**
1. **ANTEX metadata (`igs20.atx`):** Resolve active satellite block/type strings (`BLOCK IIIA`, `BLOCK IIF`, `GALILEO-1/2`, `BEIDOU-3M/3G`, etc.) by PRN and epoch date from `pcvs_t`.
2. **Broadcast / SSR health & accuracy indices (`URA` / `SISA`):** Track real-time orbit/clock degradation and clock switches (e.g., PHM → RAFS).
3. **Online empirical residual monitoring:** Continuously inflate per-SV variance when individual post-fit innovations exceed peer satellites, and apply the combined hardware/quality score to `varerr()`, SSR age scaling, DD/BS reference-satellite ranking, and Partial-AR prioritization.

---

## 10. Pass-to-Pass Smoothing (GLIDE-Style) & Hybrid HAS-PPP Continuity *(Target: Phase 6B)*

**Current gap:**
- Standalone `pntpos()` is unsmoothed (epoch-to-epoch pseudorange noise causes 0.5–2 m jumps), while `PPP-Kinematic` resets slipped ambiguities immediately and cannot leverage constellations absent from Galileo HAS SL1 (`BDS-3`, `GLONASS`) when half the sky is obstructed by trees at field headlands.

**Ideas (Closing the Gaps Between Global HAS SL1 PPP and Commercial 4-Constellation GLIDE):**
- **Standalone Multi-Frequency Pass-to-Pass Mode (Zero Corrections):** Add an agricultural relative-carrier mode (analogous to NovAtel GLIDE) using divergence-free / `IFLC` carrier smoothing, jump-free bias initialization for newly acquired satellites, elevation/SNR exit tapering, and explicit broadcast ephemeris (`IODE`/`IODnav`) step absorption into the satellite's float state.
- **Hybrid 4-Constellation TDCP Bridging for HAS-PPP:** Keep absolute / low-drift PPP anchored on HAS-corrected `GPS + Galileo` (global E6-B SL1), while feeding **uncorrected `BeiDou-3` (and optional `GLONASS`) Time-Differenced Carrier Phase (`Δφ`) displacement constraints** into the kinematic trajectory propagation—preserving full 4-constellation geometry across tree-lined headlands even though HAS only corrects two constellations.
- **Step-Free Headland & Cycle-Slip Continuity:** Pair HAS-PPP (`src/ppp.c`) with Phase 5A's shared TDCP displacement propagation, 3-band cycle-slip repair (preventing unnecessary ambiguity resets on brief foliage fades), and IGG-III robust outlier weighting so the global sub-half-meter HAS solution matches or beats commercial GLIDE pass-to-pass smoothness worldwide with zero subscription cost.

---

## 11. Graceful RTCM/SSR Outage Coasting & Seamless RTK ↔ SSR Datum Alignment *(Target: Phase 6A)*

**Current gap:**
- RTCM outages currently hit binary cliffs: classic RTK base observations time out cleanly at `pos2-maxage` (`30 s`), SSR high-rate clocks drop at `10 s`, and SSR orbits/clocks hard-fail at `90 s` (or `300 s` when `udi <= 300 s`), discarding slowly varying atmospheric/orbit information abruptly.
- Furthermore, regional European RTK networks/VRS operate in **ETRF2000/2014** while Galileo HAS / IGS SSR operates in **GTRF / ITRF2020** (~0.8–0.9 m tectonic offset in Central Europe, already observed on `ZIM200CHE`), risking a step jump when `rtk_ppp_fallback()` switches between RTK and HAS-PPP unless aligned.

**Ideas:**
- **Component-wise Physics-Based Outage Coasting (Replacing Binary Cliffs):**
  - **Troposphere & ionosphere (`15–30 min` / `5–15 min`):** Preserve ZWD and STEC/VTEC estimates across temporary cellular/radio dropouts with gentle time-proportional variance inflation rather than hard resets at `120` epochs or `30 s` base timeouts.
  - **Orbits (`5–15 min`):** Coast velocity-extrapolated SSR/broadcast orbits smoothly beyond `90 s` using quadratic age-variance growth.
  - **Clock-stability-weighted SSR coasting:** Scale extrapolated clock variance by satellite clock class and age (`σ²_clk(Δt) = σ₀² + q_clk(block)·Δt²`), automatically leaning on ultra-stable **Galileo FOC PHM** (~1–3 cm over 5–10 min) and **GPS Block III / BDS-3 MEO** while downweighting noisier older Rb/Cs clocks (`GLONASS-M`, older `IIR`/`IIF`)—tying directly into Section 9.
- **Seamless RTK ↔ SSR Reference-Frame Alignment (Zero-Jump Datum Bridging):**
  - **Real-time `Δr_frame` calibration:** While both RTK and SSR are available (or cleanly at entry into `rtk_ppp_fallback()`), continuously track the slow-varying local datum offset `Δr_frame = r_RTK − r_SSR` so HAS-PPP outage bridging outputs `r_SSR + Δr_frame` in the user's working RTK datum instead of jumping ~0.9 m into ITRF2020.
  - **Standard Helmert transform option:** Support explicit 14-parameter ITRF↔ETRF frame transformation when target/base datum metadata is known.
  - **Rate-limited smooth blending / slewing:** Whenever transitioning between RTK, coasted PPP, and re-acquired RTK (or updating `Δr_frame`), slew any residual datum/state discrepancy gently (e.g., mm/s rate limit or exponential washout) rather than applying an instantaneous position step, preserving swath/pass-to-pass continuity.

---

## 12. Low-Cost MEMS IMU Position-Only Aiding *(Target: Phase 8B — Hardware-Gated)*

**Scope & constraint:**
- Improve **position reliability and continuity** in RTK (`src/rtkpos.c`) and HAS-PPP / pass-to-pass (`src/ppp.c`) in partially obstructed environments using a low-cost 6-axis MEMS IMU, **without** outputting orientation or attempting long-term inertial dead reckoning (requires adding IMU hardware in a later phase).

**Ideas:**
- **Tier 1 — Orientation-Free Scalar Aiding (Zero Mounting Calibration):**
  - **IMU-triggered ZUPT static locking:** Detect stationary intervals from short-window `|a|` (~1 g) and `|ω|` (~0) variance; collapse kinematic `udpos()` process noise to speed float convergence, raise RTK fix rate, stabilize HAS-PPP pauses, and immediately flag candidate RTK fixes/holds that shift > 2–3 cm while stationary.
  - **Dynamic-regime `prn` scaling:** Modulate trajectory process noise from `| |a| − g |` and `|ω|` so the filter stays stiff against near-wall NLOS during smooth straight travel while relaxing automatically during turns or rough terrain.
  - **Kinematic jerk / turn-rate sanity check:** Compare GNSS-implied acceleration/turn rate against scalar `| |a| − g |` and `|ω|` bounds to reject sudden near-wall multipath kicks and trigger `flush_holdamb()` as an RF-independent, memoryless validator.
- **Tier 2 — Short-Window (0.5–3 s) Displacement Aiding (No Long-Term Dead Reckoning):**
  - **Foliage cycle-slip repair & rapid re-fix:** Using gravity tilt + brief GNSS-velocity leveling, predict 0.5–2 s antenna displacement to ~2–5 cm across sudden canopy fades to constrain integer cycle-slip repair (±1 cycle across `L1/L2C/L5`, `E1/E5a/E6`, `B1C/B2a/B3I`) and shrink post-outage `Qb` for 1–2 epoch RTK/HAS-PPP re-fix.






