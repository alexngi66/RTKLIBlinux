# RTKLIB Major Upgrade & GNSS Data Collection Report (Draft 4)

This revised plan updates the upgrade roadmap after completing **Phases 1–3** on top of `rtklibexplorer` v2.5.1 (`HEAD = 38875383`) and folding all 12 capability tracks from `ideas.md` into a dependency-ordered **8-phase architecture**. It keeps the **Europe-only u-blox ZED-X20P** target hardware/signal profile (`GPS L1/L2C/L5`, `GAL E1/E5a/E6` [no `E5b`], `BDS-3 B1C/B2a/B3I` [`B1C`-only, ignoring `B1I`], plus optional low-priority `GLO G1/G2` [supported in Europe, geofenced off in Russia/restricted regions, de-emphasized due to poor satellite clocks]; `QZSS` and `NavIC` remain out of scope).

> **Why Draft 4 restructured Phases 4–8:** Reviewing all 12 tracks in `ideas.md` exposed three structural bottlenecks in the original 5-phase plan:
> 1. **Missing measurement infrastructure before urban tuning:** Tuning adaptive urban classifiers, IGG-III weights, and hold validators without a Linux-native false-fix/TTFF/pass-to-pass scoring suite (`util/bench/`), extended telemetry (`$OBS`/`$RF`/`$AR`), and raw observable QC (`obs_qc`) means tuning blind.
> 2. **Duplicated core primitives:** Signal/hardware weighting (`varerr()` + `igs20.atx` block/clock classes), IGG-III M-estimation, TDCP displacement propagation, and 3-band EWL/WL cycle-slip repair are needed across *RTK, hold validation, Hybrid HAS-PPP, pass-to-pass smoothing, and outage coasting*. Designing them once as engine-agnostic primitives avoids building the same math three times.
> 3. **Orphaned high-leverage field capabilities:** Closing the ~0.9 m ETRF↔ITRF jump in Phase 2D's `rtk_ppp_fallback()`, replacing binary `30 s`/`90 s` outage cliffs with physics-based coasting, adding Hybrid 4-constellation HAS-PPP + GLIDE-style pass-to-pass continuity, long-baseline RTK optimization, and L5-only jamming fallback had no assigned phases.

---

## Sync Audit: What `rtklibexplorer` v2.5.1 Delivered vs. Remaining Gaps

| Upgrade Area | Delivered by `rtklibexplorer` v2.5.1 Sync | Still Missing / Regressed (To Build in Upgrade) |
| :--- | :--- | :--- |
| **Area 1: Galileo HAS & Fast PPP** | Direct absolute SSR `cbias` across all `nf` in `corr_meas()` & `udiono_ppp()` (`src/ppp.c`); `code2bias()` for 6 constellations (`src/preceph.c`); RTCM MT 1265–1270 SSR phase biases & MT 1264 / IGS 4076-201 VTEC (`src/rtcm3.c`); `ionvtec()` evaluator (`src/ionex.c`) & `rtksvr.c` forwarding; multi-freq `detslp_gf/mw()`; decoupled `pppos()` iter-0 rejection; `satposs()` `var[i]` fix. **[Completed in Phase 2A–2D]:** Native `GF(2^8)` systematic `RS(255,32)` E6-B HAS MT1 decoder (`src/gal_has.c`); live `rtkrcv` SSR ingestion (`rtksvr.c`); `convbin -ssr` RTCM3 exporter (`convrnx.c`); HAS `300 s` validity & Galileo `I/NAV` enforcement (`ephemeris.c`); hierarchical `ionvtec()`/`sbsioncorr()`/`iontec()`/Klobuchar prior + anchored multi-band `ND(opt)` IFBs (`ppp.c`); EWL/WL/NL `ppp_ar.c` (pbias-gated + `-AR_NOPBIAS`); automatic RTK-to-HAS-PPP fallback (`rtkpos.c`). | **Phase 6:** RTK↔SSR datum alignment (`Δr_frame` / Helmert + slewing to fix ~0.9 m ETRF↔ITRF fallback jump), physics-based outage coasting (clock-stability-weighted SSR + tropo/iono/orbit), Hybrid 4-constellation TDCP HAS-PPP + GLIDE pass-to-pass mode, HAS-aided `pntpos()`, ongoing soft between-satellite iono constraint for `est-stec`, and live HAS SL2 `pbias` evaluation. |
| **Area 2: RTK False-Fix Elimination** | `ddres()` selects DD reference satellite by minimum `varerr()` instead of max elevation (`src/rtkpos.c`); `resamb_LAMBDA()`, `holdamb()`, `manage_amb_LAMBDA()` gate `minfixsats`/`minholdsats`/`mindropsats` on unique satellite count instead of DD pair count `nb`; closest-epoch base pairing (`src/rtksvr.c`); `nfix = 0` reset when `stat != SOLQ_FIX`. **[Completed in Phase 3]:** `LD()` `Q` symmetrization & `lambda_ex()` BSR (`src/lambda.c`); `IONOOPT_IFLC` non-integer AR guard (`manage_amb_LAMBDA()`); `valpos()` fixed carrier residual & chi-square rejection (`is_fix`); `ddidx()` min-variance/max-el ref sat + direct `ix` mapping in `restamb()`; quality-sorted Partial AR; `nb >= 3` FF-RT/BSR + ambiguity chi2 gate (`s0/nb > 25 || (s0/nb > 12 && ratio < 10)`) + `GPS+QZS` vs `GAL+BDS` `subset_sep_check()`; `holdamb()` `1e-4` floor, pre-hold stability gate (`hold_stab_cnt`), and `flush_holdamb()` watchdog. | **Phase 4B + 5C:** Composite quality-aware ref-sat ranking; Leave-Primary-Reference-Out (LRO) & Azimuth-Interleaved Disjoint-Sky subset splits with Mahalanobis `Q_A+Q_B` scaling & FDE feedback; memoryless/EKF-independent hold validators (wideband code DGNSS, one-shot EWL/WL, disjoint instantaneous AR, TDCP hold-drift check). |
| **Area 3: Urban Wall & Canopy** | Median m/s `detslp_dop()` (`qsort`, skips base unless moving-base) in `src/rtkpos.c`; static urban configs (`data/config/f9p_urban.conf`, `septentrio_urban.conf`, `trimble_urban.conf`); `util/ppc-dataset/` benchmark scoring harness (**PPC-Dataset 88.0%**, **UrbanNav Tokyo 75.7%**). | **Phase 4A + 5A/5B:** Linux-native `util/bench/` scorer & `obs_qc` before tuning; reusable 3-zone IGG-III M-estimation, multi-constellation TDCP/Doppler `Δr`, and 3-band cycle-slip repair; real-time Open-Sky vs. Wall-Asymmetry vs. Canopy classifier (`env_state_t`); cross-freq C/N0 & CMC NLOS weighting; adaptive `eratio`/masks/`holdamb` tuning. |
| **Area 4: PNT Resilience, OSNMA & EWSS** | *None* (Phase 1 unlocked `E1-B` I/NAV + 40-bit OSNMA & `MON-RF` telemetry hooks, plus `B-CNAV2`/`GPS CNAV`/`E5a F/NAV` decoders and `sel_primary_freq()`). | **Phase 7:** Dedicated `L5-only` (`1176.45 MHz`) SPP/RTK mode with exact iono/TGD scaling & automatic `UBX-MON-RF` L1-jamming fallback (**7A**); native C OSNMA state machine (`DSM-PKR`, `DSM-KROOT`, TESLA `MACK`, `ADKD=0/4/12/2`) + spoofing exclusion gate (**7B**); 122-bit EWSS/EWM CAMF decoder & geo-fencing (**7C**). |
| **Area 5: ZED-X20P & Multi-Receiver Quality** | Minor float casts (`SNR`/`Lstd`/`Pstd`), QZSS L1C/B (`sigid == 12` -> `CODE_L1E`) in `ubx_sig()`, BDS D2 `iode` fix (`src/rcvraw.c`), BDT 8192-week rollover fix (`src/rtcm3.c`). **[Completed in Phase 1]:** `MAXPRNCMP = 63`, canonical `NFREQ = 6` + dynamic `sel_primary_freq()`/`sel_iflc_pair()` (`rtkcmn.c`, `pntpos.c`, `rtkpos.c`, `ppp.c`), scoped BDS GEO shift, `B-CNAV1/2`, `GPS CNAV`, `E6-B` HAS hook, full `E1-B` OSNMA hook, `GPS L1C`/`SBAS L5`, and `MON-RF`/`RXM-COR` telemetry. | **Phase 4A/4B:** Raw `obs_qc`, `zero-base` calibration mode, `$OBS`/`$RF`/`$AR` telemetry, and 3-source satellite/signal quality model (`igs20.atx` block/clock classes + `obs->code` weighting + URA/SISA + online residuals). **Phase 8 (Optional):** `UBX-MON-VER` auto-detection, multi-key `CFG-VALSET` `.cmd` generator, and `src/rcv/unicore.c` parity. |
| **Area 6: Long-Baseline & Continuous Positioning** | Basic `IONOOPT_EST` / `IONOOPT_IFLC` / `TROPOPT_EST` in `rtkpos.c`; binary `pos2-maxage` (`30 s`) and `MAXAGESSR` (`90/300 s`) cutoffs; unsmoothed standalone `pntpos()`. | **Phase 6:** Cascaded EWL/WL/NL RTK AR, `ionmapf()` + damped Gauss–Markov ionosphere, relative `ΔZWD` tropo, HAS/SSR orbits in long-baseline `ddres()`, GLIDE-style pass-to-pass mode, and seamless RTK↔SSR outage coasting & datum bridging. |

---

## Executive Summary & Open-Source Reference Ecosystem

The upgrade program is centered on the **u-blox ZED-X20P** in **Europe** and organized around **four reusable architectural backbones** built across 8 phases (Phases 1–3 completed; Phases 4–8 sequenced for maximum primitive reuse and measurable A/B verification):

1. **Completed Foundation (`Phases 1–3` — Done & Verified):**
   * **Phase 1 (ZED-X20P All-Band Foundation):** `MAXPRNCMP = 63`, canonical `NFREQ = 6` with observation-driven `sel_primary_freq()`/`sel_iflc_pair()`, `B-CNAV1/2`, `GPS CNAV`, `E6-B` HAS & full `E1-B` OSNMA hooks, and `MON-RF`/`RXM-COR` telemetry.
   * **Phase 2 (Galileo HAS & Fast PPP-AR, 2A–2D):** Native `RS(255,32)` E6-B HAS decoder (`src/gal_has.c`, `7.1 cm` 3D orbit RMS vs `IGS0OPSULT`, `0.424 m` 2D / `0.491 m` 3D vs dual-baseline PPK truth), `convbin -ssr`, live `rtkrcv` SSR, `I/NAV` enforcement, hierarchical `ionvtec()`/`sbsioncorr()`/`iontec()`/Klobuchar iono priors, anchored multi-band `ND(opt)` IFBs, EWL/WL/NL `ppp_ar.c`, and automatic RTK-to-HAS-PPP fallback.
   * **Phase 3 (RTK False-Fix Elimination):** `LD()` symmetrization, `IONOOPT_IFLC` AR guard, `valpos()` fixed residual/chi2 gate, `lambda_ex()` BSR + FF-RT + `nb >= 3` chi2 gate, quality-sorted Partial AR, `GPS+QZS` vs `GAL+BDS` `subset_sep_check()`, and safe `holdamb()` watchdog (**`0` false fixes** across all `ZIM200CHE` replays vs `501`–`739` pre-Phase-3; `100%` `Q=1` on `opts1`/`opts2`; `70/70` `ctest` pass).
2. **Measurement Harness & Unified Signal/Satellite Quality Backbone (`Phase 4`):** Builds the Linux-native `util/bench/` scorer, `$OBS`/`$RF`/`$AR` telemetry, `obs_qc` + `zero-base` diagnostics (**4A**), and the 3-source non-stale satellite/signal quality model (`igs20.atx` block/clock/orbit classes + `obs->code` weighting + URA/SISA + online residual tracker) across `rtkpos.c`/`ppp.c`/`pntpos.c` (**4B**) *before* urban and continuity tuning.
3. **Adaptive Urban/Canopy Engine & Hardened Integrity (`Phase 5`):** Extracts engine-agnostic **IGG-III**, **TDCP/Doppler Δr**, and **3-band EWL/WL slip-repair** primitives (**5A**), applies them with the real-time `env_state_t` Open-Sky/Wall/Canopy classifier & CMC/SNR NLOS weighting (**5B**), and closes remaining RTK integrity gaps via LRO/Azimuth-Interleaved Mahalanobis subset separation and memoryless/stateless `holdamb()` validators (**5C**).
4. **Continuous Field Positioning & Long-Baseline RTK (`Phase 6`):** Eliminates the ~0.9 m ETRF↔ITRF fallback jump via `Δr_frame`/Helmert datum bridging + slewing and replaces binary outage cliffs with physics-based/PHM-clock-weighted coasting (**6A**); reuses Phase 5A's TDCP/IGG-III/slip-repair inside `ppp.c` for Hybrid 4-constellation HAS-PPP, GLIDE-style pass-to-pass smoothing, HAS-aided `pntpos()`, and between-satellite soft iono priors (**6B**); and adds long-baseline RTK cascaded EWL/WL/NL AR, Gauss–Markov `ionmapf()` iono, relative `ΔZWD` tropo, and HAS/SSR orbit aiding (**6C**).
5. **PNT Resilience, Security & Emergency Services (`Phase 7` — Independent Track) + Multi-Receiver Parity (`Phase 8` — Optional):** Pairs `L5-only` (`1176.45 MHz`) positioning + `UBX-MON-RF` automatic L1-jamming fallback (**7A**) with native C Galileo OSNMA cryptographic spoofing defense (**7B**) and 122-bit EWSS/EWM geo-fenced alerting (**7C**); keeps X20P `MON-VER`/`CFG-VALSET` automation and `unicore.c` driver parity cleanly isolated in **Phase 8**.

### Key GitHub Reference Projects (Cross-Verification & Porting Targets)

* **Multi-service C11 RTKLIB (`h-shiono/MRTKLIB`):** Reference for Galileo HAS E6-B C/NAV float PPP, SPP IGG-III/TDCP, and OSNMA tracking.
* **Galileo HAS HP-VRS Decoders (`ZhangRunzhi20/HASPPP`, `nlsfi/HASlib`, `hirokawa/cssrlib`):** Clean C/C++ and Python references for bit-level E6-B Reed–Solomon matrix decoding into SSR.
* **PPP-AR (`PrideLab/PRIDE-PPPAR`, `yxw027/PPPLib`, `GeoscienceAustralia/ginan`):** Algorithmic references for multi-frequency uncombined PPP and Widelane/Narrowlane ambiguity fixing.
* **OSNMA & EWSS (`daniestevez/galileo-osnma`, `Algafix/OSNMA` / `OSNMAlib`, `hirokawa/cssrlib`, `radeksixi/sigillo`):** Reference implementations for `ADKD=2`/`FLX` authentication tags, TESLA key chains, and CAMF 122-bit EWM alert payloads.
* **u-blox X20P Protocol (`semuconsulting/pyubx2`, `gpsd/driver_ubx.c`, `u-blox/ubxlib`):** Authoritative `sigId` enumerations and `UBX-CFG-VALSET` key IDs.

---

## Area 1: Galileo HAS for Fast-Convergence PPP

### 1.1 Implementation Status (Phase 2A–2D Completed)

* **Completed in Phase 2A + 2B:** E6-B C/NAV (`sigid == 8`) Reed–Solomon `RS(255,32)` decoding & MT1 SSR mapping (`src/gal_has.c`), live `rtkrcv` SSR ingestion (`src/rtksvr.c`), `convbin -ssr` RTCM3 (`1060`/`1059`/`1243`/`1242`) export (`src/convrnx.c`), and `300 s` HAS validity + Galileo `I/NAV` enforcement in `satpos_ssr()`/`seleph()` (`src/ephemeris.c`). Verified on ZED-X20P (`7.1 cm` 3D GPS orbit RMS vs. `IGS0OPSULT`, `2.29 cm` GPS / `4.66 cm` GAL `ppp-fixed` carrier-phase RMS, `49.1 cm` 3D error vs. Consensus PPK Truth).
* **Completed in Phase 2C + 2D:**
  * **Hierarchical Ionospheric Priors (`src/ppp.c`):** `model_iono()` and `udiono_ppp()` now initialize vertical L1 ionospheric states via `ionvtec()` (SSR MT 1264 / IGS 4076-201) -> `sbsioncorr()` (SBAS/EGNOS/WAAS MT 18/26 IGP grid) -> `iontec()` (IONEX) -> `ionmodel()` (Klobuchar) before falling back to dual-freq code differences. Verified on `Corner.ubx` (`1,798` EGNOS `src=2` initializations; early `est-stec` convergence `2.76 m` @ 1 min / `1.11 m` @ 5 min vs `IFLC` `4.20 m` / `1.65 m`).
  * **Anchored Multi-Band Per-Constellation IFBs (`src/ppp.c`):** Expanded `ND(opt) = NSYS * nf` (0 in `IONOOPT_IFLC`), anchoring each constellation's `sel_iflc_pair()` (`if1, if2`) to clock + ionosphere and assigning independent receiver IFB states to 3rd+ bands (`E6`, `L5`, `B3I`).
  * **EWL / WL / NL PPP-AR (`src/ppp_ar.c`):** Implemented between-satellite EWL -> WL -> NL (`lambda()`) fixing for both `IONOOPT_EST` and `IONOOPT_IFLC` (`ssr->pbias` already applied in `rtksvr.c`/`postpos.c`); gated on `t0[5] != 0` by default (`-AR_NOPBIAS` opt-in).
  * **Automatic RTK-to-HAS-PPP Fallback (`src/rtklib.h`, `src/rtkpos.c`):** Automatically switches to HAS-PPP (`Q=6`) on base outage (`nr == 0` or stale base `> maxtdiff`) when `>= 4` rover sats have valid SSR, and cleanly resumes RTK when base data returns (`564` fallback `Q=6` epochs verified during a 10-min base outage on `ZIM200CHE` 1 Hz -> resumed `Q=1`/`Q=2` at `0.343 m` 3D).

### 1.2 Proposed Technical Architecture

1. **Galileo HAS SIS Decoder (`src/gal_has.c`) & RTCM3 SSR Export *(Completed in Phase 2A + 2B)*:**
    * Reconstructs 492-bit C/NAV pages from `UBX-RXM-SFRBX` (`gnssId=2, sigId=8`), checks CRC-24Q, strips the 24-bit HAS header (`ToH`, `MaskID`, `IOD_set`, `MT`, `MID`, `MS`, `PID`), and solves systematic `RS(255, 32)` over `GF(2^8)` to recover complete MT1 messages (Mask, Orbit, Clock Full/Sub-set, Code Bias).
    * Feeds `nav->ssr[]` directly in `rtkrcv`, exports RTCM3 SSR (`1060`/`1059`/`1243`/`1242`) via `convbin -ssr` for `rnx2rtkp`, honors `300 s` HAS validity, and selects Galileo `I/NAV` when matching `ssr->iode`.
2. **Wire `ionvtec()` + SBAS/EGNOS/WAAS Prior & Multi-Frequency Uncombined PPP (`Phase 2C`):**
    * Initialize `udiono_ppp()` slant ionospheric states from `ionvtec()` when VTEC SSR/IONEX is available, falling back smoothly to **SBAS/EGNOS (Europe) or WAAS (North America) IGP grid (`sbsioncorr()`)** or Klobuchar/NeQuick broadcast priors instead of noisy raw pseudorange differences `VAR_IONO` on epoch 1.
    * Expand `ND(opt)` beyond 1 state so uncombined 3-band PPP (`IONOOPT_EST` with `nf = 3..4`) estimates per-frequency receiver IFBs across `E1+E5a+E6`, `L1+L2C+L5`, and `B1C+B2a+B3I` simultaneously.
3. **EWL / WL / NL PPP-AR (`Phase 2D`, `src/ppp_ar.c`):**
    * Apply `nav->ssr[sat-1].pbias[code-1]` in `corr_meas()` for carrier-phase observations.
    * Use ZED-X20P 3-band observations (`E1/E5a/E6`, `L1/L2C/L5`, `B1C/B2a/B3I`) to resolve between-satellite Extra-Widelane (λ_EWL ≈ 1.46–9.77 m) and Widelane (λ_WL ≈ 0.75–0.86 m) ambiguities immediately (even under HAS Service Level 1 without phase biases) to shrink float covariance in 1–3 minutes, and resolve Narrowlane integers via `lambda()` whenever phase biases are present.
4. **RTK Base-Outage Fallback to HAS-PPP (`src/rtkpos.c`):**
    * When base observations time out (`nr == 0` or `age > opt->maxtdiff`), transition smoothly from RTK into HAS-corrected PPP seeded from the last fixed position and atmospheric states instead of dropping to `PMODE_SINGLE`.

---

## Area 2: Improving RTK Reliability (Eliminating False Fixes)

### 2.1 Implementation Status (`Phase 3` Completed; Hardening in `Phase 4B` & `Phase 5C`)

Phase 3 resolved all four post-sync vulnerabilities (`valpos()` enforcement, aligned `ddidx()` + quality-sorted Partial AR, `lambda_ex()` BSR + FF-RT + `nb >= 3` chi-square + `GPS+QZS` vs `GAL+BDS` subset separation, and `holdamb()` covariance floor + stability gate + `flush_holdamb()` watchdog), driving false `Q=1` fixes to **`0`** across all `ZIM200CHE` replays. Two higher-order hardening layers remain:

1. **Subset & Reference-Satellite Hardening (`Phase 4B` & `Phase 5C`):** Upgrade DD reference-satellite selection from `min varerr()` to a composite quality/hardware score (`4B`); add **Leave-Primary-Reference-Out (LRO)**, **Azimuth-Interleaved Disjoint-Sky Split** (zero shared SVs when a single constellation dominates), **Mahalanobis `Q_A + Q_B` chi-square scaling**, and targeted FDE/PAR feedback (`5C`).
2. **Memoryless / EKF-Independent Hold Validation (`Phase 5C`):** Because `flush_holdamb()` currently monitors residuals from the same EKF that holds the integers, add four stateless validators—one-shot wideband code DGNSS (`L5/E5a/E6/B2a/B3I`), one-shot multi-band EWL/WL carrier fix, instantaneous disjoint subset fix, and adjacent-epoch TDCP/Doppler hold-drift check—to break false holds immediately.

### 2.2 Baseline Technical Architecture *(Phase 3 Implemented; 5C Extensions Highlighted)*

1. **Enforce Chi-Square & Max-Residual Post-Fit Validation in `valpos()`:**
    * Compute normalized post-fit phase residuals and global χ^2 = (*v*^T *R*^-1 *v*) / dof on the fixed solution `xa`. Reject `SOLQ_FIX` (or trigger targeted partial-AR exclusion) if max phase residual > 0.035 m / 3σ or if fixed χ^2 degrades sharply relative to float χ^2.
2. **Multi-Subset Solution Separation / Cross-Validation:**
    * Before accepting a new fix or enabling `holdamb()`, run a fast subset check on the linearized DD normal system: resolve Subset A (e.g., GPS, plus optional downweighted GLONASS) vs. Subset B (Galileo + BeiDou-3), or azimuth-balanced subsets / Widelane vs. Narrowlane, and require `||x_fix,A - x_fix,B||` < 5 cm horizontal / 10 cm vertical (plus Mahalanobis consistency). Keep GLONASS downweighted/optional in AR integrity checks due to poorer satellite clocks, and demote to `SOLQ_FLOAT` on disagreement.
3. **Fixed-Failure-Rate Ratio Test (FF-RT) + Bootstrapped Success Rate Partial AR:**
    * Gate AR with the Bootstrapped Success Rate lower bound *P_s,boot* >= 0.99 and an FF-RT ratio threshold (*P_f* <= 0.001).
    * Align `ddidx()` reference-satellite choice with `ddres()` (`min varerr()`) and replace round-robin `excsat` with **Quality-Sorted Partial AR** (dropping the highest-conditional-variance / lowest-SNR / highest-residual ambiguities until *P_s,boot* >= 0.995 and FF-RT passes).
4. **Safe `holdamb()` Stability Gate & Self-Healing Watchdog:**
    * Require trajectory/integer stability across `minfix` consecutive epochs before engaging `holdamb()`.
    * Enforce a covariance floor and monitor post-hold innovations and Doppler-vs-position consistency; if residuals spike over *K* epochs, **flush the held constraints** back to float variance to break out of a false hold.

---

## Area 3: Urban Canyon (Near Wall) & Under-Tree (Foliage) Performance

### 3.1 What Sync Changed vs. Remaining Gaps

The sync added median m/s `detslp_dop()` (`src/rtkpos.c` lines 758–824), static `data/config/*_urban.conf` files, and the `util/ppc-dataset/` scoring scripts. However, **those urban configs rely on static, hand-tuned settings** (fixed `elmask=15`, `snrmask=35`, `eratio=300`, `varholdamb=0.5`, `elmaskhold=30`) rather than dynamic adaptation, and the two target environments behave very differently:

* **Near a Wall (Urban Canyon):** Blocks ~180 deg of sky (high azimuth asymmetry / cross-wall HDOP) and admits **specular NLOS reflections** from opposite facades causing multi-meter positive code biases with 35–42 dB-Hz C/N0.
* **Under a Tree (Foliage):** Preserves full-sky azimuth geometry but causes rapid C/N0 fading, continuous `LLI_HALFC` half-cycle warnings, and frequent cycle slips across *most* satellites simultaneously—causing `rejc >= 2` / `cpstd > cpstd_valid` to constantly reset phase ambiguities and let code multipath jump the float solution.

### 3.2 Proposed Technical Architecture

1. **Real-Time Environment Classifier (`env_state_t` in `rtk_t`):**
    * Compute continuous **Canopy Score** (fraction of high-elevation > 40 deg satellites with low C/N0 < 38 dB-Hz, elevated `Lstd`, high epoch-to-epoch ΔC/N0 variance, high `LLI_HALFC` rate) and **Wall Asymmetry Score** (mean resultant vector of high-SNR satellite azimuths > 0.5 + bimodal residual spread).
2. **3-Zone IGG-III Robust M-Estimation & NLOS Consistency in `ddres()`:**
    * Replace binary outlier rejection (`fabs(v[nv]) > opt->maxinno[code]`) during `opt->niter` iterations with a **3-zone IGG-III weight function** (full weight <= *k_0* σ, smooth variance inflation between *k_0* σ and *k_1* σ, zero weight > *k_1* σ).
    * Add **cross-frequency C/N0 & Code-Minus-Carrier (CMC) consistency checks** across L1/L2C/L5, E1/E5a/E6, and B1C/B2a/B3I to downweight NLOS/diffracted signals before they enter LAMBDA. Because `GPS L1 / GAL E1 / BDS B1C` share 1575.42 MHz and `GPS L5 / GAL E5a / BDS B2a` share 1176.45 MHz, they exhibit matched antenna/multipath behavior and enable optional tightly-coupled inter-system DD in deep urban canyons.
3. **TDCP / Doppler Velocity-Constrained EKF (`udpos()`):**
    * Compute 3D epoch-to-epoch delta-position Δ*r* from Time-Differenced Carrier Phase (across all phase-locked satellites, even if ambiguities reset on other satellites) and clean Doppler to constrain `udpos()` trajectory propagation instead of relying on loose `prn[3..4]` random-walk acceleration—preventing float position jumps under trees and bridging brief wall-shadow outages.
4. **Multi-Frequency Cycle-Slip Repair & Adaptive Tuning:**
    * Use ZED-X20P 3-band Extra-Widelane + GF + Doppler prediction to **repair integer cycle slips** over 1–2 epoch foliage fades instead of immediately setting `rtk->x[IB] = 0` and `lock = -minlock`.
    * Dynamically scale `eratio[]` (2x–4x higher under canopy/wall), damp or disable `holdamb()`, and enforce Solution Separation (Area 2) whenever the environment classifier leaves Open-Sky mode.

---

## Area 4: PNT Resilience, L5-Only Jamming Fallback, Galileo OSNMA & EWSS (`Phase 7`)

### 4.1 Current Status (Post-Phase 1)

* **Completed in Phase 1:** `decode_inav()` (`src/rcv/ublox.c`) already passes full CRC-24Q-verified E1-B I/NAV words (including word types `> 6`) and 40-bit OSNMA (`HKROOT` + `MACK`) fields (`22,635/22,635` CRC pass on ZED-X20P logs); `B-CNAV2`, `GPS L5 CNAV`, `E5a F/NAV`, `sel_primary_freq()`, and read-only `UBX-MON-RF` jamming telemetry are already in place.
* **Remaining in Phase 7:** Dedicated `L5-only` (`1176.45 MHz`) runtime mode with exact `(f_L1/f_L5)^2` iono/TGD scaling & automatic `MON-RF` L1-jamming fallback (**7A**); native C OSNMA cryptographic engine & spoofing exclusion gate (**7B**); and 122-bit EWSS/EWM CAMF alert decoder & geo-fencing (**7C**).

### 4.2 Proposed Technical Architecture

1. **`L5-Only` Positioning (`1176.45 MHz`) & Automatic L1-Jamming Fallback (`Phase 7A`):**
    * Add an `L5-only` runtime frequency mode (`GPS L5` + `GAL E5a` + `BDS-3 B2a` on canonical lane 2) with exact `(f_L1 / f_L5)^2` single-frequency broadcast ionospheric scaling and L5/E5a/B2a group-delay (`ISC_L5I5/Q5`, `BGD_E1E5a`, `TGD_B2ap/ISC_B2ad`) handling in `pntpos.c`.
    * Monitor `UBX-MON-RF` jamming/AGC health and L1-band residuals to automatically shed compromised `1575 MHz` signals and continue on wideband `1176.45 MHz` (`25.5 cm` carrier wavelength, 10.23 Mcps code).
2. **Native C OSNMA Verification Engine (`Phase 7B`, `src/gal_osnma.c`):**
    * Consume the CRC-24Q-verified 128-bit E1-B I/NAV words and 40-bit OSNMA fields (`HKROOT` + `MACK`) extracted by Phase 1 (`decode_inav()`).
    * Link `libcrypto` (OpenSSL) or embed compact C99 `mbedTLS` / `micro-ecc` primitives (SHA-256, HMAC-SHA-256, CMAC-AES, ECDSA P-256/P-521).
    * Implement the Galileo OSNMA SIS ICD v1.1 state machine: 4-level Merkle tree (`DSM-PKR`), ECDSA verification of `DSM-KROOT`, TESLA key-chain walkback, and delayed tag verification across `ADKD=0` (ephemeris/clock), `ADKD=4` (UTC/GST), `ADKD=12` (Slow MAC), and **`ADKD=2` / `FLX` tags for EWSS authentication**. Cross-verify against `daniestevez/galileo-osnma` and `Algafix/OSNMA` (`OSNMAlib`).
    * Add `AUTH_*` flags per satellite in `nav_t` / `ssat_t` and a `pos2-osnma = off | log | strict` option to automatically exclude spoofed/unauthenticated satellites from `pntpos`, `rtkpos`, and `pppos`.
3. **Galileo EWSS / EWM Decoder (`Phase 7C`, `src/gal_ewss.c`):**
    * Decode the 122-bit EWM (CAMF-encoded) payload (cross-checked against `hirokawa/cssrlib`): Message ID, Country/Authority, Event Category/Sub-category, Severity, Onset/Duration, Target Ellipse Geometry, and Guidance bitmask.
    * Perform real-time point-in-ellipse geo-fencing against `rtk->sol.rr`, bind each alert to its OSNMA `ADKD=2` authentication state, and output `$EWSS` status records in `rtkrcv` and `rtknavi_qt`.

---

## Area 5: Better Support for u-blox ZED-X20P Receiver (Europe Profile)

### 5.1 What Sync Changed vs. Remaining `ublox.c` & Header Gaps

Syncing with `rtklibexplorer` v2.5.1 brought only minor fixes to `src/rcv/ublox.c` (QZSS L1C/B `sigid == 12` -> `CODE_L1E` in `ubx_sig()`, float casts, and `input_ubx()` cleanup) **and introduced a critical BeiDou regression in `src/rtklib.h`**. With our **Europe-only, B1C-only, E1+E5a+E6** target profile, QZSS, NavIC, Galileo `E5b` (unsupported on X20P), and BeiDou `B1I`/`B2I` are out of scope, while GLONASS (`G1`/`G2`, supported in Europe outside Russia/restricted regions) stays low-priority via existing paths. Five focused X20P gaps remain:

1. **CRITICAL Sync Regression — `MAXPRNCMP` lowered to `50` (`src/rtklib.h` line 212):**
    * The sync changed `#define MAXPRNCMP 62` to `#define MAXPRNCMP 50`, which causes `satno(SYS_CMP, prn)` to **reject active BeiDou-3 satellites above C50 (C56–C61)**! Must restore `MAXPRNCMP` to `63` (or `62`).
2. **B1C-Only Frequency-Slot Mapping Breaks Stock RTKLIB (`src/rtkcmn.c`, `src/rcv/ublox.c`, `src/pntpos.c`):**
    * The ZED-X20P can enable either `B1I` or `B1C`, **not both**; we enable **`B1C` only** to conserve internal channels and ignore `B1I`.
    * Stock `code2freq_BDS()` (`src/rtkcmn.c` lines 681–694) maps `B1I -> idx 0`, `B2I -> idx 1`, `B2a -> idx 2`, `B3I -> idx 3`, **`B1C -> idx 4`**. With default `NFREQ = 3`, `sig_idx()` drops both `B1C` (`idx 4`) and `B3I` (`idx 3`) plus Galileo `E6` (`idx 3`), while `pntpos.c`, `rtkpos.c`, and `ppp.c` hardcode `obs->P[0]`/`obs->L[0]`/`obs->code[0]` as the primary slot. Leaving `idx 0` empty kills BeiDou completely (`pntpos.c` lines 149–151 already expect `CODE_L1P` in `obs->code[0]`).
    * In `src/rtkcmn.c` (line 3778), `seliflc()` returns `idx 1` when `opt->nf == 2` (which is empty for both Galileo without `E5b` and BDS-3 without `B2I`).
3. **Minor `ubx_sig()` / `ubx_sig_combined()` Gaps (`src/rcv/ublox.c` lines 178–283):**
    * Missing **GPS L1C** (`sigId` mapping to `CODE_L1L`/`CODE_L1S`/`CODE_L1X`) and **SBAS L5** (`CODE_L5I`).
4. **Mandatory Subframes Dropped in `decode_rxmsfrbx()` (`src/rcv/ublox.c` lines 1190–1247):**
    * **BeiDou B-CNAV1 (`sigid == 5,6`) & B-CNAV2 (`sigid == 7,8`):** Currently dropped — **mandatory without `B1I`** to obtain BDS-3 orbits/clocks and native `TGD_B1Cp`/`ISC_B1Cd`/`TGD_B2ap` directly.
    * **Galileo E6-B C/NAV (`sigid == 8`):** Dropped (needed for HAS).
    * **Galileo I/NAV (`decode_inav()`):** Discards `type > 6` and OSNMA bits (needed for OSNMA/EWSS).
    * **GPS L2C/L5 CNAV (`PREAMB_CNAV == 0x8B`):** Dropped at line 902.
5. **Missing X20P Diagnostics & `CFG-VALSET` Keys:**
    * No `UBX-MON-RF` (`0x0A 0x38`) jamming/AGC decoder or `UBX-MON-VER` (`0x0A 0x04`) auto-detection of X20P `HPG 2.xx` (currently `raw->rcvtype` only handles Gen8 vs. Gen9 `cpstd`).
    * `gen_ubx()` `CFG-VALSET` (lines 1635–1760) accepts only **1 key-value pair per message** and lacks Europe X20P `CFG-SIGNAL-*` keys (`GPS_L5`, `GAL_E5A`, `GAL_E6`, `BDS_B1C` [enabling `B1C`, disabling `B1I`], `BDS_B2A`, `BDS_B3`, optional `GLO`) and `UBX-MON-RF` / `UBX-SEC-OSNMA` / `NAV2` output keys.

### 5.2 Implemented Phase 1 Architecture & Remaining X20P Items

1. **Canonical 6-Band Frequency Layout (`NFREQ = 6`, `MAXPRNCMP = 63`) & Dynamic Band Selection *(Done in Phase 1)*:**
    * Restored `MAXPRNCMP = 63` and raised `NFREQ = 6` across `src/rtklib.h`, `CMakeLists.txt`, and `app/consapp/*/gcc/makefile` (`pos1-frequency=all`, plus `L7/L8` SNR masks and `stats-eratio7/8` in `src/options.c`).
    * Kept RTKLIB's canonical 6-lane table untouched (`B1I=0`, `B2I/B2b=1`, `B2a=2`, `B3I=3`, `B1C=4`, `B2ab=5`) so dual-legacy/modern receivers never collide, and replaced hardcoded `slot 0` / fixed `seliflc()` assumptions in `pntpos.c`, `rtkpos.c`, and `ppp.c` with `sel_primary_freq()`, `sel_iflc_pair()`, and per-signal `bds_tgd()`.
2. **Full European `decode_rxmsfrbx()` Coverage, Scoped GEO Fix & Telemetry *(Done in Phase 1)*:**
    * Implemented **BDS-3 B-CNAV1 (`sigId=6`) & B-CNAV2 (`sigId=8`)** with `Adot`/`ndot` orbit propagation (`eph2pos()`) and collision-free `tgd[0..5]` merging alongside `D1`/`D2`, plus **GPS/QZSS CNAV (`MT30/MT33`)**; added CRC-24Q-verified hooks for Galileo `E6-B` C/NAV HAS pages (`gal_has`) and full `E1-B` I/NAV words + 40-bit OSNMA payloads (`gal_osnma`, including word types `> 6`).
    * Scoped the BDS GEO `+0.5`-cycle carrier-phase shift in `ublox.c` strictly to legacy `CODE_L2I`/`CODE_L7I`, added GPS `L1C` & SBAS `L5` signal mappings, and added read-only `UBX-MON-RF` / `UBX-RXM-COR` decoders.
    * **Verified on ZED-X20P FW 2.12 logs (7,235 1 Hz / 1,615 5 Hz epochs):** 35,573/35,573 HAS CRC pass, 22,635/22,635 OSNMA CRC pass, B-CNAV1/2 vs. B3I-D1 `eph2pos()` max `0.189 m` orbit / `2.05 ns` clock agreement across 13 BDS-3 SVs, and 7,235/7,235 multi-GNSS epochs matching `UBX-NAV-PVT` within `1.82 m` mean under SNR masking.
3. **Remaining Optional X20P & Multi-Receiver Items *(Deferred to Phase 8)*:**
    * Add `UBX-MON-VER` firmware auto-detection and multi-key `CFG-VALSET` Europe `.cmd` startup generation in `gen_ubx()`, plus `src/rcv/unicore.c` driver parity (`LLI_HALFC`, `checkpri`, `decode_galephb`, `ID_BD3EPH`) and `BESTNAVB`/`PPPNAVB` `.pos` converters when multi-receiver RF-splitter benchmarking (e.g., X20P vs. Unicore UM980) is needed.

---

## Area 6: Benchmarking/QC, Unified Satellite Quality & Continuous Field Positioning (`Phase 4` & `Phase 6`)

Consolidating all remaining items from `ideas.md` (§1, §4, §5, §6, §9, §10, §11) introduces two cross-cutting capability tracks that multiply the effectiveness of Areas 1–3:

1. **Measurement Harness & 3-Source Satellite/Signal Quality (`Phase 4A–4B`):**
    * **4A (QC & Scoring First):** Build Linux-native `util/bench/` (Fix %, False-Fix % at 5/10/50 cm, TTFF, pass-to-pass smoothness, rigid-bar `L_0` truth, `UBX-NAV-PVT` converter), `$OBS`/`$RF`/`$AR` telemetry (`outstat >= 3`), raw observable QC (`src/obs_qc.c` via `convbin -qc`/`rnx2qc`), and `zero-base` calibration mode *before* urban tuning so every algorithmic gain is measured empirically.
    * **4B (Unified `sat_qual` + `varerr()`):** Combine `igs20.atx` `pcv_t.type` block/clock/orbit classes (`GPS III/IIF`, `GAL FOC PHM/RAFS/IOV`, `BDS-3 MEO/IGSO/GEO`, `GLO-M/K`), broadcast/SSR `URA`/`SISA`, exact `obs->code[frq]` modulation noise, and an online empirical residual tracker into one shared quality layer powering `varerr()`, composite ref-sat selection, LRO diversity, and PHM clock coasting.
2. **Continuous Field Positioning & Long-Baseline RTK (`Phase 6A–6C`):**
    * **6A (Datum Bridging & Physics-Based Outage Coasting):** Track `Δr_frame = r_RTK − r_SSR` (plus optional 14-parameter Helmert ITRF↔ETRF) with rate-limited slewing to eliminate the ~0.9 m ETRF↔ITRF step on `rtk_ppp_fallback()`, and replace binary `30 s`/`10 s`/`90 s` cutoffs with physics-based tropo/iono/orbit and PHM-clock-stability-weighted SSR coasting.
    * **6B (Hybrid 4-Constellation HAS-PPP & GLIDE Pass-to-Pass):** Reuse Phase 5A's shared TDCP, 3-band cycle-slip repair, and IGG-III inside `ppp.c` to feed uncorrected `BDS-3`/`GLO` `Δφ` constraints alongside HAS-corrected `GPS+GAL` across tree-lined headlands; add standalone zero-correction GLIDE-style pass-to-pass smoothing (`IODE` step absorption + exit tapering); and finish HAS-aided `pntpos()` + throttled/fading between-satellite soft iono priors (`I(sat) - I(ref)`).
    * **6C (Long-Baseline RTK 10–100 km):** Upgrade `udion()`/`udtrop()` with `ionmapf()`, damped Gauss–Markov ionosphere, soft iono priors, and relative `ΔZWD`; add cascaded EWL/WL/NL RTK AR, iono-variance-aware Partial AR, and optional HAS/SSR orbit aiding in `ddres()`.

**Canonical 6-Lane Frequency Layout (`NFREQ = 6`):**

| Lane | GPS | Galileo | BeiDou-3 | GLONASS *(low-priority)* |
| :--- | :--- | :--- | :--- | :--- |
| **0** | `L1` | `E1` | `B1I` *(legacy bases)* | `G1` |
| **1** | `L2C` | `E5b` *(empty on X20P)* | `B2I/B2b` *(empty on X20P)* | `G2` |
| **2** | `L5` | `E5a` | **`B2a`** | `G3` |
| **3** | — | **`E6`** | **`B3I`** | — |
| **4** | — | — | **`B1C`** *(dynamic primary when `B1I` absent)* | — |
| **5** | — | — | `B2ab` | — |

---

## Comprehensive GNSS Data Collection Plan (Revised)

### A. Receiver Logging Configuration for Your ZED-X20P Recordings (Europe)

Configure the ZED-X20P over USB (or high-baud UART) to log raw `.ubx` files with:

1. **Europe Constellations & Bands Enabled:**
    * **GPS:** `L1C/A` (+ `L1C` if enabled), `L2C`, `L5`
    * **Galileo:** `E1B/C`, `E5a`, `E6B/C` *(`E5b` is not supported on ZED-X20P; verify `E6` is enabled)*
    * **BeiDou-3:** `B1C`, `B2a`, `B3I` *(`B1I` disabled — X20P supports `B1I` or `B1C`, not both; `B1C` chosen to conserve internal channels)*
    * **GLONASS (optional, low priority):** `G1`, `G2` *(supported in Europe — geofenced off in Russia and certain restricted countries — kept low-priority due to poor satellite clocks)*
    * *Out of scope (Europe-only):* **QZSS** and **NavIC**
    * **European Base / NTRIP Compatibility Check:** Many legacy European CORS/NTRIP mountpoints (and older F9P bases) stream BDS `B1I` without `B1C`/`B2a`, which will not form BeiDou DD pairs with a `B1C`-only rover. For RTK datasets, verify the base/NTRIP mountpoint transmits **RTCM3 MSM7 with `B1C` (`1P`/`1D`/`1X`) + `B2a` (`5P`/`5D`/`5X`)** and **Galileo `E1` + `E5a`**.
2. **Required UBX Messages in Every `.ubx` Log:**
    * **`UBX-RXM-RAWX`** (`0x02 0x15`) @ 1 Hz (static/PPP) or 5–10 Hz (kinematic/urban).
    * **`UBX-RXM-SFRBX`** (`0x02 0x13`) **on every event / rate = 1** (E6-B HAS, E1-B OSNMA + EWSS, B-CNAV1/2, GPS LNAV/CNAV).
    * **`UBX-NAV-PVT`** (`0x01 0x07`) & **`UBX-NAV-HPPOSLLH`** (`0x01 0x14`) @ 1 Hz (onboard engine baseline).
    * **`UBX-NAV-SIG`** (`0x01 0x43`) & **`UBX-NAV-SAT`** (`0x01 0x35`) @ 1 Hz (`sigId` & auth/correction status verification).
    * **`UBX-MON-RF`** (`0x0A 0x38`) @ 1 Hz & **`UBX-MON-VER`** (`0x0A 0x04`) polled at start.
    * Optional if available in X20P firmware: **`UBX-RXM-COR`** (`0x02 0x34`) & **`UBX-SEC-OSNMA`**.

### B. Existing Datasets Already On Disk (`data/` & `data/truth_20261203/`)

Before collecting new logs, the repository already holds the following verified ZED-X20P and F9P recordings from `2026-12-03` – `2026-12-04`:

| Dataset / Archive | Size & Rate | Contents & Reference Products | Phases Already Supported |
|---|---|---|---|
| **`2026-12-03_074255_1-serial-COM3.ubx`** + [`data/truth_20261203/`](file:///home/alex/github/RTKLIBlinux/data/truth_20261203/README.md) | 47 MB (2 h @ 1 Hz) | Building-edge ZED-X20P FW 2.12 (`rover_x20p_2h.obs/.nav`, `rover_x20p_2h_has.rtcm3`); `ZIM200CHE` (85 km, 1 Hz & 30 s); `PFA300AUT` (99 km, 30 s); `IGS0OPSULT`/`ESA0OPSULT` SP3; `igs20.atx`; Consensus ITRF2020 PPK truth; 35,573 HAS & 22,635 OSNMA pages | **1–3** (verified), **4A** (`obs_qc`), **4B** (`sat_qual`), **6A** (~0.9 m ETRF↔ITRF offset & injectable outages), **6C** (85/99 km RTK), **7A** (L1-stripped replay), **7B** (offline OSNMA pages) |
| **`2026-12-03_103246_1-serial-COM3-5Hz.ubx`** | 5.4 MB (5.4 min @ 5 Hz) | High-rate ZED-X20P on same antenna point (`rover_x20p_5hz.obs/.nav`) paired with `ZIM200CHE` 1 Hz | **1**, **4A** (`obs_qc` 5 Hz), **5A/5C** (5 Hz hold/TDCP checks) |
| **`2026-12-03_134125_1-serial-COM7 F9PL5.ubx`** | 2.0 MB (7.6 min @ 1 Hz) | ZED-F9P L1+L5 (`B1I+B2a`) on adjacent antenna (~20 cm offset; `rover_f9p_l5.obs/.nav`) | **4A** (`obs_qc` cross-receiver sanity), **8A** |
| **`2026-12-03_170649_1-serial-COM3-Corner.ubx`** & **`2026-12-04_114932_1-serial-COM3-Corner-HAS.ubx`** | 8.6 MB + 31 MB (1 Hz) | Live ZED-X20P **E6-B HAS + SBAS/EGNOS** corner captures | **2C/2D** (verified), **6B** (HAS + TDCP / EGNOS prior tuning) |

### C. Planned Benchmark & Field Datasets (`DS-0` through `DS-8`)

| Dataset ID | Status | Target Phase(s) | Scenario & Setup | Duration & Rate | Ground Truth Needed | Why We Need It |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **DS-0: Public Urban Benchmarks** | **DEFERRED DOWNLOAD** | **4A, 5A–5C** | **PPC-Dataset** (Nagoya/Tokyo) & **UrbanNav Tokyo** scored via Phase **4A** `util/bench/` against `f9p_urban.conf` baseline (**88.0% / 75.7%**). | Pre-recorded | Included `reference.csv` | Quantitative A/B regression gate on Fix %, False-Fix %, TTFF, IGG-III, Solution Separation, and TDCP before & alongside X20P field tests. |
| **DS-1: X20P Europe Calibration & Zero-Base** | **PARTIAL** *(have X20P; need splitter pair)* | **4A, 4B, 8A** | Single-receiver `obs_qc` & X20P signal mapping already covered by `2026-12-03_074255`; add an **RF-splitter `zero-base` pair** (two receivers on one antenna, polling `UBX-MON-VER`). | **20–45 min** outdoor *(< 1 h)* or **60 min** from balcony @ **1 Hz** (+ 5 min @ **10 Hz**) | Surveyed coord (±1–2 cm) & `[0,0,0]` zero-baseline | Empirically calibrate `Pstd`/`Lstd` DD noise floors, DISB/IFB, and multi-receiver parity (`ZED-X20P` vs. `F9P`/`UM980`) in Phase **4A** `zero-base`. |
| **DS-2: Open-Sky Galileo HAS PPP Convergence** | **PARTIAL** *(have 2 h building-edge + Corner-HAS)* | **6B** | **Balcony / indoor AC-powered logger** (or multiple `< 45 min` outdoor slices) logging X20P `.ubx` (`E6-B` `RXM-SFRBX`) + simultaneous **NTRIP HAS IDD / IGS VTEC MT1264** + SP3/CLK. | **4–6 hours** *(balcony)* @ **1 Hz** | Surveyed static coord (±1 cm) | Slicing into **24+ cold-start 15-min windows** to measure TTFF / time-to-10 cm across E6-B SIS, NTRIP IDD, `ionvtec()`, `est-stec` soft priors, and PPP-AR. |
| **DS-3: Galileo OSNMA & EWSS Capture** | **PARTIAL** *(22,635 pages on disk)* | **7B, 7C** | Validate offline on existing `2026-12-03_074255` pages using official GSC XML; add **balcony / indoor AC-powered** open-sky tracking >= 6–8 GAL SVs (`E1-B sigId=1`, cold/warm start + EUSPA EWSS test window if scheduled). | **60–90 min** *(balcony)* @ **1 Hz** | Official GSC OSNMA Merkle Root & PubKey XML | Full end-to-end `HKROOT`/`MACK`, ECDSA `DSM-KROOT`, TESLA walkback, `ADKD=0/4/12/2` spoofing tests, and 122-bit EWM geo-fenced alert decoding. |
| **DS-4: Static "Near-Wall" Facade (Short Base)** | **NEED** *(short base)* | **5B, 5C** | **Static rover 0.3 m – 1.5 m from tall building wall** (~180 deg blockage) with **open-sky base (< 5 km)**, either from balcony wall/corner or short outdoor points keeping total exposure **< 1 h**. | **15–30 min/pt** *(< 1 h total outdoor)* @ **5 Hz** | Tape-measured offset from open-sky RTK mark (±1–2 cm) | Triggers specular NLOS & short-baseline RTK false fixes; exact tape truth exposes every false `SOLQ_FIX` and validates `valpos()` + Wall Classifier. |
| **DS-5: Static "Under-Tree" Canopy** | **NEED** *(evergreen winter / leaf-on spring)* | **5A, 5B, 5C** | **Winter:** static rover under **dense evergreen/conifer canopy** (spruce/fir/pine, `< 1 h`), clean base (< 5 km). **Spring (deferred):** deciduous **leaves + branches** once foliage emerges. Tape line between two open-sky RTK stakes. | **20–40 min** *(< 1 h)* @ **5 Hz** | Tape-measured line between open-sky stakes (±2 cm) | Tests rapid C/N0 fading, continuous `LLI_HALFC`, 3-band cycle-slip repair (**5A**), Canopy Classifier (**5B**), and `holdamb()` watchdog (**5C**). |
| **DS-6: Kinematic Transition, Datum-Bridge & Pass-to-Pass Loop** | **NEED** *(evergreen winter / leaf-on spring)* | **5A–5C, 6A, 6B** | **Repeatable car-roof or walking loop** (`< 1 h`, 5+ laps) + parallel **15-min agricultural swath passes**: **Open Sky -> Wall -> Evergreens (winter) / Leaf-on Trees (spring) -> Open Sky** with **local ETRF base (< 10 km)** + live `E6-B` HAS. | **15–30 min** *(< 1 h)* @ **5–10 Hz** | Lap-to-lap repeatability (±3–5 cm) or dual antenna | Tests classifier switching, TDCP `udpos()`, **6A** fixed-RTK ↔ HAS-PPP ETRF/ITRF datum alignment + injected outages, and **6B** Hybrid 4-constellation HAS-PPP / GLIDE pass-to-pass smoothness. |
| **DS-7: Dual-Receiver Fixed Baseline** *(Ideal)* | **NEED** *(ideal)* | **4A, 5B, 5C** | **Two receivers mounted at fixed separation** (e.g., 1.000 m rigid bar on car roof or handheld) logging `.ubx` against stationary base (< 10 km) through urban/evergreen route. | **15–20 min** *(< 1 h)* @ **5–10 Hz** | Exact 3D separation `L_0 ± 2 mm` at every epoch | Unambiguous **epoch-by-epoch kinematic false-fix truth** scored by Phase **4A** `util/bench/` without an INS. |
| **DS-8: Synchronized GNSS + 6-Axis MEMS IMU** | **HW-GATED** | **8B** | **ZED-X20P (5–10 Hz) + low-cost 6-axis MEMS IMU (50–100 Hz raw accel/gyro)** logged simultaneously (car-powered or `< 1 h` walk) across stop-and-go pauses, wall facades, and evergreen/leaf-on trees. | **20–30 min** *(< 1 h)* @ **5–10 Hz GNSS + 50–100 Hz IMU** | Stationary pauses + open-sky RTK / rigid-bar truth | Validates Phase **8B** Tier 1 scalar ZUPT/`prn`/jerk false-fix guard and Tier 2 short-window (0.5–3 s) foliage slip-repair displacement aiding (no orientation/DR output). |

### D. Seasonal & Winter Collection Constraints (Central Europe)

- **Outdoor `< 1 Hour` Session Cap:** All away-from-balcony outdoor recordings must finish in **under 1 hour** (prefer 15–35 min car-powered kinematic loops or brief static stops); any recording **>= 1 hour** (`DS-2`, `DS-3`, or extended `DS-1` / balcony-wall `DS-4`) runs from the **balcony** with an indoor AC-powered logger + coax cable.
- **Deciduous Foliage Deferred to Spring:** Bare winter branches do not produce realistic leaf-on canopy fading or `LLI_HALFC` rates. Full deciduous **leaves + branches** (`DS-5` / `DS-6` leaf-on) wait for **spring**; winter development relies on **DS-0** (public PPC/UrbanNav benchmarks) plus **< 45 min** tests under **dense evergreens/conifers**.
- **Antenna Snow/Ice & Ground Multipath Hygiene:** Brush wet snow/ice off the antenna radome before calibrated runs (avoiding 1–3 cm phase-center shifts and uneven band attenuation), and log ground surface conditions (`dry` / `wet` / `snow`) since wet snow raises ground-reflection multipath.
- **Cold Thermal Soak & Seasonal Atmosphere:** Allow **5–10 min thermal soak** when taking receivers from warm indoor air into cold outdoor air (preventing early TCXO frequency drift from mimicking Doppler jumps); note winter captures test dry ZWD + active daytime mid-latitude TEC, with high-humidity summer `est-ztd` verification deferred to warmer months.
- **Zero-Collection Phase 7A Tests:** Baseline **7A (`L5-Only`)** tests require **no new winter field trips**—evaluate directly via L1-stripped replay of existing ZED-X20P logs (`rover_x20p_2h.obs` / `rover_x20p_5hz.obs` / `Corner-HAS.ubx`), with optional real L1-interference captures later.

---

## Implementation Roadmap (Adjusted 8-Phase Architecture)

### Dependency DAG & Parallel Execution Tracks

```text
[COMPLETED] Phase 1: MAXPRNCMP=63, Canonical NFREQ=6 & ZED-X20P Driver
   ├──> [COMPLETED] Phase 2: Galileo HAS, Iono Priors, Multi-Band IFBs & PPP-AR (2A–2D)
   ├──> [COMPLETED] Phase 3: RTK False-Fix Elimination (valpos, BSR/FF-RT, Subset, Safe Hold)
   │       │
   │       └──> Phase 4: Measurement Harness, Telemetry & Unified Signal/SV Quality (4A–4B)
   │               ├──> Phase 5: Adaptive Urban/Canopy Engine & Hardened Integrity (5A–5C)
   │               │       └──> Phase 6B/6C: Hybrid HAS-PPP, GLIDE Pass-to-Pass & Long-Baseline RTK
   │               │                ▲ (reuses 5A shared IGG-III, TDCP, 3-band EWL/WL slip repair)
   │               └──> Phase 6A: Seamless RTK↔SSR Datum Bridging & Physics-Based Outage Coasting
   │                       (depends only on Phase 2D + 4B clock classes; can run ahead of 5 if desired)
   │
   ├──> Phase 7: PNT Resilience, Security & Emergency Services (7A L5-Only/Jamming, 7B OSNMA, 7C EWSS)
   │       (independent branch off Phase 1 — 7A/7B/7C can run in parallel or be pulled forward anytime)
   │
   └──> Phase 8: Hardware Extensions, Multi-Receiver Parity & Automation (8A Parity, 8B MEMS IMU — Optional / Hardware-Gated)
           (8A: X20P MON-VER + multi-key CFG-VALSET, unicore.c parity; 8B: Low-cost MEMS IMU position-only aiding — requires IMU hardware)
```

### Completed Phases (1 – 3)

1. **Phase 1 — Regression Fix & Europe ZED-X20P Foundation *(Completed & Verified)*:** Restored `MAXPRNCMP = 63` and raised `NFREQ = 6` in `src/rtklib.h` / build configs with canonical 6-lane preservation and dynamic `sel_primary_freq()` / `sel_iflc_pair()`; unlocked `decode_rxmsfrbx()` for **E6-B C/NAV HAS**, **full E1-B I/NAV + OSNMA**, **BDS-3 B-CNAV1/2**, and **GPS CNAV**; completed `ubx_sig()` for GPS `L1C`/SBAS `L5`, scoped BDS GEO `+0.5` cycle shift to `B1I`/`B2I`, and added read-only `MON-RF`/`RXM-COR` telemetry. Validated on real ZED-X20P FW 2.12 logs.
2. **Phase 2 — Galileo HAS, `ionvtec()`/SBAS Prior & Multi-Band PPP-AR *(2A–2D Completed & Verified)*:** Phase 2A + 2B delivered the native Reed–Solomon E6-B HAS decoder (`gal_has.c`), live `rtkrcv` SSR ingestion, `convbin -ssr` RTCM3 export, and `300 s` HAS validity + Galileo `I/NAV` matching (`ephemeris.c`). Phase 2C + 2D wired `ionvtec()` + SBAS/EGNOS/WAAS + IONEX/Klobuchar ionospheric priors and anchored per-(constellation, frequency) IFBs (`ND(opt)`) into `src/ppp.c`, implemented EWL/WL/NL fixing in `src/ppp_ar.c` (with `-AR_NOPBIAS` experimental opt-in), and added automatic RTK-to-HAS-PPP base-outage fallback in `src/rtkpos.c`. Verified via `ctest` (55/55), `data/truth_20261203/`, and `2026-12-03_170649_1-serial-COM3-Corner.ubx`.
3. **Phase 3 — RTK Reliability & False-Fix Prevention *(Completed & Verified)*:** Symmetrized `Q` in `LD()`, enforced carrier-phase residual & chi-square validation in `valpos()`, blocked non-integer `IONOOPT_IFLC` AR in `manage_amb_LAMBDA()`, aligned `ddidx()` ref-sat selection with min-variance/max-el + `restamb()`, added `lambda_ex()` Teunissen BSR + FF-RT + `nb >= 3` ambiguity chi-square gates (`s0/nb > 25 || (s0/nb > 12 && ratio < 10)`) + quality-sorted Partial AR + `GPS+QZS` vs `GAL+BDS` `subset_sep_check()` in `resamb_LAMBDA()`, and added a `1e-4` covariance floor, pre-hold stability gate, and `flush_holdamb()` watchdog to `holdamb()`. Verified via `ctest` (`70/70`), `test_phase3` (`8/8` assertions), short-baseline `opts1`/`opts2` (`100.0%` `Q=1`), and 85 km `ZIM200CHE` replays (**`0` false `Q=1` fixes** on 20-min 1 Hz and across all 4 full 2-hour 30 s `dual-freq` static/kinematic runs, down from `501`/`561`/`408`/`739` pre-Phase-3).

### Adjusted Remaining Phases (4 – 8)

4. **Phase 4 — Measurement Harness, Telemetry & Unified Signal/Satellite Quality Foundation *(Next — Enabler for All Tuning)*:**
    * **4A — Unified Benchmark Suite, Extended Telemetry & Observable QC (`util/bench/`, `src/obs_qc.c`, `src/rtkpos.c`):**
        * Replace hardcoded Windows `util/ppc-dataset/score_ppc_sol.py` with a Linux-native CLI scorer (`util/bench/`) supporting static truth, kinematic CSV/POS, dual-receiver rigid-bar `||r_1 - r_2|| = L_0` truth, and `UBX-NAV-PVT` → `.pos` conversion; report Fix %, False-Fix % (5/10/50 cm), TTFF / post-outage re-fix latency, pass-to-pass epoch smoothness, and 3D/ENU CDFs (50/95/99%) with Markdown/HTML A/B diffs.
        * Add optional `$OBS`, `$RF`, `$AR` telemetry records at `outstat >= 3` (preserving `$SAT` backward compatibility) exposing `obs->code`, `Pstd`/`Lstd`, `LLI_HALFC`, `lockt`, RF jamming health, and AR diagnostics.
        * Add built-in raw observable QC (`src/obs_qc.c` via `convbin -qc` / `rnx2qc`: `MP1/2/5/6` multipath binned by el & C/N0, multi-detector slip/`LLI_HALFC` rates, completeness, clock jumps, `Pstd`/`Lstd` calibration) plus `zero-base` diagnostic mode in `rnx2rtkp` to measure empirical DD noise floors and DISB/IFB on ZED-X20P logs.
    * **4B — Unified 3-Source Satellite & Signal Quality Engine (`sat_qual` + `varerr()` across `rtkpos.c`, `ppp.c`, `pntpos.c`):**
        * Build a non-stale 3-source satellite quality layer: (1) `igs20.atx` `pcv_t.type` block/orbit/clock class (`GPS Block III/IIF/IIR`, `GAL FOC PHM/RAFS/IOV/E14/E18`, `BDS-3 MEO/IGSO/GEO`, `GLO-M/K`), (2) broadcast/SSR `URA`/`SISA`, and (3) online empirical post-fit residual variance tracker.
        * Pass exact `obs->code[frq]` into `varerr()` for constellation/modulation-specific noise weighting (differentiating `E1/E5a/E6`, `L1 C/A` vs `L2C/L5`, `B1C/B2a/B3I`; downweighting BDS GEO and `Block IIF` L5 eclipse IFCB) and include ephemeris `var[i]` (baseline-scaled `(bl/R_orbit)^2` in RTK, full in SPP/PPP).
        * Upgrade DD/BS reference-satellite selection to a composite quality score (elevation, rover/base SNR, lock count, `Lstd`/`Pstd`, absence of `LLI_HALFC`/slip/rejection flags, hardware tier).
    * **Exit Gate:** Baseline A/B scorecard generated on `DS-0` and `data/truth_20261203/`; empirical ZED-X20P noise floors calibrated via `obs_qc`; `varerr()` / ref-sat gains verified with zero regressions (`ctest` 100%).

5. **Phase 5 — Adaptive Urban/Canopy Engine & Hardened Integrity *(Shared Robust Primitives + Area 2/3 Closure)*:**
    * **5A — Engine-Agnostic Robust Primitives (Designed Once for RTK, Hold Validation & Phase 6 PPP):**
        * Shared **3-zone IGG-III robust M-estimator** (replaces binary `maxinno` in RTK `ddres()`, reusable in PPP `pppos()` and SPP `pntpos()`).
        * Shared **ambiguity-free multi-constellation TDCP / Doppler Δr module** (constrains RTK `udpos()`, powers 5C hold-drift checks, and powers 6B Hybrid 4-constellation HAS-PPP).
        * Shared **3-band EWL/WL + GF + Doppler cycle-slip repair & EWL/WL combination helper** (repairs 1–2 epoch foliage slips without ambiguity resets, and feeds 5C one-shot hold validation & 6C long-baseline AR).
    * **5B — Real-Time Environment Classifier & Adaptive Urban/Canopy Tuning (`env_state_t`):**
        * Compute continuous **Canopy Score** (high-el low C/N0, ΔC/N0 variance, `Lstd`, `LLI_HALFC` rate) and **Wall Asymmetry Score** (azimuth resultant vector + bimodal residual spread).
        * Add cross-frequency C/N0 & Code-Minus-Carrier (CMC) NLOS weighting across `L1/L2C/L5`, `E1/E5a/E6`, `B1C/B2a/B3I`; dynamically adapt `eratio[]`, `elmaskar`/SNR gates, `thresar`/`minfix`, `prn`, and `holdamb()` damping/suppression; evaluate optional tightly-coupled common-frequency inter-system DD (`1575.42` / `1176.45 MHz`, gated on homogeneous baselines or estimated ISB).
    * **5C — Hardened Solution Separation & One-Shot Stateless Hold Validation:**
        * Extend `subset_sep_check()` with **Leave-Primary-Reference-Out (LRO)** (excluding #1 primary ref SV and promoting diverse #2 ref SV), **Azimuth-Interleaved Disjoint-Sky Split** (zero shared SVs when single constellation dominates), **Mahalanobis `Q_A + Q_B` chi-square scaling**, and targeted FDE / Partial AR feedback.
        * Add memoryless, EKF-independent hold validators to trigger `flush_holdamb()` immediately: (1) one-shot wideband code DGNSS check (`L5/E5a/E6/B2a/B3I`, `> 3σ`), (2) one-shot multi-band EWL/WL carrier fix (~5–15 cm), (3) single-epoch instantaneous disjoint subset fix, and (4) adjacent-epoch TDCP/Doppler displacement check against `r_held(t) - r_held(t-1)`.
    * **Exit Gate:** Scored via Phase 4A `util/bench/` on **DS-0** (beat `88.0%` PPC / `75.7%` UrbanNav while slashing false-fix %) and **DS-4, DS-5, DS-6, DS-7**.

6. **Phase 6 — Continuous Field Positioning: Datum Bridging, Outage Coasting, Hybrid HAS-PPP & Long-Baseline RTK:**
    * **6A — Seamless RTK ↔ SSR Datum Bridging & Physics-Based Outage Coasting *(High Priority — Fixes Active Phase 2D Datum Jump)*:**
        * Continuously track local `Δr_frame = r_RTK − r_SSR` (plus optional 14-parameter Helmert ITRF↔ETRF transform) and apply rate-limited smooth slewing/blending across RTK ↔ HAS-PPP transitions so `rtk_ppp_fallback()` never steps ~0.9 m between ETRF2000/2014 and ITRF2020/GTRF.
        * Replace binary RTCM/SSR cutoffs (`pos2-maxage = 30 s`, `MAXAGESSR_HRCLK = 10 s`, `MAXAGESSR = 90/300 s`) with component-wise physics-based coasting: preserve ZWD (`15–30 min`) & STEC/VTEC (`5–15 min`), velocity-extrapolated orbits (`5–15 min`), and **clock-stability-weighted SSR coasting** (`σ²_clk(Δt) = σ₀² + q_clk(block)·Δt²` leveraging Phase 4B's Galileo FOC PHM, GPS Block III & BDS-3 MEO classes).
    * **6B — Hybrid 4-Constellation HAS-PPP, GLIDE-Style Pass-to-Pass & HAS Polish (`src/ppp.c`, `src/pntpos.c`):**
        * Wire Phase 5A's shared TDCP, 3-band cycle-slip repair, and IGG-III into `src/ppp.c`.
        * **Hybrid 4-constellation HAS-PPP:** Keep absolute PPP anchored on HAS-corrected `GPS + Galileo` while feeding uncorrected `BDS-3` (and optional `GLO`) TDCP `Δφ` displacement constraints into `udpos_ppp()` for 4-constellation headland continuity.
        * **Standalone Multi-Frequency Pass-to-Pass Mode (GLIDE-style, zero corrections):** Divergence-free / `IFLC` carrier smoothing, jump-free bias init, elevation/SNR exit tapering, and explicit `IODE`/`IODnav` ephemeris step absorption.
        * **HAS-PPP remaining items:** Apply HAS orbit/clock/cbias in `pntpos()` for tighter standalone init; add throttled/fading **between-satellite** soft iono constraint (`I(sat) - I(ref)`, canceling receiver DCB) to accelerate uncombined `est-stec` convergence; benchmark `ppp_ar.c` once live HAS SL2 / IGS `pbias` logs are available.
    * **6C — Long-Baseline RTK Optimization (10–100 km):**
        * Upgrade `udion()` / `udtrop()` with `ionmapf()` process noise, damped Gauss–Markov ionosphere, soft a priori iono constraint, and baseline-correlated relative rover-base ZWD (`ΔZWD`).
        * Add cascaded EWL / WL / NL AR in `rtkpos.c` (reusing EWL/WL logic from `ppp_ar.c` / Phase 5A), add iono-variance weighting to Partial AR, and support optional HAS/SSR orbits inside long-baseline RTK `ddres()`.
    * **Exit Gate:** Verified on `data/truth_20261203/` (`ZIM200CHE` 85 km / `PFA300AUT` 99 km + injected 5–15 min base/SSR outages + `Corner-HAS.ubx`), **DS-2** (24+ cold-start 15-min HAS slices), and **DS-6** (headland/swath pass-to-pass loop).

7. **Phase 7 — PNT Resilience, Security & Emergency Services *(Independent Branch off Phase 1 — Can Run in Parallel)*:**
    * **7A — L5-Only Positioning (`1176.45 MHz`) & Automatic L1-Jamming Fallback *(Quick Standalone Win)*:**
        * Add `L5-only` runtime frequency mode (`GPS L5` + `GAL E5a` + `BDS-3 B2a` on canonical lane 2, building on Phase 1's `B-CNAV2`/`GPS CNAV`/`E5a F/NAV` decoders and `sel_primary_freq()`) with exact `(f_L1 / f_L5)^2` single-freq ionospheric scaling and L5/E5a/B2a `ISC`/`BGD`/`TGD` application in `pntpos.c`.
        * Trigger automatic fallback from compromised `1575 MHz` L1 signals to `1176.45 MHz` wideband L5/E5a/B2a when `UBX-MON-RF` jamming/AGC metrics or L1-band residuals spike.
    * **7B — Native C Galileo OSNMA Engine (`src/gal_osnma.c`) & Spoofing Gate:**
        * Implement OSNMA SIS ICD v1.1 (`DSM-PKR` Merkle tree, `DSM-KROOT` ECDSA P-256/P-521, TESLA key-chain walkback, `ADKD=0/4/12` & `ADKD=2`/`FLX`) using `libcrypto` / `mbedTLS` + `pos2-osnma = off | log | strict` spoofing exclusion across `pntpos`, `rtkpos`, and `pppos`.
    * **7C — Galileo EWSS / EWM Alert Decoder (`src/gal_ewss.c`):**
        * Decode 122-bit CAMF EWM alert payloads, run point-in-ellipse geo-fencing against `rtk->sol.rr`, bind to OSNMA `ADKD=2` auth state, and emit `$EWSS` records in `rtkrcv` / `rtknavi_qt`.
    * **Exit Gate:** Validate 7A on L1-stripped ZED-X20P replays (`data/truth_20261203/`); validate 7B/7C on **DS-3** (plus existing 22,635 CRC-verified OSNMA pages from Phase 1 logs) and official GSC/EUSPA test vectors.

8. **Phase 8 — Hardware Extensions, Multi-Receiver Parity & Automation *(Optional / Hardware-Gated)*:**
    * **8A — Driver Parity & X20P Configuration Automation:**
        * Add `UBX-MON-VER` firmware auto-detection (`HPG 2.xx`) and multi-key `CFG-VALSET` Europe X20P `.cmd` startup generation in `gen_ubx()`.
        * Close `src/rcv/unicore.c` driver parity gaps (`LLI_HALFC`, `checkpri()` drops on `E6B`/`B1C`/`B2b`, `F/NAV` shadowing `I/NAV` in `decode_galephb()`, `ID_BD3EPH` mapping, `Pstd`/`Lstd` calibration) and add `BESTNAVB`/`PPPNAVB` → `.pos` converters to `util/bench/` for RF-splitter multi-receiver head-to-head benchmarking (e.g., ZED-X20P vs. Unicore UM980).
    * **8B — Low-Cost MEMS IMU Position-Only Aiding *(Hardware-Gated — Requires Adding 6-Axis MEMS IMU)*:**
        * No orientation output or long-term dead reckoning; targets strictly position reliability & continuity in RTK and HAS-PPP / pass-to-pass under partial obstructions (building on Phase 5A primitives).
        * *Tier 1 (Orientation-Free Scalar Aiding, zero mounting calibration):* Short-window `|a|` / `|ω|` ZUPT static locking (`udpos()` process-noise collapse + stationary false-fix guard), dynamic-regime `prn` scaling from `||a| - g|` and `|ω|`, and kinematic jerk/turn-rate sanity bounds to reject NLOS jumps and trigger `flush_holdamb()`.
        * *Tier 2 (Short-Window 0.5–3 s Displacement Aiding):* Gravity-leveled, GNSS-velocity-bootstrapped 1–2 s displacement prediction (~2–5 cm) to constrain foliage cycle-slip repair (±1 cycle across all bands) and tighten post-outage `Qb` for 1–2 epoch RTK/HAS-PPP re-fix.

---

### Traceability Matrix: `ideas.md` (All 12 Tracks) → Adjusted Phases

| `ideas.md` Track | Core Capabilities | Target Phase(s) | Key Shared Primitive / Dependency |
| :--- | :--- | :--- | :--- |
| **§1. Constellation, Signal & SV Quality Weighting** | `obs->code` noise factors, URA in `varerr()`, composite ref-sat ranking; IGG-III M-estimation | **4B** (weighting/ref-sat), **5A** (IGG-III) | Unified `sat_qual` + `varerr()` across RTK/PPP/SPP |
| **§2. Open-Sky vs. Obstructed Environment Detection** | `env_state_t` (Open-Sky / Wall / Canopy) & adaptive `eratio`/masks/`thresar`/`holdamb`/`prn` | **5B** | Calibrated via **4A** `obs_qc` & scored via `util/bench/` |
| **§3. Multi-Subset Solution Separation** | Phase 3 `valpos` + `GPS+QZS` vs `GAL+BDS` (Done); LRO, Azimuth-Interleaved split, Mahalanobis `Q_A+Q_B`, FDE/PAR | **3** (Done), **5C** (Remaining) | Uses **4B** diverse ref-sat tiers & **5B** `env_state_t` |
| **§4. Galileo HAS Integration** | Phase 2A–2D core (Done); HAS-aided `pntpos()`, soft between-SV iono constraint, SL2 `pbias`, HAS orbits in long-baseline RTK | **2A–2D** (Done), **6B / 6C** (Remaining) | Pairs with **6A** datum alignment & coasting |
| **§5. Long-Baseline Performance Tweaks** | Baseline-scaled URA (`varerr`); `ionmapf()` Gauss–Markov iono, relative `ΔZWD` tropo, cascaded EWL/WL/NL RTK AR, iono-aware PAR | **4B** (URA), **6C** (Atmo + WL/NL AR) | Reuses `ppp_ar.c` / **5A** EWL/WL & **6A** atmo physics |
| **§6. Receiver QC & Benchmarking Toolkit** | `util/bench/` CLI scorer, `$OBS`/`$RF`/`$AR` telemetry, `obs_qc`, `zero-base`; `unicore.c` parity & `BESTNAVB` | **4A** (Core Harness/QC), **8** (Unicore parity) | Enables quantitative A/B gates for Phases **4B–7** |
| **§7. L5-Only Acquisition & Positioning (`1176.45 MHz`)** | Phase 1 `B-CNAV2`/`CNAV`/`F/NAV` & `sel_primary_freq()` (Done); `L5-only` mode + iono/TGD + `MON-RF` L1-jamming fallback; urban IS-DD | **1** (Done), **7A** (`L5-only`/Jamming), **5B** (Urban IS-DD) | Independent branch off Phase 1; pairs with OSNMA resilience |
| **§8. One-Shot Stateless Hold Validation** | Wideband code DGNSS, one-shot EWL/WL fix, instantaneous disjoint subset, TDCP/Doppler hold-drift check | **5C** | Reuses **5A** TDCP & EWL/WL + **4B** wideband weighting |
| **§9. Per-SV Hardware, Clock & Orbit-Class Modeling** | 3-source non-stale model (`igs20.atx` + URA/SISA + online residuals) for GPS III/IIF, GAL PHM/IOV, BDS GEO/MEO, GLO-M/K | **4B** | Feeds **4B** `varerr()`/ref-sat, **5C** LRO & **6A** PHM coasting |
| **§10. Pass-to-Pass (GLIDE) & Hybrid HAS-PPP Continuity** | Hybrid 4-constellation TDCP HAS-PPP (`BDS-3`/`GLO` `Δφ`), standalone GLIDE pass-to-pass mode, headland slip continuity | **6B** | Reuses **5A** TDCP, 3-band slip repair & IGG-III |
| **§11. Graceful Outage Coasting & RTK↔SSR Datum Alignment** | `Δr_frame` / Helmert datum bridging + slewing; component-wise tropo/iono/orbit/PHM-clock outage coasting | **6A** | Uses **4B** clock classes; fixes **2D** ~0.9 m fallback step |
| **§12. Low-Cost MEMS IMU Position-Only Aiding** *(HW-gated)* | Tier 1 scalar ZUPT, `prn` scaling, jerk guard; Tier 2 0.5–3 s displacement for slip repair & fast re-fix (no orientation/DR) | **8B** | Builds on **5A** slip repair & **5C** hold validation; gated on IMU HW |
