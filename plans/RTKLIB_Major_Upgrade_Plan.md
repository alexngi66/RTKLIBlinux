# RTKLIB Major Upgrade & GNSS Data Collection Report (Draft 3)

This revised plan updates the upgrade baseline after syncing `RTKLIB-EX-LINUX` with `rtklibexplorer` (`HEAD = 38875383`, RTKLIB-EX v2.5.1) and locks in the **Europe-only u-blox ZED-X20P** target hardware/signal profile (`GPS L1/L2C/L5`, `GAL E1/E5a/E6` [no `E5b`], `BDS-3 B1C/B2a/B3I` [`B1C`-only, ignoring `B1I`], plus optional low-priority `GLO G1/G2` [supported in Europe, geofenced off in Russia/restricted regions, de-emphasized due to poor satellite clocks]; `QZSS` and `NavIC` are out of scope). While the sync delivers major improvements to PPP/SSR bias handling, urban benchmark configs, and basic RTK/Doppler robustness, **most ZED-X20P all-band driver gaps and all core algorithmic upgrades across the 5 target areas still remain**.

---

## Sync Audit: What `rtklibexplorer` v2.5.1 Delivered vs. Remaining Gaps

| Upgrade Area | Delivered by `rtklibexplorer` v2.5.1 Sync | Still Missing / Regressed (To Build in Upgrade) |
| :--- | :--- | :--- |
| **Area 1: Galileo HAS & Fast PPP** | Direct absolute SSR `cbias` across all `nf` in `corr_meas()` & `udiono_ppp()` (`src/ppp.c`); `code2bias()` for 6 constellations (`src/preceph.c`); RTCM MT 1265–1270 SSR phase biases & MT 1264 / IGS 4076-201 VTEC (`src/rtcm3.c`); `ionvtec()` evaluator (`src/ionex.c`) & `rtksvr.c` forwarding; multi-freq `detslp_gf/mw()`; decoupled `pppos()` iter-0 rejection; `satposs()` `var[i]` fix. **[Completed in Phase 2A–2D]:** Native `GF(2^8)` systematic `RS(255,32)` E6-B HAS MT1 decoder (`src/gal_has.c`); live `rtkrcv` SSR ingestion (`rtksvr.c`); `convbin -ssr` RTCM3 exporter (`convrnx.c`); HAS `300 s` validity & Galileo `I/NAV` enforcement (`ephemeris.c`); hierarchical `ionvtec()`/`sbsioncorr()`/`iontec()`/Klobuchar prior + anchored multi-band `ND(opt)` IFBs (`ppp.c`); EWL/WL/NL `ppp_ar.c` (pbias-gated + `-AR_NOPBIAS`); automatic RTK-to-HAS-PPP fallback (`rtkpos.c`). | *(Completed in Phase 2A–2D; awaiting live HAS SL2 / IGS SSR `pbias` stream for on-air NL PPP-AR evaluation.)* |
| **Area 2: RTK False-Fix Elimination** | `ddres()` selects DD reference satellite by minimum `varerr()` instead of max elevation (`src/rtkpos.c`); `resamb_LAMBDA()`, `holdamb()`, `manage_amb_LAMBDA()` gate `minfixsats`/`minholdsats`/`mindropsats` on unique satellite count instead of DD pair count `nb`; closest-epoch base pairing (`src/rtksvr.c`); `nfix = 0` reset when `stat != SOLQ_FIX`. **[Completed in Phase 3]:** `LD()` `Q` symmetrization & `lambda_ex()` BSR (`src/lambda.c`); `IONOOPT_IFLC` non-integer AR guard (`manage_amb_LAMBDA()`); `valpos()` fixed carrier residual & chi-square rejection (`is_fix`); `ddidx()` min-variance/max-el ref sat + direct `ix` mapping in `restamb()`; quality-sorted Partial AR; `nb >= 3` FF-RT/BSR + ambiguity chi2 gate (`s0/nb > 25 || (s0/nb > 12 && ratio < 10)`) + `GPS+QZS` vs `GAL+BDS` `subset_sep_check()`; `holdamb()` `1e-4` floor, pre-hold stability gate (`hold_stab_cnt`), and `flush_holdamb()` watchdog. | *(Completed in Phase 3; multi-azimuth subset fallback and live urban dataset scoring deferred to Phase 4.)* |
| **Area 3: Urban Wall & Canopy** | Median m/s `detslp_dop()` (`qsort`, skips base unless moving-base) in `src/rtkpos.c`; static urban configs (`data/config/f9p_urban.conf`, `septentrio_urban.conf`, `trimble_urban.conf`); `util/ppc-dataset/` benchmark scoring harness (**PPC-Dataset 88.0%**, **UrbanNav Tokyo 75.7%**). | Real-time Open-Sky vs. Wall-Asymmetry vs. Canopy classifier (`env_state_t`); 3-zone IGG-III robust M-estimation inside `ddres()` (still binary `maxinno`); cross-freq C/N0 & CMC NLOS weighting; TDCP/Doppler delta-pos constraint in `udpos()`; multi-freq cycle-slip repair instead of immediate ambiguity reset under trees. |
| **Area 4: Galileo EWSS + OSNMA** | *None* (unchanged by sync). | `decode_inav()` (`src/rcv/ublox.c`) still discards `type > 6` & 40-bit OSNMA field; no OSNMA state machine (`DSM-PKR`, `DSM-KROOT`, TESLA `MACK`, `ADKD=0/4/12/2`); no 122-bit EWSS/EWM CAMF decoder, geo-fencing, or spoofing exclusion gate. |
| **Area 5: u-blox ZED-X20P Support** | Minor float casts (`SNR`/`Lstd`/`Pstd`), QZSS L1C/B (`sigid == 12` -> `CODE_L1E`) in `ubx_sig()`, BDS D2 `iode` fix (`src/rcvraw.c`), BDT 8192-week rollover fix (`src/rtcm3.c`). **[Completed in Phase 1]:** `MAXPRNCMP = 63`, canonical `NFREQ = 6` + dynamic `sel_primary_freq()`/`sel_iflc_pair()` (`rtkcmn.c`, `pntpos.c`, `rtkpos.c`, `ppp.c`), scoped BDS GEO shift, `B-CNAV1/2`, `GPS CNAV`, `E6-B` HAS hook, full `E1-B` OSNMA hook, `GPS L1C`/`SBAS L5`, and `MON-RF`/`RXM-COR` telemetry. | Remaining optional items deferred to later hardware/UX cleanup: `UBX-MON-VER` auto-detection and multi-key `CFG-VALSET` Europe X20P `.cmd` generator in `gen_ubx()`. |

---

## Executive Summary & Open-Source Reference Ecosystem

The five upgrade areas remain tightly coupled around the **u-blox ZED-X20P** receiver operating in **Europe**:

1. **ZED-X20P Driver & All-Band Foundation (`Phase 1` — Completed):** Restored `MAXPRNCMP = 63`, adopted RTKLIB's canonical 6-lane frequency layout (`NFREQ = 6`) with observation-driven `sel_primary_freq()` / `sel_iflc_pair()` (so receivers outputting both `B1I` and `B1C` never collide), and unlocked `B-CNAV1/2`, `GPS CNAV`, `E6-B` HAS, full `E1-B` OSNMA hooks, and `MON-RF`/`RXM-COR` telemetry in `src/rcv/ublox.c`.
2. **Galileo HAS + VTEC + Fast PPP-AR (`Phase 2` — 2A–2D Completed & Verified):** Phase 2A + 2B (`src/gal_has.c`, `convbin -ssr`, `rtksvr.c`, `ephemeris.c` `I/NAV` fix) is implemented and verified against `IGS0OPSULT` SP3 (`7.1 cm` 3D orbit RMS) and dual-baseline PPK truth (`0.424 m` 2D / `0.491 m` 3D). Phase 2C + 2D adds `ionvtec()` + SBAS/EGNOS/WAAS/IONEX/Klobuchar ionospheric priors and anchored per-(constellation, frequency) IFBs (`src/ppp.c`), EWL/WL/NL `ppp_ar.c` fixing (pbias-gated with `-AR_NOPBIAS` experimental opt-in), and automatic RTK-to-HAS-PPP base-outage fallback (`src/rtkpos.c`).
3. **RTK False-Fix Elimination (`Phase 3` — Completed & Verified) & Adaptive Urban Engine (`Phase 4`):** Builds on the sync's `varerr()` reference satellite selection and unique-satellite AR gating with `LD()` symmetrization, `IONOOPT_IFLC` AR blocking, `valpos()` fixed residual/chi-square rejection, `lambda_ex()` BSR + FF-RT + `nb >= 3` ambiguity chi-square gates, quality-sorted Partial AR, `GPS+QZS` vs `GAL+BDS` subset separation, and `holdamb()` stability/watchdog recovery (**`0` false fixes** across all 20-min 1 Hz & full 2-hour 30 s `ZIM200CHE` replays vs `501`–`739` pre-Phase-3; `100%` `Q=1` preserved on `opts1`/`opts2`; `70/70` `ctest` pass), preparing the ground for Phase 4's urban environment classifier.
4. **Galileo EWSS + OSNMA (`Phase 5`):** Adds native C cryptographic authentication (`ADKD=0/4/12/2`) and emergency alert decoding/geo-fencing to `RTKLIB`.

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

### 2.1 Remaining Codebase Vulnerabilities (Post-Sync)

Although `rtklibexplorer` v2.5.1 upgraded `ddres()` reference-satellite selection (minimum `varerr()`) and switched `minfixsats`/`minholdsats`/`mindropsats` to unique satellite counts, four critical false-fix failure modes remain in `src/rtkpos.c`:

1. **`valpos()` is still a no-op:** In `src/rtkpos.c` (lines 2033–2054), `valpos()` detects post-fit residuals > 4σ, logs `"large residual"`, and **unconditionally returns `stat = 1`** for both float (line 2206) and fixed (line 2250) solutions.
2. **`ddidx()` & `manage_amb_LAMBDA()` remain naive:**
    * While `ddres()` now picks the minimum-variance reference satellite, `ddidx()` (lines 1577–1591) still picks the **first array-order (lowest PRN)** satellite meeting `lock >= 0` and `el >= elmaskar`.
    * `manage_amb_LAMBDA()` (lines 1925–1968) still drops satellites round-robin (`rtk->excsat`) rather than by residual, `Lstd`, C/N0, or conditional variance.
3. **Single-metric ratio test with optimistic `Qb`:** `resamb_LAMBDA()` relies solely on `s[1]/s[0] >= thres` (`ar_poly_coeffs`). With 30+ all-band satellites from the ZED-X20P, unmodeled multipath correlation across bands makes `Qb` over-confident, letting wrong integer sets pass the lowered ratio threshold.
4. **Unchecked `holdamb()` feedback loop:** Once `nfix >= minfix`, `holdamb()` (lines 1655–1709) injects tight `varholdamb` pseudo-measurements with **no check on integer consistency across epochs** and **no un-hold recovery path**, permanently locking wrong fixes.

### 2.2 Proposed Technical Architecture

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

## Area 4: Galileo EWSS (Emergency Warning Satellite Service) with OSNMA Authentication

### 4.1 Remaining Codebase Gaps (Unchanged by Sync)

* **`decode_inav()` truncation (`src/rcv/ublox.c` lines 962–973):** Still executes `if (type > 6) return 0;`, discarding all non-ephemeris Word Types (WT 7–20, WT 22, WT 63, and EWSS / EWM payloads) as well as the **40-bit OSNMA field** in the odd E1-B I/NAV page part (8-bit `HKROOT` + 32-bit `MACK`).
* **No Cryptographic or Alert Engine:** No OSNMA receiver state machine and no EWSS parser or alert status output.

### 4.2 Proposed Technical Architecture

1. **Full Galileo E1-B I/NAV Frame Extraction (`src/rcv/ublox.c` & `src/rtcm3.c`):**
    * Remove `if (type > 6) return 0;` in `decode_inav()`. For every CRC-24Q-verified 2-second E1-B page (`sigId == 1`, noting `E5b` is not supported on X20P and both OSNMA and EWSS ride on E1-B I/NAV), pass the 128-bit I/NAV word and the 40-bit OSNMA field (`HKROOT` + `MACK`) to the authentication and EWSS subsystems.
2. **Native C OSNMA Verification Engine (`src/gal_osnma.c`):**
    * Link `libcrypto` (OpenSSL) or embed compact C99 `mbedTLS` / `micro-ecc` primitives (SHA-256, HMAC-SHA-256, CMAC-AES, ECDSA P-256/P-521).
    * Implement the Galileo OSNMA SIS ICD v1.1 state machine: 4-level Merkle tree (`DSM-PKR`), ECDSA verification of `DSM-KROOT`, TESLA key-chain walkback, and delayed tag verification across `ADKD=0` (ephemeris/clock), `ADKD=4` (UTC/GST), `ADKD=12` (Slow MAC), and **`ADKD=2` / `FLX` tags for EWSS authentication**. Cross-verify against `daniestevez/galileo-osnma` and `Algafix/OSNMA` (`OSNMAlib`).
    * Add `AUTH_*` flags per satellite in `nav_t` / `ssat_t` and a `pos2-osnma = off | log | strict` option to automatically exclude spoofed/unauthenticated satellites from `pntpos`, `rtkpos`, and `pppos`.
3. **Galileo EWSS / EWM Decoder (`src/gal_ewss.c`):**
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
3. **Remaining Optional X20P Items *(Deferred beyond Phase 1)*:**
    * Add `UBX-MON-VER` firmware auto-detection and multi-key `CFG-VALSET` Europe `.cmd` startup generation in `gen_ubx()` when transmitter configuration automation is needed.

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

### B. Benchmark & Field Datasets (`DS-0` through `DS-7`)

| Dataset ID | Target Area(s) | Scenario & Setup | Duration & Rate | Ground Truth Needed | Why We Need It |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **DS-0: Public Urban Benchmarks** *(Zero Collection)* | Area 2 & Area 3 | Existing **PPC-Dataset** (Nagoya/Tokyo) & **UrbanNav Tokyo** scored via `util/ppc-dataset/score_ppc_sol.py` against `f9p_urban.conf` baseline (**88.0% / 75.7%**). | Pre-recorded | Included `reference.csv` | Immediate A/B regression gate on `valpos()`, FF-RT, Solution Separation, IGG-III, and TDCP before & alongside X20P field tests. |
| **DS-1: X20P Europe Calibration** | Area 5 & Area 1 | **Open-sky static** (zero-baseline splitter if 2 receivers, or < 1 km short baseline). Poll `UBX-MON-VER` at start. | **30–60 min** @ **1 Hz** (+ 5 min @ **10 Hz**) | Surveyed antenna coord (±1–2 cm) | Verify every Europe X20P `gnssId`/`sigId` (`L1/L2C/L5`, `E1/E5a/E6`, `B1C/B2a/B3I`, optional `G1/G2`), BDS PRNs > C50, `B1C -> slot 0`, B-CNAV1/2, and `Pstd`/`Lstd` noise floors. |
| **DS-2: Galileo HAS PPP Convergence** | Area 1 & Area 5 | **Open-sky static** at surveyed mark. Log X20P `.ubx` (E6-B `RXM-SFRBX`) + simultaneous NTRIP HAS IDD / IGS VTEC MT1264 stream + SP3/CLK. | **4–6 hours** @ **1 Hz** | Surveyed static coord (±1 cm) | Enables slicing into **24+ cold-start 15-min windows** to measure TTFF / time-to-10 cm comparing E6-B SIS, NTRIP IDD, `ionvtec()`, and PPP-AR. |
| **DS-3: Galileo OSNMA & EWSS Capture** | Area 4 | **Open-sky static** tracking >= 6–8 Galileo sats on E1-B (`sigId=1`), including cold/warm start. *(Capture EUSPA EWSS test window if scheduled).* | **60–90 min** @ **1 Hz** | Official GSC OSNMA Merkle Root & PubKey XML | Test `HKROOT`/`MACK` extraction, ECDSA `DSM-KROOT`, TESLA walkback, `ADKD=0/4/12/2`, and 122-bit EWM alert decoding. |
| **DS-4: Static "Near-Wall" Facade** | Area 2 & Area 3 | **Static rover 0.3 m – 1.5 m from tall building wall** (~180 deg blockage) with open-sky base (< 5 km). Record 2–3 wall offsets (0.5, 1.5, 3.0 m). | **30–45 min/pt** @ **5 Hz** | Tape-measured offset from open-sky RTK mark (±1–2 cm) | Classic trigger for specular NLOS & RTK false fixes; exact tape truth exposes every false `SOLQ_FIX` and validates `valpos()` + Wall Classifier. |
| **DS-5: Static "Under-Tree" Canopy** | Area 2 & Area 3 | **Static rover under dense tree canopy** (leaves + branches), with clean base. Mark point via taut tape line between two open-sky RTK stakes. | **30–45 min** @ **5 Hz** | Tape-measured line between open-sky stakes (±2 cm) | Tests rapid C/N0 fading, continuous `LLI_HALFC`, multi-freq slip repair, and validates Canopy Classifier + `holdamb()` watchdog. |
| **DS-6: Kinematic Transition Loop** | Area 2, Area 3 & Area 1 | **Repeatable kinematic loop** (5+ identical laps on pole/cart/car): **Open Sky (2m) -> Wall (1m) -> Trees (1m) -> Open Sky (2m)**. | **20–30 min** (5+ laps) @ **5–10 Hz** | Lap-to-lap repeatability (±3–5 cm) or dual antenna | Tests classifier switching dynamics, canopy-exit false fixes, TDCP `udpos()` bridging, and RTK-to-HAS-PPP outage fallback. |
| **DS-7: Dual-Receiver Fixed Baseline** *(Ideal)* | Area 2 & Area 3 | **Two receivers mounted at fixed separation** (e.g. 1.000 m bar) logging `.ubx` against stationary base through urban/tree route. | **15–20 min** @ **5–10 Hz** | Exact 3D separation `L_0 ± 2 mm` at every epoch | Unambiguous **epoch-by-epoch kinematic false-fix truth** in harsh urban/foliage environments without an INS. |

---

## Implementation Roadmap (5 Phases, Post-Sync)

```
Phase 1: MAXPRNCMP Fix & ZED-X20P Driver (rtklib.h, ublox.c, rtkcmn.c)
   ├──> Phase 2: Galileo HAS, VTEC Wire-Up & PPP-AR (gal_has.c, ppp.c, ppp_ar.c)
   ├──> Phase 3: RTK False-Fix Elimination (valpos, FF-RT, Subset Check, Safe Hold)
   │       └──> Phase 4: Adaptive Urban & Canopy Engine (Env Classifier, IGG-III, TDCP, Slip Repair)
   └──> Phase 5: Galileo OSNMA & EWSS Engine (gal_osnma.c, gal_ewss.c, Spoofing Gate)
```

1. **Phase 1 — Regression Fix & Europe ZED-X20P Foundation *(Completed & Verified)*:** Restored `MAXPRNCMP = 63` and raised `NFREQ = 6` in `src/rtklib.h` / build configs with canonical 6-lane preservation and dynamic `sel_primary_freq()` / `sel_iflc_pair()`; unlocked `decode_rxmsfrbx()` for **E6-B C/NAV HAS**, **full E1-B I/NAV + OSNMA**, **BDS-3 B-CNAV1/2**, and **GPS CNAV**; completed `ubx_sig()` for GPS `L1C`/SBAS `L5`, scoped BDS GEO `+0.5` cycle shift to `B1I`/`B2I`, and added read-only `MON-RF`/`RXM-COR` telemetry (`MON-VER` & multi-key `CFG-VALSET` deferred). Validated on real ZED-X20P FW 2.12 logs.
2. **Phase 2 — Galileo HAS, `ionvtec()`/SBAS Prior & Multi-Band PPP-AR *(2A–2D Completed & Verified)*:** Phase 2A + 2B delivered the native Reed–Solomon E6-B HAS decoder (`gal_has.c`), live `rtkrcv` SSR ingestion, `convbin -ssr` RTCM3 export, and `300 s` HAS validity + Galileo `I/NAV` matching (`ephemeris.c`). Phase 2C + 2D wired `ionvtec()` + SBAS/EGNOS/WAAS + IONEX/Klobuchar ionospheric priors and anchored per-(constellation, frequency) IFBs (`ND(opt)`) into `src/ppp.c`, implemented EWL/WL/NL fixing in `src/ppp_ar.c` (with `-AR_NOPBIAS` experimental opt-in), and added automatic RTK-to-HAS-PPP base-outage fallback in `src/rtkpos.c`. Verified via `ctest` (55/55), `data/truth_20261203/`, and `2026-12-03_170649_1-serial-COM3-Corner.ubx`.
3. **Phase 3 — RTK Reliability & False-Fix Prevention *(Completed & Verified)*:** Symmetrized `Q` in `LD()`, enforced carrier-phase residual & chi-square validation in `valpos()`, blocked non-integer `IONOOPT_IFLC` AR in `manage_amb_LAMBDA()`, aligned `ddidx()` ref-sat selection with min-variance/max-el + `restamb()`, added `lambda_ex()` Teunissen BSR + FF-RT + `nb >= 3` ambiguity chi-square gates (`s0/nb > 25 || (s0/nb > 12 && ratio < 10)`) + quality-sorted Partial AR + `GPS+QZS` vs `GAL+BDS` `subset_sep_check()` in `resamb_LAMBDA()`, and added a `1e-4` covariance floor, pre-hold stability gate, and `flush_holdamb()` watchdog to `holdamb()`. Verified via `ctest` (`70/70`), `test_phase3` (`8/8` assertions), short-baseline `opts1`/`opts2` (`100.0%` `Q=1`), and 85 km `ZIM200CHE` replays (**`0` false `Q=1` fixes** on 20-min 1 Hz and across all 4 full 2-hour 30 s `dual-freq` static/kinematic runs, down from `501`/`561`/`408`/`739` pre-Phase-3). *(Full DS-0 / DS-4 / DS-7 urban scoring deferred to Phase 4/post-download.)*
4. **Phase 4 — Adaptive Urban Wall & Canopy Engine:** Build the real-time environment classifier (`env_state_t`) on top of the synced urban baseline, add 3-zone IGG-III M-estimation + CMC/SNR NLOS weighting in `ddres()`, add TDCP/Doppler displacement constraints in `udpos()`, and implement 3-band cycle-slip repair. Score improvements on **DS-0** (beating 88.0% / 75.7%) and **DS-4, DS-5, DS-6**.
5. **Phase 5 — Galileo OSNMA & EWSS:** Implement native C OSNMA verification (`DSM-PKR`, `DSM-KROOT`, TESLA `MACK`, `ADKD=0/4/12/2`) + spoofing exclusion gate and 122-bit EWSS/EWM decoding + geo-fencing. Validate on **DS-3** and official EUSPA test vectors.
