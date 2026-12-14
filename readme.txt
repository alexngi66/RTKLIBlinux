RTKLIB-EX: A version of RTKLIB optimized for low cost GNSS receivers (single, dual, or triple frequency), especially u-blox receivers and based on RTKLIB 2.4.3. This software is provided “AS IS” without any warranties of any kind so please be careful, especially if using it in any kind of real-time application. 
All the latest features were done by google antigravity using neon and hydrogen models and recordings based in Switzerland.
   
WINDOWS: To build and install code for with Windows Embarcadero compiler

GUIs: 
1) Build executables with app/winapp/rtklib_winapp.groupproj project file 
2) Install executables and DLLs to ../RTKLIB/bin by runnning app/winapp/install_winapp.bat

CUIs:
1) Build executables with app/consapp/rtklib_consapp.groupproj project file 
2) Install executables to ../RTKLIB/bin by runnning app/consapp/install_consapp.bat

These libraries are needed:
sudo apt install qt6-base-dev qt6-base-dev-tools qt6-serialport-dev qt6-svg-dev linguist-qt6
When SVG is missing, the icons will be missing.


WINDOWS/LINUX CLI & GUI (except for Embarcadero GUI) using CMake

Qt5/6 modules required for GUI:
 - Core
 - Gui
 - Widgets
 - SerialPort
 - Xml
 - Concurrent
 - WebEngineWidgets or WebKitWidgets (optional for maps)
 - LinguistTools (optional for translations)


1) create a build directory
 > mkdir build
 > cd build/
2) setup CMake project
 > cmake ..
3) compile CLI & GUI
 > make
4) run tests
 > make test
5) build deb
 > cpack -G DEB
6) install deb package
 > sudo dpkg -i rtklib-2.5.0-EXLINUX-Linux.deb

CUIs:
1) make -C app/consapp clean
2) make -C app/consapp  # to build but not install
3) sudo make -C app/consapp install # install to /usr/local/bin
4) make -C app/consapp install BINDIR="$HOME/.local/bin" # install for local user

alternatively, put executables in bin/ directory
1) cmake -B build
2) cmake --build build --target rnx2rtkp convbin pos2kml rtkrcv str2str -j$(nproc)

GUIs (Qt based): (QTcreator community edition use and selected 6.4.2 tool chain or qmake6)
1) Make sure path for qmake is in the path with .bashrc export PATH="/path/Tools/version/gcc_64/bin:$PATH"
2) cd app/qtapp
3) qmake qtapp.pro # creates makefile
4) make
5) ./install_qtapp

alternatively, put executables in bin directory
1) cmake -B build
2) cmake --build build --target rtkconv_qt rtkget_qt rtklaunch_qt rtknavi_qt rtkplot_qt rtkpost_qt srctblbrows_qt strsvr_qt -j$(nproc)

BENCHMARKS for RTK regression testing for devices other than X20P:
For evaluation and comparison purposes, config files (septentrio_urban.conf, f9p_urban.conf, trimble_urban.conf) are included in the data/config folder for real-time compatible solutions for the PPC-Dataset and UrbanNav Tokyo benchmarks.  Both benchmark datasets are available on Github.  Results with the latest code as of 8/24/26 using the PPC_Dataset offficial scoring for both benchmarks are:

Results: PPC-Dataset
   nagoya run1: 82.2%
   nagoya run2: 68.3%
   nagoya run3: 93.6%
    tokyo run1: 84.8%
    tokyo run2: 94.4%
    tokyo run3: 93.3%
    Overall score:  88.0%

Results: UrbanNav Tokyo
    F9P Odaiba: 83.6%
    F9P Shinjuku: 67.5%
    Trimble Odaiba: 81.8%
    Trimble Shinjuku: 72.1%
    Overall score:  75.7% 


For more typical, post-processed, less severe RTK conditions, the f9p_ppk.conf config file in the same folder is recommended.

The CRX2RNX utility needs to be available in the search path for the decompression of CRX compressed RINEX files. For Linux the 'CRX2RNX' command needs to be renamed to 'crx2rnx'. This utility is available at https://terras.gsi.go.jp/ja/crx2rnx.html.

ALL-BAND MULTI-GNSS & u-blox ZED-X20P SUPPORT (Phase 1):
- Canonical 6-band frequency architecture (NFREQ=6, MAXPRNCMP=63, pos1-frequency=all, plus L7/L8 SNR masks and stats-eratio7/8) preserving simultaneous legacy and modern bands (e.g., BeiDou B1I and B1C) without slot collision.
- Observation-driven band selection (sel_primary_freq(), sel_iflc_pair(), and per-signal BDS group delays) across pntpos, rtkpos, and ppp for BeiDou-3 B1C-only (B1C/B2a/B3I), Galileo E1/E5a/E6 (without E5b), GPS L1/L2C/L5/L1C, and GLONASS G1/G2.
- u-blox ZED-X20P UBX-RXM-SFRBX decoders for BDS-3 B-CNAV1 (B1C) & B-CNAV2 (B2a) with Adot/ndot orbit propagation and merged tgd[0..5], Galileo E6-B C/NAV HAS pages (CRC-24Q), full Galileo E1-B I/NAV words + 40-bit OSNMA hook, and GPS/QZSS CNAV (MT30/MT33); scoped BDS GEO +0.5-cycle shift to legacy B1I/B2I only; and read-only UBX-MON-RF / UBX-RXM-COR telemetry.

GALILEO HAS E6-B & FLOAT HAS-PPP (Phase 2A + 2B):
- Native GF(2^8) systematic Reed-Solomon RS(255,32) Galileo E6-B HAS MT1 decoder (src/gal_has.c) for GPS + Galileo orbit, clock (full-set and sub-set), and signal code bias corrections, implemented from the European Union Galileo HAS SIS ICD (Issue 1.0, May 2022) on top of upstream RTKLIB (T. Takasu) and RTKLIB-EX (rtklibexplorer).
- Real-time SSR ingestion in rtkrcv (update_ssr() in src/rtksvr.c) alongside standard RTCM3 SSR streams, and offline RTCM3 SSR export via convbin -ssr <file> (MT 1060/1059 GPS and 1243/1242 Galileo in src/convrnx.c) for native rnx2rtkp PPP replay.
- HAS 300 s validity interval support and automatic Galileo I/NAV ephemeris selection when matching SSR IODnav in satpos_ssr()/seleph() (src/ephemeris.c), eliminating F/NAV-vs-I/NAV BGD clock steps.

GALILEO HAS IONOSPHERIC PRIORS, MULTI-BAND PPP-AR & FALLBACK (Phase 2C + 2D):
- Hierarchical ionospheric initialization in src/ppp.c (udiono_ppp()/model_iono()): SSR VTEC (ionvtec()) -> SBAS/EGNOS/WAAS IGP grid (sbsioncorr()) -> IONEX (iontec()) -> broadcast Klobuchar (ionmodel()) prior to dual-frequency code fallback.
- Expanded per-(constellation, frequency) receiver IFB estimation (ND(opt) = NSYS * nf in src/ppp.c) anchored to each satellite's sel_iflc_pair() primary bands so 3rd+ bands (L5, E6, B3I) estimate independent IFBs cleanly.
- Between-satellite EWL -> WL -> NL (lambda()) PPP ambiguity resolution in src/ppp_ar.c for both uncombined (IONOOPT_EST) and ionosphere-free (IONOOPT_IFLC) modes across GPS, Galileo, and BeiDou (gated by SSR phase bias t0[5] by default; opt-in -AR_NOPBIAS for experimental best-effort fixing without phase biases).
- Automatic RTK-to-HAS-PPP fallback in src/rtkpos.c (rtk_ppp_fallback()): seamlessly switches to HAS-PPP (Q=6) seeded from the last RTK position during base station outages (nr == 0 or age > pos2-maxage) whenever >= 4 rover satellites have valid SSR corrections, and resumes RTK when base data returns.

RTK RELIABILITY & FALSE-FIX ELIMINATION (Phase 3):
- Covariance symmetrization in LD() and Teunissen Bootstrapped Success Rate (BSR) via lambda_ex() in src/lambda.c, plus FF-RT threshold tightening and nb>=3 low-BSR / integer ambiguity chi-square rejection in resamb_LAMBDA() (src/rtkpos.c).
- Non-integer IONOOPT_IFLC AR guard in manage_amb_LAMBDA() (skipping IFLC meter-scaled states instead of running integer LAMBDA on them).
- Minimum-variance / highest-elevation DD reference satellite selection in ddidx(), direct ix mapping in restamb(), and quality-sorted Partial AR exclusion in manage_amb_LAMBDA() (variance, carrier residual, SNR, rejection history).
- Constellation-split solution separation cross-check (subset_sep_check(): GPS+QZSS vs Galileo+BeiDou) before accepting borderline or un-held fixes.
- Enforced post-fit fixed-solution carrier residual & chi-square validation in valpos(), pre-hold stability gating in relpos(), varholdamb covariance floor (>= 1e-4), and flush_holdamb() watchdog recovery on persistent post-hold residual failures.

MEASUREMENT HARNESS, TELEMETRY & UNIFIED SATELLITE QUALITY (Phase 4):
- Linux-native benchmarking & QC suite in util/bench/ (bench.py, ubx2pos.py, skyplot.py), raw observable QC via convbin -qc (src/obs_qc.c), $OBS/$RF/$AR telemetry at -y 3 (src/rtkpos.c, src/solution.c), and zero-baseline calibration mode (rnx2rtkp -p 10).
- Unified 3-source satellite & signal quality model (src/sat_qual.c) combining igs20.atx block/clock classes, URA/SISA, online empirical carrier residuals, and obs->code noise weighting across pntpos(), rtkpos(), and ppp(), plus composite sat_qual_ref_score() reference selection.

ADAPTIVE URBAN/CANOPY ENGINE & HARDENED INTEGRITY (Phase 5):
- Shared robust primitives in src/robust.c: 3-zone IGG-III M-estimator, multi-constellation TDCP/Doppler displacement (tdcp_delta_pos()), and 3-band EWL/WL cycle-slip repair (ewl_wl_repair_sat()).
- Real-time sky/environment classifier (env_classify_epoch(), env_state_t) adapting eratio, elevation/SNR masks, holdamb damping, cross-frequency C/N0 & CMC weighting, and optional common-frequency inter-system DD (pos1-isdd).
- Hardened solution-separation integrity (LRO & azimuth-interleaved disjoint-sky subset_sep_check() with FDE feedback) and stateless hold validators (ewl_wl_oneshot_pos(), TDCP drift guard) driving flush_holdamb().

CONTINUOUS FIELD POSITIONING: DATUM BRIDGING, OUTAGE COASTING, HYBRID HAS-PPP & LONG-BASELINE RTK (Phase 6):
- Seamless RTK <-> HAS-PPP datum bridging (pos2-datumbridge, rtk_ppp_shadow_update(), fb_prepare_epoch(), rtk_ppp_fallback()): tracks r_RTK - r_SSR from unslewed RTK solutions, updates shadow PPP clocks via pntpos(), and rate-limits transition slewing across base outages.
- Physics-based SSR outage coasting (pos2-ssrcoast, pos2-ssrcoastmax, satpos_ssr_set_coast() in src/ephemeris.c) with damped orbit/clock extrapolation, hrclk decay, and constellation clock-drift variance growth up to 600 s.
- Hybrid 4-constellation HAS-PPP & GLIDE pass-to-pass mode (pos2-hybridppp, pos2-glide in src/ppp.c & src/pntpos.c): shared TDCP, 3-band slip repair (ewl_wl_repair_sat_m()), centered-median IGG-III, transmission-time satposs() BRDC fallback, and GLIDE IODE step absorption.
- Long-baseline (10-100 km) RTK optimization (pos2-longbasear in src/rtkpos.c): OU (tau = 900 s) Gauss-Markov ionosphere in udion(), convergence-gated height-aware relative ZWD prior in ddres(), cascaded EWL/WL/NL LAMBDA (cascade_ewl_wl_ar()), iono-aware PAR, and per-PRN SSR/BRDC fallback.

URBAN/CANOPY 5 HZ X20P TUNING & PROFILE (data/config/x20p_ppk.conf):
- Added verified cross-receiver 5 Hz PPK profile in data/config/x20p_ppk.conf (for ZED-X20P HPG 2.12 + ZED-F9P-15B / CORS bases), paired with tightened code-outlier guards in ddres(), 5 Hz Qb_s ambiguity-search floor, NLOS/SNR-aware sat_qual_ref_score(), zenith-exempt env_classify_epoch() wall/canopy detection, velocity-only TDCP udpos(), and rank-deficient / low-BSR AR gating.

PNT RESILIENCE: L5-ONLY FALLBACK, GALILEO OSNMA & EWSS (Phase 7):
- L5-only positioning & L1-jamming fallback (pos1-l5only=off|on|auto): scales ionospheric delay and TGD/ISC parameters by (f_L1/f_L5)^2 across single/RTK/PPP modes when L1 is denied or degraded, with UBX-MON-RF RF-jamming auto-switch.
- Native C Galileo OSNMA engine (src/gal_osnma.c, pos2-osnma): implements OSNMA SIS ICD v1.1 DSM-PKR, DSM-KROOT, TESLA chain walkback, and ADKD=0/4/12/2 I/NAV word authentication hooks from E1-B RXM-SFRBX frames.
- Galileo EWSS / EWM alert decoder & geo-fencing (src/gal_ewss.c): compliant with Galileo OS SIS ICD Issue 2.3 and EWSS CAMF Specification Issue 1.2 (E1-B-gated 8-part x 22-bit SAR/EWSS reassembly, Message Code 0101 + 20-bit column LRC parity, 122-bit CAMF decoding with B1 ellipse refinement, and East-to-North CCW elliptical geo-fencing).
- Full engineering metrics, baseline-vs-upgraded replay benchmarks, and CTest/dataset references (74/74 CTest passing) are documented in doc/upgrade_report.md.
