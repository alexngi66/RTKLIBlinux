# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Architecture Overview

This is RTKLIB-EX-LINUX, a fork of RTKLIB optimized for low-cost GNSS receivers (especially u-blox), based on RTKLIB-EX 2.5.1. The codebase consists of a C library for GNSS data processing and multiple application interfaces.

### All-Band & ZED-X20P Architecture (Phase 1)

- Built with `-DNFREQ=6` and `MAXPRNCMP=63` (`src/rtklib.h`, `CMakeLists.txt`, `app/consapp/*/gcc/makefile`) so legacy and modern bands coexist without frequency-slot aliasing (e.g., BeiDou `B1I` at lane `0` alongside `B1C` at lane `4`, `B2a` at `2`, `B3I` at `3`).
- `sel_primary_freq()` and `sel_iflc_pair()` (`src/rtkcmn.c`) dynamically select available primary and ionosphere-free bands across `pntpos.c`, `rtkpos.c`, and `ppp.c` (supporting `B1C`-only BeiDou-3 and `E1/E5a/E6` Galileo without `E5b`).
- `src/rcvraw.c` and `src/rcv/ublox.c` decode BDS-3 `B-CNAV1`/`B-CNAV2` (`Adot`/`ndot` applied in `eph2pos()`, merged `tgd[0..5]`), GPS/QZSS CNAV (MT30/MT33), Galileo E6-B C/NAV HAS pages, full E1-B I/NAV + 40-bit OSNMA hooks, and read-only `UBX-MON-RF` / `UBX-RXM-COR` telemetry, with the BDS GEO `+0.5`-cycle shift scoped strictly to legacy `B1I`/`B2I`.

### Galileo HAS E6-B, Ionospheric Priors & Multi-Band PPP-AR (Phase 2A–2D)

- `src/gal_has.c` implements a native GF(2^8) systematic Reed–Solomon `RS(255,32)` erasure decoder and MT1 Mask/Orbit/Clock/Code-Bias parser for Galileo E6-B HAS pages (`gal_has_decode_page()`), populating `raw->nav.ssr[]` cleanly (`ret == 10`).
- Real-time `rtkrcv` (`src/rtksvr.c` `update_ssr()`) consumes live `raw->nav.ssr[]` updates from UBX E6-B streams, while `convbin -ssr <file>` (`src/convrnx.c`, `app/consapp/convbin/convbin.c`) exports decoded corrections as standard RTCM3 SSR (`1060`/`1059` GPS and `1243`/`1242` Galileo) for `rnx2rtkp` replay.
- `src/ephemeris.c` (`satpos_ssr()` / `seleph()`) honors HAS `300 s` SSR validity intervals and enforces Galileo `I/NAV` (`code & (1<<9)`) when matching `ssr->iode` (avoiding ~50 cm `F/NAV`-vs-`I/NAV` BGD clock steps).
- `src/ppp.c` wires a hierarchical ionospheric prior (`ionvtec()` -> SBAS/EGNOS/WAAS `sbsioncorr()` -> `iontec()` -> Klobuchar `ionmodel()`) into `udiono_ppp()` and `model_iono()`, and expands uncombined receiver IFBs (`ND(opt) = NSYS * nf`) anchored per-constellation to `sel_iflc_pair()`.
- `src/ppp_ar.c` implements between-satellite EWL -> WL -> NL (`lambda()`) ambiguity resolution for both `IONOOPT_EST` and `IONOOPT_IFLC` (gated on SSR `pbias` `t0[5]` by default; `-AR_NOPBIAS` enables experimental best-effort AR without `pbias`).
- `src/rtkpos.c` (`rtk_t.ppp_fb`, `rtk_ppp_fallback()`) automatically falls back from RTK to HAS-PPP (`Q=6`) on base outage (`nr == 0` or stale base `> maxtdiff`) whenever `>= 4` observed rover satellites have valid SSR.

### RTK Reliability & False-Fix Elimination (Phase 3)

- `src/lambda.c` symmetrizes input `Q` in `LD()` (eliminating floating-point asymmetry drift) and adds `lambda_ex()` computing Teunissen's Bootstrapped Success Rate (BSR) lower bound from the decorrelated conditional variances `D[i]` alongside `s[0..1]` (`lambda()` delegates to `lambda_ex(..., NULL)`).
- `src/rtkpos.c` (`resamb_LAMBDA()`, `manage_amb_LAMBDA()`, `ddidx()`, `restamb()`) skips AR on non-integer `IONOOPT_IFLC` states, selects the minimum-variance / highest-elevation reference satellite in `ddidx()`, replaces round-robin exclusion with quality-sorted Partial AR (`badness` from variance, residual, SNR, and prior rejections), and gates integer fixes (`nb >= 3`) with FF-RT BSR floor (`bsr < 0.995` -> `thres >= 3.0`), strict BSR rejection (`bsr < 0.985 && ratio < max(2*thres, 10)`), integer ambiguity chi-square gate (`s[0]/nb > 25.0 || (s[0]/nb > 12.0 && ratio < 10.0)`), and GPS+QZSS vs Galileo+BeiDou subset separation check (`subset_sep_check()`).
- `src/rtkpos.c` (`valpos()`, `holdamb()`, `flush_holdamb()`, `relpos()`) enforces post-fit carrier residual & fixed-vs-float chi-square validation in `valpos()` (`is_fix`), applies a `MAX(varholdamb, 1e-4)` covariance floor in `holdamb()`, gates holding on consecutive trajectory stability (`hold_stab_cnt`), and flushes corrupt held biases back to float variance via `flush_holdamb()` after sustained failures (`hold_fail_cnt >= 5`).

### Build System

The project uses **CMake** as the primary build system with Qt for GUI applications and standalone makefiles for console apps.

**Build commands:**
```bash
mkdir build && cd build
cmake ..
make
ctest                # Run tests
cpack -G DEB         # Build Debian package
sudo dpkg -i *.deb   # Install
```

### Core Library Structure (`src/`)

The library is built as a shared library (`librtklib.so`) and contains:

- **Main processing**: `rtkcmn.c` (common), `rtkpos.c` (RTK positioning), `ppp.c`/`ppp_ar.c` (PPP), `gal_has.c` (Galileo HAS E6-B RS(255,32) decoder), `solution.c` (solution engine), `pntpos.c` (position calculations)
- **Message formats**: `rtcm3.c`/`rtcm3e.c` (RTCM3/3E), `rtcm2.c` (RTCM2), `rinex.c` (RINEX), `ionex.c` (IONEX), `tle.c` (TLE)
- **Receiver drivers** (`src/rcv/`): `ublox.c`, `septentrio.c`, `novatel.c`, `javad.c`, `crescent.c`, `swiftnav.c`, `skytraq.c`, `rt17.c`, `tersus.c`, `unicore.c`, `binex.c`, `nvs.c`
- **Geographic utilities**: `datum.c` (coordinate transformations), `geoid.c` (geoid heights), `tides.c` (tide models), `sofa.c` (SOFA astronomy library)
- **Data conversion**: `convgpx.c`, `convkml.c`, `convrnx.c`
- **Server/Streaming**: `rtksvr.c` (RTK server), `streamsvr.c`, `stream.c`
- **Utilities**: `lambda.c` (integer least-squares), `preceph.c` (ephemeris prep), `options.c`, `trace.c`

### Applications (`app/`)

**Console Apps** (`app/consapp/` - build with makefiles):
- `rtkrcv`: Real-time kinematic positioning receiver
- `str2str`: Stream-to-stream converter (serial/tcp)
- `rnx2rtkp`: RINEX to RINEX positioning
- `convbin`: Binary data converter
- `pos2kml`: Position to KML converter

**Qt GUI Apps** (`app/qtapp/` - build with qmake or CMake):
- `rtknavi_qt`: Real-time navigation display
- `rtkplot_qt`: Post-processing plotter
- `rtkpost_qt`: Post-processing interface
- `rtkget_qt`: Data download tool
- `rtkconv_qt`: Data converter
- `rtklaunch_qt`: Processing job launcher
- `srctblbrows_qt`: Source table browser
- `strsvr_qt`: Stream server

### Data and Reference Files

- `lib/`: Built libraries (IERS models if enabled), OpenBLAS
- `util/data/`: Reference data (SP3 ephemeris, satellite files)
- `data/`: Test data, command logs
- `doc/`: User manual (PDF, Word), release notes

## Key Build Configurations

### CMake Options

```bash
cmake .. -DIERS_MODEL=ON    # Enable IERS Earth models (requires Fortran compiler)
```

### Compiler Flags (source/CMakeLists.txt)

The project uses GCC with specific flags:
- `-std=c99 -Wall -O3 -ansi -pedantic`
- `-Wno-unused-but-set-variable -Wno-format-overflow -Wno-unused-result -Wpointer-to-int-cast`

### Build Targets

```bash
make                   # Build all
make test              # Run unit tests
make clean             # Clean build artifacts
make deb               # Build Debian package
```

## Testing

### Unit Tests (`test/utest/`)

Tests cover: matrix operations, time handling, coordinates, RINEX parsing, lambda functions, atmosphere models, misc utilities, ephemeris prep, GLONASS ephemeris, geoid calculations, PPP processing, IONEX parsing, TLE parsing.

```bash
# Via CMake
ctest -V

# Or build and run directly
ctest --output-on-failure
```

### Console App Tests

Defined in `app/consapp/CMakeLists.txt` for `convbin` and `rnx2rtkp` with sample data in `test/data/`.

## Code Standards

- **Language**: C99 standard
- **Style**: Google formatting (see `.clang-format`)
- **Column limit**: 100 characters
- **No tabs**: Use spaces only
- **Compiler warnings**: `-Wall -Wextra`, project-specific ignores documented in source/CMakeLists.txt
- **License**: GPLv2+

## Data Flow Pattern

```
Receiver Data (UBX/BINEX/JAVAD/etc.) 
    → Receiver Parser (src/rcv/*.c)
    → RTCM Message Parser (src/rtcm*.c)
    → Ephemeris Prep (src/preceph.c)
    → Positioning Engine (src/rtkpos.c or src/ppp.c)
    → Output (RINEX/KML/GPX)
```

## Version

RTKLIB version 2.5.0-EXLINUX (EX = u-blox optimized fork)
