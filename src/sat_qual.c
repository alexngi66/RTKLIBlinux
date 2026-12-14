/*------------------------------------------------------------------------------
* sat_qual.c : 3-source satellite & signal quality weighting and ref-sat scoring
*
*          Copyright (C) 2026 by RTKLIB-EX-LINUX Contributors
*
* notes :
*     - Non-stale 3-source architecture (no hardcoded PRN tables):
*       1. ANTEX metadata (nav->pcvs[sat-1].type) + orbital geometry fallback
*       2. Broadcast / SSR URA/SISA variance (satposs var[])
*       3. Online empirical post-fit residual variance tracker (ssat->emp_var)
*     - Signal/modulation weighting from exact RINEX observation code (obs->code)
*-----------------------------------------------------------------------------*/
#include <math.h>
#include <string.h>
#include "rtklib.h"

#define SQR(x) ((x)*(x))
#define MIN(x,y) ((x)<=(y)?(x):(y))
#define MAX(x,y) ((x)>=(y)?(x):(y))

static const eph_t *find_brdc_eph(int sat, gtime_t time, const nav_t *nav)
{
    int i;
    const eph_t *best = NULL;
    double best_dt = 1e12;
    if (!nav || nav->n <= 0) return NULL;
    for (i = 0; i < nav->n; i++) {
        double dt;
        if (nav->eph[i].sat != sat) continue;
        dt = (time.time != 0) ? fabs(timediff(time, nav->eph[i].toe)) : 0.0;
        if (!best || dt < best_dt) {
            best = &nav->eph[i];
            best_dt = dt;
        }
    }
    return best;
}

extern void sat_qual_classify(int sat, gtime_t time, const nav_t *nav,
                              sat_qual_info_t *info)
{
    int sys, prn = 0;
    const char *type = "";
    const eph_t *eph;

    if (!info) return;
    info->clk_class = SVCLK_UNKNOWN;
    info->orb_class = SVORB_MEO;
    info->hw_factor = 1.0;
    info->clk_drift_q = 1.0e-7;
    info->l5_ifcb_var = 0.0;

    if (sat <= 0 || sat > MAXSAT) return;
    sys = satsys(sat, &prn);
    if (nav && nav->pcvs[sat - 1].type[0]) {
        type = nav->pcvs[sat - 1].type;
    }
    eph = find_brdc_eph(sat, time, nav);

    if (sys == SYS_GPS) {
        if (*type) {
            if (strstr(type, "BLOCK III")) {
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 0.95;
                info->clk_drift_q = 4.0e-8;
            } else if (strstr(type, "BLOCK IIF")) {
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 1.00;
                info->clk_drift_q = 6.0e-8;
                info->l5_ifcb_var = 0.015; /* ~12 cm eclipse thermal L5 IFCB */
            } else if (strstr(type, "BLOCK IIR-M")) {
                info->clk_class = SVCLK_RB_OLD;
                info->hw_factor = 1.05;
                info->clk_drift_q = 1.0e-7;
            } else if (strstr(type, "BLOCK IIR")) {
                info->clk_class = SVCLK_RB_OLD;
                info->hw_factor = 1.10;
                info->clk_drift_q = 1.2e-7;
            } else if (strstr(type, "BLOCK II") || strstr(type, "BLOCK I")) {
                info->clk_class = SVCLK_CS;
                info->hw_factor = 1.25;
                info->clk_drift_q = 5.0e-7;
            }
        }
    } else if (sys == SYS_GAL) {
        int is_ecc = (eph && eph->e > 0.05) ? 1 : 0;
        if (*type) {
            if (strstr(type, "GALILEO-2")) {
                if (is_ecc) {
                    info->orb_class = SVORB_ECC;
                    info->clk_class = SVCLK_RB_NEW;
                    info->hw_factor = 1.35;
                    info->clk_drift_q = 8.0e-8;
                } else {
                    info->orb_class = SVORB_MEO;
                    info->clk_class = SVCLK_PHM;
                    info->hw_factor = 0.90;
                    info->clk_drift_q = 1.0e-8;
                }
            } else if (strstr(type, "GALILEO-1")) {
                info->orb_class = SVORB_MEO;
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 1.15;
                info->clk_drift_q = 8.0e-8;
            } else if (strstr(type, "GALILEO-0")) {
                info->orb_class = SVORB_MEO;
                info->clk_class = SVCLK_RB_OLD;
                info->hw_factor = 1.30;
                info->clk_drift_q = 1.5e-7;
            }
        } else if (is_ecc) {
            info->orb_class = SVORB_ECC;
            info->hw_factor = 1.35;
        }
    } else if (sys == SYS_CMP) {
        if (*type) {
            if (strstr(type, "BEIDOU-3G")) {
                info->orb_class = SVORB_GEO;
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 2.50;
            } else if (strstr(type, "BEIDOU-3I") || strstr(type, "BEIDOU-3SI")) {
                info->orb_class = SVORB_IGSO;
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 1.15;
                info->clk_drift_q = 6.0e-8;
            } else if (strstr(type, "BEIDOU-3M") || strstr(type, "BEIDOU-3SM")) {
                info->orb_class = SVORB_MEO;
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 0.95;
                info->clk_drift_q = 4.0e-8;
            } else if (strstr(type, "BEIDOU-2G")) {
                info->orb_class = SVORB_GEO;
                info->clk_class = SVCLK_RB_OLD;
                info->hw_factor = 2.80;
            } else if (strstr(type, "BEIDOU-2I")) {
                info->orb_class = SVORB_IGSO;
                info->clk_class = SVCLK_RB_OLD;
                info->hw_factor = 1.30;
            } else if (strstr(type, "BEIDOU-2M")) {
                info->orb_class = SVORB_MEO;
                info->clk_class = SVCLK_RB_OLD;
                info->hw_factor = 1.20;
            }
        } else {
            /* Dynamic physics-based GEO/IGSO/MEO classification when ANTEX absent */
            if (eph && eph->A > 40.0e6) {
                if (eph->i0 < 15.0 * D2R) {
                    info->orb_class = SVORB_GEO;
                    info->hw_factor = 2.50;
                } else {
                    info->orb_class = SVORB_IGSO;
                    info->hw_factor = 1.15;
                }
            } else if (prn > 0 && (prn <= 5 || prn >= 59)) {
                info->orb_class = SVORB_GEO;
                info->hw_factor = 2.50;
            } else {
                info->orb_class = SVORB_MEO;
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 0.95;
            }
        }
    } else if (sys == SYS_GLO) {
        if (*type) {
            if (strstr(type, "GLONASS-K2") || strstr(type, "GLONASS-K1")) {
                info->clk_class = SVCLK_RB_NEW;
                info->hw_factor = 1.05;
                info->clk_drift_q = 2.0e-7;
            } else {
                info->clk_class = SVCLK_CS;
                info->hw_factor = 1.30;
                info->clk_drift_q = 1.0e-6;
            }
        }
    }
}

extern double sat_qual_sig_factor(int sys, uint8_t code, int is_code)
{
    const char *obs;
    if (code <= CODE_NONE || code > MAXCODE) return 1.0;
    obs = code2obs(code);
    if (!obs || !*obs) return 1.0;

    if (!is_code) {
        /* Carrier phase thermal noise only subtly depends on wideband tracking */
        if (obs[0] == '5' || obs[0] == '8' ||
            ((sys == SYS_GAL || sys == SYS_CMP) && (obs[0] == '6' || obs[0] == '7'))) {
            return 0.95;
        }
        return 1.0;
    }

    /* Code modulation noise/multipath factors */
    if (obs[0] == '5' || obs[0] == '8') {
        return 0.75; /* Wideband 10.23 Mcps: GPS L5, GAL E5a/E5ab, BDS B2a/B2ab */
    }
    if ((sys == SYS_GAL || sys == SYS_CMP) && (obs[0] == '6' || obs[0] == '7')) {
        return 0.80; /* GAL E6/E5b, BDS B3I/B2b */
    }
    if (obs[0] == '1') {
        if (sys == SYS_GAL || (sys == SYS_CMP && (obs[1] == 'P' || obs[1] == 'D' || obs[1] == 'X')) ||
            (sys == SYS_GPS && (obs[1] == 'L' || obs[1] == 'S' || obs[1] == 'X'))) {
            return 0.85; /* BOC / TMBOC / QMBOC: GAL E1, BDS B1C, GPS L1C */
        }
        return 1.00; /* GPS L1 C/A, GLO G1 C/A */
    }
    if (sys == SYS_GPS && obs[0] == '2' && (obs[1] == 'L' || obs[1] == 'S' || obs[1] == 'X')) {
        return 0.95; /* GPS L2C */
    }
    return 1.0;
}

extern void sat_qual_update_emp(ssat_t *ssat, double res, double meas_std)
{
    double r_norm, target, cur;
    if (!ssat || meas_std <= 0.0) return;
    r_norm = fabs(res) / MAX(meas_std, 1e-4);
    target = (r_norm > 1.5) ? MIN(SQR(r_norm / 1.5), 4.0) : 1.0;
    cur = (ssat->emp_var > 0.0) ? ssat->emp_var : 1.0;
    ssat->emp_var = 0.85 * cur + 0.15 * target;
}

extern double sat_qual_ref_score(int sat, gtime_t time, const nav_t *nav,
                                 const ssat_t *ssat, int frq, double meas_var,
                                 int has_slip, int has_halfc)
{
    sat_qual_info_t info;
    double el, sinel, score, emp;
    int lock, rejc;

    sat_qual_classify(sat, time, nav, &info);
    if (!nav && ssat && ssat->hw_factor > 0.0f) {
        info.hw_factor = ssat->hw_factor;
        info.orb_class = ssat->orb_class;
    }
    el = ssat ? ssat->azel[1] : (45.0 * D2R);
    sinel = MAX(sin(el), 0.12);
    score = meas_var / sinel;
    score *= SQR(info.hw_factor);

    if (ssat && frq >= 0 && frq < NFREQ) {
        double snr_r = (double)ssat->snr_rover[frq];
        double snr_b = (double)ssat->snr_base[frq];
        emp = (ssat->emp_var > 1.0) ? ssat->emp_var : 1.0;
        score *= emp;
        if (snr_r > 0.0 && snr_r < 40.0) {
            double db_def = MIN(40.0 - snr_r, 20.0);
            score *= pow(10.0, 0.1 * db_def);
        }
        if (snr_b > 0.0 && snr_b < 36.0) {
            double db_def = MIN(36.0 - snr_b, 15.0);
            score *= pow(10.0, 0.05 * db_def);
        }
        if (ssat->nlos_var[frq] > 1.0f) {
            score *= MIN((double)ssat->nlos_var[frq], 16.0);
        }
        lock = ssat->lock[frq];
        rejc = (int)ssat->rejc[frq];
        if (lock >= 20) score *= 0.85;
        else if (lock >= 5) score *= 0.92;
        else if (lock <= 0) score *= 1.25;
        if (rejc > 0) score += 0.5 * rejc;
    }
    if (info.orb_class == SVORB_GEO) score *= 10.0;
    else if (info.orb_class == SVORB_IGSO || info.orb_class == SVORB_ECC) score *= 1.4;
    if (has_slip) score *= 4.0;
    if (has_halfc) score *= 2.0;
    return score;
}
