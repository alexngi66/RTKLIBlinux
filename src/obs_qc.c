/*------------------------------------------------------------------------------
* obs_qc.c : raw GNSS observable quality control (QC) & 24h sky-grid accumulator
*
*          Copyright (C) 2026 by RTKLIB-EX-LINUX Contributors
*
* references :
*     [1] TEQC / Anubis GNSS QC algorithms (MP1/MP2/MP5/MP6, cycle-slip rates)
*
* notes :
*     - Single-pass, bounded-memory streaming accumulator suitable for 24h+
*       multi-Hz binary (.ubx/.rtcm3) or RINEX logs across NFREQ=6 lanes.
*     - Computes generalized multi-band code multipath RMS binned by 5-deg
*       elevation, 5-dB-Hz C/N0, and 5x5-deg (az, el) sky cells.
*-----------------------------------------------------------------------------*/
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rtklib.h"

#define QC_MAX_SIG      40      /* max distinct (sys, code) signal entries */
#define QC_EL_BINS      18      /* 0..90 deg in 5-deg steps */
#define QC_AZ_BINS      72      /* 0..360 deg in 5-deg steps */
#define QC_SNR_BINS     12      /* <15, 15..20, ..., >=65 dB-Hz */
#define QC_ARC_CHUNK    600     /* bounded arc chunk length for MP demeaning */
#define QC_DT_HIST      64      /* max distinct dt samples for nominal rate */
#define QC_PRED_STEP    10.0    /* sky-completeness ephemeris eval step (s) */
#define QC_MIN_EL_DEG   5.0     /* min elevation for sky completeness (deg) */

typedef struct {
    double mp;
    uint8_t el_bin;
    uint8_t snr_bin;
    uint16_t sky_idx;
} qc_mp_sample_t;

typedef struct {
    int ref_lane;
    int n;
    qc_mp_sample_t buf[QC_ARC_CHUNK];
} qc_arc_t;

typedef struct {
    uint32_t n_obs;
    uint32_t n_slip;
    uint32_t n_halfc;
    double sum_snr;
    double min_snr;
    double sum_mp2;
    uint32_t n_mp;
    double sum_pstd;
    uint32_t n_pstd;
    double sum_lstd;
    uint32_t n_lstd;
} qc_sky_cell_t;

typedef struct {
    int sys;
    uint8_t code;
    uint32_t n_obs;
    uint32_t n_code;
    uint32_t n_phase;
    uint32_t n_dop;
    uint32_t n_lli_slip;
    uint32_t n_halfc;
    uint32_t n_gf_slip;
    uint32_t n_dop_slip;
    uint32_t n_mw_slip;
    double sum_snr;
    double min_snr;
    double max_snr;
    double sum_pstd;
    uint32_t n_pstd;
    double sum_lstd;
    uint32_t n_lstd;
    double sum_mp2;
    uint32_t n_mp;
    /* Elevation bins (5 deg) */
    uint32_t el_n[QC_EL_BINS];
    double el_sum_snr[QC_EL_BINS];
    uint32_t el_mp_n[QC_EL_BINS];
    double el_sum_mp2[QC_EL_BINS];
    /* C/N0 bins (5 dB-Hz) */
    uint32_t snr_n[QC_SNR_BINS];
    uint32_t snr_mp_n[QC_SNR_BINS];
    double snr_sum_mp2[QC_SNR_BINS];
    /* 72x18 (az, el) 5-deg sky grid */
    qc_sky_cell_t sky[QC_AZ_BINS * QC_EL_BINS];
} qc_sig_t;

typedef struct {
    int sys;
    uint32_t n_pred_sv;
    uint32_t n_obs_sv;
    uint32_t pred_sky[QC_AZ_BINS * QC_EL_BINS];
    uint32_t obs_sky[QC_AZ_BINS * QC_EL_BINS];
} qc_sys_comp_t;

typedef struct {
    double dt;
    uint32_t count;
} qc_dt_bin_t;

struct obs_qc_tag {
    gtime_t t_start, t_end, prev_time, last_pred_time;
    int has_pos;
    double ref_xyz[3], ref_pos[3]; /* ECEF and LLH (rad, m) */
    uint32_t n_epochs;
    uint32_t n_gaps;
    uint32_t n_clk_jumps;
    double prev_dtr;
    int has_prev_dtr;
    qc_dt_bin_t dt_hist[QC_DT_HIST];
    int n_dt_bins;
    double dt_nom;
    uint32_t n_missing_est;

    int n_sigs;
    qc_sig_t sigs[QC_MAX_SIG];
    qc_sys_comp_t comp[7]; /* G, R, E, J, S, C, I */

    /* Previous epoch per-satellite per-lane tracking for slip & MP */
    gtime_t prev_sat_time[MAXSAT][NFREQ];
    double prev_L[MAXSAT][NFREQ];
    double prev_P[MAXSAT][NFREQ];
    double prev_D[MAXSAT][NFREQ];
    double prev_gf[MAXSAT][NFREQ];
    double prev_mw[MAXSAT][NFREQ];
    uint8_t prev_code[MAXSAT][NFREQ];
    int has_prev[MAXSAT][NFREQ];
    qc_arc_t arcs[MAXSAT][NFREQ];

    /* RF monitor summary */
    uint32_t n_rf_epochs;
    uint8_t rf_nblocks;
    uint8_t rf_max_jam_state[4];
    uint8_t rf_max_jam_ind[4];
    double rf_sum_agc[4];
    double rf_sum_noise[4];
};

static int sys_to_idx(int sys)
{
    switch (sys) {
        case SYS_GPS: return 0;
        case SYS_GLO: return 1;
        case SYS_GAL: return 2;
        case SYS_QZS: return 3;
        case SYS_SBS: return 4;
        case SYS_CMP: return 5;
        case SYS_IRN: return 6;
        default:      return -1;
    }
}

static char idx_to_syschar(int idx)
{
    static const char sc[] = "GREJSCI";
    return (idx >= 0 && idx < 7) ? sc[idx] : '?';
}

static int qc_el_bin(double el_deg)
{
    int b = (int)floor(el_deg / 5.0);
    if (b < 0) b = 0;
    if (b >= QC_EL_BINS) b = QC_EL_BINS - 1;
    return b;
}

static int qc_az_bin(double az_deg)
{
    double a = fmod(az_deg, 360.0);
    int b;
    if (a < 0.0) a += 360.0;
    b = (int)floor(a / 5.0);
    if (b < 0) b = 0;
    if (b >= QC_AZ_BINS) b = QC_AZ_BINS - 1;
    return b;
}

static int qc_snr_bin(double snr)
{
    int b;
    if (snr < 15.0) return 0;
    b = 1 + (int)floor((snr - 15.0) / 5.0);
    if (b >= QC_SNR_BINS) b = QC_SNR_BINS - 1;
    return b;
}

static qc_sig_t *qc_get_sig(obs_qc_t *qc, int sys, uint8_t code)
{
    int i;
    if (code == CODE_NONE || sys <= 0) return NULL;
    for (i = 0; i < qc->n_sigs; i++) {
        if (qc->sigs[i].sys == sys && qc->sigs[i].code == code) {
            return &qc->sigs[i];
        }
    }
    if (qc->n_sigs >= QC_MAX_SIG) return NULL;
    qc_sig_t *s = &qc->sigs[qc->n_sigs++];
    memset(s, 0, sizeof(*s));
    s->sys = sys;
    s->code = code;
    s->min_snr = 999.0;
    for (i = 0; i < QC_AZ_BINS * QC_EL_BINS; i++) {
        s->sky[i].min_snr = 999.0;
    }
    return s;
}

static void qc_flush_arc(qc_sig_t *sig, qc_arc_t *arc)
{
    int i;
    double mean = 0.0;
    if (!sig || !arc || arc->n < 5) {
        if (arc) arc->n = 0;
        return;
    }
    for (i = 0; i < arc->n; i++) mean += arc->buf[i].mp;
    mean /= arc->n;
    for (i = 0; i < arc->n; i++) {
        double d = arc->buf[i].mp - mean;
        double d2 = d * d;
        uint8_t eb = arc->buf[i].el_bin;
        uint8_t sb = arc->buf[i].snr_bin;
        uint16_t si = arc->buf[i].sky_idx;
        sig->sum_mp2 += d2;
        sig->n_mp++;
        if (eb < QC_EL_BINS) {
            sig->el_sum_mp2[eb] += d2;
            sig->el_mp_n[eb]++;
        }
        if (sb < QC_SNR_BINS) {
            sig->snr_sum_mp2[sb] += d2;
            sig->snr_mp_n[sb]++;
        }
        if (si < QC_AZ_BINS * QC_EL_BINS) {
            sig->sky[si].sum_mp2 += d2;
            sig->sky[si].n_mp++;
        }
    }
    arc->n = 0;
}

static void qc_record_dt(obs_qc_t *qc, double dt)
{
    double rdt;
    int i, best = -1;
    if (dt <= 0.005 || dt > 60.0) return;
    rdt = floor(dt * 20.0 + 0.5) / 20.0; /* 0.05 s resolution */
    for (i = 0; i < qc->n_dt_bins; i++) {
        if (fabs(qc->dt_hist[i].dt - rdt) < 0.02) {
            qc->dt_hist[i].count++;
            return;
        }
    }
    if (qc->n_dt_bins < QC_DT_HIST) {
        qc->dt_hist[qc->n_dt_bins].dt = rdt;
        qc->dt_hist[qc->n_dt_bins].count = 1;
        qc->n_dt_bins++;
        return;
    }
    for (i = 0; i < qc->n_dt_bins; i++) {
        if (best < 0 || qc->dt_hist[i].count < qc->dt_hist[best].count) best = i;
    }
    if (best >= 0 && qc->dt_hist[best].count == 1) {
        qc->dt_hist[best].dt = rdt;
        qc->dt_hist[best].count = 1;
    }
}

static int qc_select_ref_lane(const obsd_t *obs, const nav_t *nav, int lane,
                              double f_i, double *f_j_out)
{
    int j, best_j = -1;
    double best_score = -1.0, best_fj = 0.0;
    for (j = 0; j < NFREQ; j++) {
        double f_j, sep, alpha, score;
        if (j == lane || obs->L[j] == 0.0 || obs->code[j] == CODE_NONE) continue;
        f_j = sat2freq(obs->sat, obs->code[j], nav);
        if (f_j <= 0.0) continue;
        sep = fabs(f_i - f_j);
        if (sep < 1.0e6) continue;
        /* Prefer widest separation (smallest noise amplification) & L1/E1/B1C */
        alpha = fabs((f_i * f_i + f_j * f_j) / (f_i * f_i - f_j * f_j));
        score = 100.0 / (alpha + 0.1) + (j == 0 ? 1.0 : 0.0);
        if (score > best_score) {
            best_score = score;
            best_j = j;
            best_fj = f_j;
        }
    }
    if (f_j_out) *f_j_out = best_fj;
    return best_j;
}

static void qc_eval_sky_completeness(obs_qc_t *qc, const obsd_t *obs, int n,
                                     const nav_t *nav)
{
    gtime_t t = obs[0].time;
    int seen[MAXSAT] = {0};
    int s, i;
    if (!qc->has_pos || !nav) return;
    if (qc->last_pred_time.time != 0 &&
        fabs(timediff(t, qc->last_pred_time)) < QC_PRED_STEP) {
        return;
    }
    qc->last_pred_time = t;

    for (i = 0; i < n; i++) {
        if (obs[i].sat > 0 && obs[i].sat <= MAXSAT) seen[obs[i].sat - 1] = 1;
    }
    for (s = 1; s <= MAXSAT; s++) {
        int sys = satsys(s, NULL), sidx = sys_to_idx(sys);
        double rs[6] = {0}, dts[2] = {0}, var = 0.0, r, e[3], azel[2];
        int svh = 0, ab, eb, si;
        if (sidx < 0) continue;
        if (!satpos(t, t, s, EPHOPT_BRDC, nav, rs, dts, &var, &svh)) continue;
        if (svh != 0) continue;
        if ((r = geodist(rs, qc->ref_xyz, e)) <= 0.0) continue;
        satazel(qc->ref_pos, e, azel);
        if (azel[1] * R2D < QC_MIN_EL_DEG) continue;
        ab = qc_az_bin(azel[0] * R2D);
        eb = qc_el_bin(azel[1] * R2D);
        si = ab * QC_EL_BINS + eb;
        qc->comp[sidx].n_pred_sv++;
        qc->comp[sidx].pred_sky[si]++;
        if (seen[s - 1]) {
            qc->comp[sidx].n_obs_sv++;
            qc->comp[sidx].obs_sky[si]++;
        }
    }
}

extern obs_qc_t *obs_qc_create(const double *approx_xyz)
{
    obs_qc_t *qc = (obs_qc_t *)calloc(1, sizeof(obs_qc_t));
    int i, j;
    if (!qc) return NULL;
    for (i = 0; i < 7; i++) qc->comp[i].sys = (i == 0 ? SYS_GPS : i == 1 ? SYS_GLO :
                                              i == 2 ? SYS_GAL : i == 3 ? SYS_QZS :
                                              i == 4 ? SYS_SBS : i == 5 ? SYS_CMP : SYS_IRN);
    for (i = 0; i < MAXSAT; i++) {
        for (j = 0; j < NFREQ; j++) qc->arcs[i][j].ref_lane = -1;
    }
    if (approx_xyz && norm(approx_xyz, 3) > RE_WGS84 / 2.0) {
        matcpy(qc->ref_xyz, approx_xyz, 3, 1);
        ecef2pos(qc->ref_xyz, qc->ref_pos);
        qc->has_pos = 1;
    }
    return qc;
}

extern void obs_qc_free(obs_qc_t *qc)
{
    free(qc);
}

extern void obs_qc_rf(obs_qc_t *qc, const rcv_rf_mon_t *rf)
{
    int b;
    if (!qc || !rf || rf->nblocks == 0) return;
    qc->n_rf_epochs++;
    if (rf->nblocks > qc->rf_nblocks) qc->rf_nblocks = rf->nblocks;
    for (b = 0; b < (int)rf->nblocks && b < 4; b++) {
        if (rf->jam_state[b] > qc->rf_max_jam_state[b]) qc->rf_max_jam_state[b] = rf->jam_state[b];
        if (rf->jam_ind[b]   > qc->rf_max_jam_ind[b])   qc->rf_max_jam_ind[b]   = rf->jam_ind[b];
        qc->rf_sum_agc[b]   += rf->agc[b];
        qc->rf_sum_noise[b] += rf->noise[b];
    }
}

extern void obs_qc_epoch(obs_qc_t *qc, const obsd_t *obs, int n, const nav_t *nav)
{
    prcopt_t popt = prcopt_default;
    sol_t sol = {{0}};
    char msg[128];
    double azel[MAXOBS * 2] = {0};
    int i, j;

    if (!qc || !obs || n <= 0) return;

    if (qc->t_start.time == 0) qc->t_start = obs[0].time;
    qc->t_end = obs[0].time;
    if (qc->prev_time.time != 0) {
        double dt = timediff(obs[0].time, qc->prev_time);
        qc_record_dt(qc, dt);
    }
    qc->prev_time = obs[0].time;
    qc->n_epochs++;

    /* Estimate receiver position / clock via pntpos if needed or to track clock jumps */
    popt.navsys = SYS_ALL;
    popt.elmin = 5.0 * D2R;
    popt.nf = NFREQ;
    if (nav && (nav->n > 0 || nav->ng > 0) &&
        pntpos(obs, n, nav, &popt, &sol, azel, NULL, msg)) {
        if (!qc->has_pos && norm(sol.rr, 3) > RE_WGS84 / 2.0) {
            matcpy(qc->ref_xyz, sol.rr, 3, 1);
            ecef2pos(qc->ref_xyz, qc->ref_pos);
            qc->has_pos = 1;
        }
        if (qc->has_prev_dtr && fabs(sol.dtr[0] - qc->prev_dtr) > 0.0005) {
            qc->n_clk_jumps++;
        }
        qc->prev_dtr = sol.dtr[0];
        qc->has_prev_dtr = 1;
    }

    qc_eval_sky_completeness(qc, obs, n, nav);

    for (i = 0; i < n && i < MAXOBS; i++) {
        int sat = obs[i].sat, sys = satsys(sat, NULL);
        double sat_az = 0.0, sat_el = 45.0;
        int has_azel = 0;
        if (sat <= 0 || sat > MAXSAT || sys <= 0) continue;

        if (azel[1 + i * 2] > 0.0) {
            sat_az = azel[i * 2] * R2D;
            sat_el = azel[1 + i * 2] * R2D;
            has_azel = 1;
        } else if (qc->has_pos && nav) {
            double rs[6] = {0}, dts[2] = {0}, var = 0.0, e[3], ae[2];
            int svh = 0;
            if (satpos(obs[i].time, obs[i].time, sat, EPHOPT_BRDC, nav, rs, dts, &var, &svh) &&
                geodist(rs, qc->ref_xyz, e) > 0.0) {
                satazel(qc->ref_pos, e, ae);
                sat_az = ae[0] * R2D;
                sat_el = ae[1] * R2D;
                has_azel = (sat_el >= 0.0);
            }
        }
        if (!has_azel) continue;

        int eb = qc_el_bin(sat_el);
        int ab = qc_az_bin(sat_az);
        uint16_t sky_idx = (uint16_t)(ab * QC_EL_BINS + eb);

        for (j = 0; j < NFREQ; j++) {
            uint8_t code = obs[i].code[j];
            double f_i = 0.0, f_j = 0.0;
            qc_sig_t *sig;
            int sb, ref_j;
            if (code == CODE_NONE) continue;
            if (obs[i].P[j] == 0.0 && obs[i].L[j] == 0.0 && obs[i].SNR[j] == 0.0f) continue;

            sig = qc_get_sig(qc, sys, code);
            if (!sig) continue;
            if (nav) f_i = sat2freq(sat, code, nav);

            sb = qc_snr_bin(obs[i].SNR[j]);
            sig->n_obs++;
            if (obs[i].P[j] != 0.0) sig->n_code++;
            if (obs[i].L[j] != 0.0) sig->n_phase++;
            if (obs[i].D[j] != 0.0f) sig->n_dop++;

            if (obs[i].SNR[j] > 0.0f) {
                sig->sum_snr += obs[i].SNR[j];
                if (obs[i].SNR[j] < sig->min_snr) sig->min_snr = obs[i].SNR[j];
                if (obs[i].SNR[j] > sig->max_snr) sig->max_snr = obs[i].SNR[j];
                sig->el_n[eb]++;
                sig->el_sum_snr[eb] += obs[i].SNR[j];
                sig->snr_n[sb]++;
            }
            if (obs[i].Pstd[j] > 0.0f) {
                sig->sum_pstd += obs[i].Pstd[j];
                sig->n_pstd++;
            }
            if (obs[i].Lstd[j] > 0.0f) {
                sig->sum_lstd += obs[i].Lstd[j];
                sig->n_lstd++;
            }

            /* Sky grid accumulation */
            qc_sky_cell_t *cell = &sig->sky[sky_idx];
            cell->n_obs++;
            if (obs[i].SNR[j] > 0.0f) {
                cell->sum_snr += obs[i].SNR[j];
                if (obs[i].SNR[j] < cell->min_snr) cell->min_snr = obs[i].SNR[j];
            }
            if (obs[i].Pstd[j] > 0.0f) { cell->sum_pstd += obs[i].Pstd[j]; cell->n_pstd++; }
            if (obs[i].Lstd[j] > 0.0f) { cell->sum_lstd += obs[i].Lstd[j]; cell->n_lstd++; }

            int lli_slip = (obs[i].L[j] != 0.0 && (obs[i].LLI[j] & LLI_SLIP)) ? 1 : 0;
            int halfc    = (obs[i].L[j] != 0.0 && (obs[i].LLI[j] & LLI_HALFC)) ? 1 : 0;
            if (lli_slip) { sig->n_lli_slip++; cell->n_slip++; }
            if (halfc)    { sig->n_halfc++;    cell->n_halfc++; }

            /* Reference lane for GF / MW / MP */
            ref_j = (f_i > 0.0 && nav) ? qc_select_ref_lane(&obs[i], nav, j, f_i, &f_j) : -1;

            double gf_cur = 0.0, mw_cur = 0.0;
            int has_gf = 0, has_mw = 0, gf_slip = 0, dop_slip = 0, mw_slip = 0;
            if (ref_j >= 0 && obs[i].L[j] != 0.0 && obs[i].L[ref_j] != 0.0) {
                double phi_i = obs[i].L[j] * CLIGHT / f_i;
                double phi_j = obs[i].L[ref_j] * CLIGHT / f_j;
                gf_cur = phi_i - phi_j;
                has_gf = 1;
                if (obs[i].P[j] != 0.0 && obs[i].P[ref_j] != 0.0) {
                    mw_cur = (obs[i].L[j] - obs[i].L[ref_j]) * CLIGHT / (f_i - f_j) -
                             (f_i * obs[i].P[j] + f_j * obs[i].P[ref_j]) / (f_i + f_j);
                    has_mw = 1;
                }
            }

            if (qc->has_prev[sat - 1][j] && qc->prev_code[sat - 1][j] == code) {
                double dt = timediff(obs[i].time, qc->prev_sat_time[sat - 1][j]);
                if (dt > 0.0 && dt <= 15.0) {
                    if (has_gf && qc->prev_gf[sat - 1][j] != 0.0 &&
                        fabs(gf_cur - qc->prev_gf[sat - 1][j]) > 0.05) {
                        gf_slip = 1;
                        sig->n_gf_slip++;
                    }
                    if (f_i > 0.0 && obs[i].L[j] != 0.0 && qc->prev_L[sat - 1][j] != 0.0 &&
                        obs[i].D[j] != 0.0f && qc->prev_D[sat - 1][j] != 0.0) {
                        double dL_m = (obs[i].L[j] - qc->prev_L[sat - 1][j]) * (CLIGHT / f_i);
                        double dD_m = -0.5 * (obs[i].D[j] + qc->prev_D[sat - 1][j]) * (CLIGHT / f_i) * dt;
                        if (fabs(dL_m - dD_m) > (0.5 > 0.25 * dt ? 0.5 : 0.25 * dt)) {
                            dop_slip = 1;
                            sig->n_dop_slip++;
                        }
                    }
                    if (has_mw && qc->prev_mw[sat - 1][j] != 0.0) {
                        double lam_wl = CLIGHT / fabs(f_i - f_j);
                        if (fabs(mw_cur - qc->prev_mw[sat - 1][j]) > 1.5 * lam_wl) {
                            mw_slip = 1;
                            sig->n_mw_slip++;
                        }
                    }
                } else {
                    qc_flush_arc(sig, &qc->arcs[sat - 1][j]);
                }
            }

            /* Multipath linear combination */
            if (ref_j >= 0 && obs[i].P[j] != 0.0 && obs[i].L[j] != 0.0 && obs[i].L[ref_j] != 0.0) {
                qc_arc_t *arc = &qc->arcs[sat - 1][j];
                double phi_i = obs[i].L[j] * CLIGHT / f_i;
                double phi_j = obs[i].L[ref_j] * CLIGHT / f_j;
                double denom = f_i * f_i - f_j * f_j;
                double mp = obs[i].P[j] - ((f_i * f_i + f_j * f_j) / denom) * phi_i +
                            ((2.0 * f_j * f_j) / denom) * phi_j;
                int ref_slip = (obs[i].LLI[ref_j] & LLI_SLIP) ? 1 : 0;
                if (arc->ref_lane != ref_j || lli_slip || ref_slip || gf_slip ||
                    arc->n >= QC_ARC_CHUNK) {
                    qc_flush_arc(sig, arc);
                    arc->ref_lane = ref_j;
                }
                arc->buf[arc->n].mp = mp;
                arc->buf[arc->n].el_bin = (uint8_t)eb;
                arc->buf[arc->n].snr_bin = (uint8_t)sb;
                arc->buf[arc->n].sky_idx = sky_idx;
                arc->n++;
            } else {
                qc_flush_arc(sig, &qc->arcs[sat - 1][j]);
            }

            qc->has_prev[sat - 1][j] = 1;
            qc->prev_sat_time[sat - 1][j] = obs[i].time;
            qc->prev_code[sat - 1][j] = code;
            qc->prev_L[sat - 1][j] = obs[i].L[j];
            qc->prev_P[sat - 1][j] = obs[i].P[j];
            qc->prev_D[sat - 1][j] = obs[i].D[j];
            qc->prev_gf[sat - 1][j] = has_gf ? gf_cur : 0.0;
            qc->prev_mw[sat - 1][j] = has_mw ? mw_cur : 0.0;
            (void)dop_slip;
            (void)mw_slip;
        }
    }
}

extern void obs_qc_finalize(obs_qc_t *qc)
{
    int i, j, best = -1;
    uint32_t max_cnt = 0;
    double span;
    if (!qc) return;

    /* Flush all open MP arcs */
    for (i = 0; i < MAXSAT; i++) {
        for (j = 0; j < NFREQ; j++) {
            if (qc->arcs[i][j].n > 0) {
                int sat = i + 1, sys = satsys(sat, NULL);
                qc_sig_t *sig = qc_get_sig(qc, sys, qc->prev_code[i][j]);
                qc_flush_arc(sig, &qc->arcs[i][j]);
            }
        }
    }
    /* Determine nominal dt */
    for (i = 0; i < qc->n_dt_bins; i++) {
        if (qc->dt_hist[i].count > max_cnt) {
            max_cnt = qc->dt_hist[i].count;
            best = i;
        }
    }
    qc->dt_nom = (best >= 0) ? qc->dt_hist[best].dt : 1.0;
    span = (qc->t_start.time && qc->t_end.time) ? timediff(qc->t_end, qc->t_start) : 0.0;
    if (qc->dt_nom > 0.0 && span > 0.0) {
        uint32_t expected = (uint32_t)floor(span / qc->dt_nom + 0.5) + 1;
        qc->n_missing_est = (expected > qc->n_epochs) ? (expected - qc->n_epochs) : 0;
    }
    /* Count gaps from dt_hist */
    qc->n_gaps = 0;
    for (i = 0; i < qc->n_dt_bins; i++) {
        if (qc->dt_nom > 0.0 && qc->dt_hist[i].dt > 1.5 * qc->dt_nom) {
            qc->n_gaps += qc->dt_hist[i].count;
        }
    }
}

extern int obs_qc_write_json(const obs_qc_t *qc, const char *path)
{
    FILE *fp;
    char t1[40] = "", t2[40] = "";
    int i, b, first = 1;
    if (!qc || !path || !*path) return 0;
    if (!(fp = fopen(path, "w"))) return 0;

    if (qc->t_start.time) time2str(qc->t_start, t1, 0);
    if (qc->t_end.time)   time2str(qc->t_end, t2, 0);

    fprintf(fp, "{\n");
    fprintf(fp, "  \"session\": {\n");
    fprintf(fp, "    \"start_gpst\": \"%s\",\n", t1);
    fprintf(fp, "    \"end_gpst\": \"%s\",\n", t2);
    fprintf(fp, "    \"epochs\": %u,\n", qc->n_epochs);
    fprintf(fp, "    \"nominal_dt_s\": %.3f,\n", qc->dt_nom);
    fprintf(fp, "    \"gaps\": %u,\n", qc->n_gaps);
    fprintf(fp, "    \"missing_epochs_est\": %u,\n", qc->n_missing_est);
    fprintf(fp, "    \"clock_jumps\": %u,\n", qc->n_clk_jumps);
    fprintf(fp, "    \"ref_xyz\": [%.4f, %.4f, %.4f]\n",
            qc->ref_xyz[0], qc->ref_xyz[1], qc->ref_xyz[2]);
    fprintf(fp, "  },\n");

    fprintf(fp, "  \"rf_monitor\": {\n");
    fprintf(fp, "    \"epochs\": %u,\n", qc->n_rf_epochs);
    fprintf(fp, "    \"nblocks\": %u,\n", qc->rf_nblocks);
    fprintf(fp, "    \"blocks\": [");
    for (b = 0; b < (int)qc->rf_nblocks && b < 4; b++) {
        double mean_agc = qc->n_rf_epochs > 0 ? qc->rf_sum_agc[b] / qc->n_rf_epochs : 0.0;
        double mean_noise = qc->n_rf_epochs > 0 ? qc->rf_sum_noise[b] / qc->n_rf_epochs : 0.0;
        fprintf(fp, "%s{\"block\": %d, \"max_jam_state\": %u, \"max_jam_ind\": %u, \"mean_agc\": %.1f, \"mean_noise\": %.1f}",
                b > 0 ? ", " : "", b, qc->rf_max_jam_state[b], qc->rf_max_jam_ind[b],
                mean_agc, mean_noise);
    }
    fprintf(fp, "]\n  },\n");

    fprintf(fp, "  \"constellation_completeness\": {\n");
    for (i = 0; i < 7; i++) {
        double pct = qc->comp[i].n_pred_sv > 0 ?
                     100.0 * qc->comp[i].n_obs_sv / qc->comp[i].n_pred_sv : 0.0;
        if (qc->comp[i].n_pred_sv == 0 && qc->comp[i].n_obs_sv == 0) continue;
        fprintf(fp, "%s    \"%c\": {\"predicted\": %u, \"observed\": %u, \"completeness_pct\": %.2f}",
                first ? "" : ",\n", idx_to_syschar(i),
                qc->comp[i].n_pred_sv, qc->comp[i].n_obs_sv, pct);
        first = 0;
    }
    fprintf(fp, "\n  },\n");

    fprintf(fp, "  \"signals\": [\n");
    for (i = 0; i < qc->n_sigs; i++) {
        const qc_sig_t *s = &qc->sigs[i];
        int sidx = sys_to_idx(s->sys);
        const char *cstr = code2obs(s->code);
        double mean_snr = s->n_obs > 0 ? s->sum_snr / s->n_obs : 0.0;
        double mp_rms = s->n_mp > 0 ? sqrt(s->sum_mp2 / s->n_mp) : 0.0;
        double mean_pstd = s->n_pstd > 0 ? s->sum_pstd / s->n_pstd : 0.0;
        double mean_lstd = s->n_lstd > 0 ? s->sum_lstd / s->n_lstd : 0.0;
        double pstd_cal = (mean_pstd > 0.0 && mp_rms > 0.0) ? mp_rms / mean_pstd : 0.0;
        double lli_pct = s->n_phase > 0 ? 100.0 * s->n_lli_slip / s->n_phase : 0.0;
        double halfc_pct = s->n_phase > 0 ? 100.0 * s->n_halfc / s->n_phase : 0.0;
        double gf_pct = s->n_phase > 0 ? 100.0 * s->n_gf_slip / s->n_phase : 0.0;
        double dop_pct = s->n_phase > 0 ? 100.0 * s->n_dop_slip / s->n_phase : 0.0;
        double mw_pct = s->n_phase > 0 ? 100.0 * s->n_mw_slip / s->n_phase : 0.0;

        fprintf(fp, "    {\n");
        fprintf(fp, "      \"sys\": \"%c\", \"code\": \"%s\",\n",
                idx_to_syschar(sidx), *cstr ? cstr : "--");
        fprintf(fp, "      \"n_obs\": %u, \"n_code\": %u, \"n_phase\": %u,\n",
                s->n_obs, s->n_code, s->n_phase);
        fprintf(fp, "      \"mean_snr_dbhz\": %.2f, \"min_snr_dbhz\": %.1f, \"max_snr_dbhz\": %.1f,\n",
                mean_snr, s->min_snr < 900.0 ? s->min_snr : 0.0, s->max_snr);
        fprintf(fp, "      \"mp_rms_m\": %.4f, \"mp_samples\": %u,\n", mp_rms, s->n_mp);
        fprintf(fp, "      \"mean_pstd_m\": %.4f, \"mean_lstd_cyc\": %.5f, \"pstd_cal_ratio\": %.3f,\n",
                mean_pstd, mean_lstd, pstd_cal);
        fprintf(fp, "      \"lli_slip_pct\": %.3f, \"halfc_pct\": %.3f, \"gf_slip_pct\": %.3f, \"dop_slip_pct\": %.3f, \"mw_slip_pct\": %.3f,\n",
                lli_pct, halfc_pct, gf_pct, dop_pct, mw_pct);
        fprintf(fp, "      \"el_bins_5deg\": [");
        for (b = 0; b < QC_EL_BINS; b++) {
            double esnr = s->el_n[b] > 0 ? s->el_sum_snr[b] / s->el_n[b] : 0.0;
            double emp  = s->el_mp_n[b] > 0 ? sqrt(s->el_sum_mp2[b] / s->el_mp_n[b]) : 0.0;
            fprintf(fp, "%s{\"el\": %d, \"n\": %u, \"snr\": %.1f, \"mp\": %.4f}",
                    b > 0 ? "," : "", b * 5, s->el_n[b], esnr, emp);
        }
        fprintf(fp, "],\n");
        fprintf(fp, "      \"snr_bins_5db\": [");
        for (b = 0; b < QC_SNR_BINS; b++) {
            int snr_lo = (b == 0) ? 0 : (10 + b * 5);
            double smp = s->snr_mp_n[b] > 0 ? sqrt(s->snr_sum_mp2[b] / s->snr_mp_n[b]) : 0.0;
            fprintf(fp, "%s{\"snr_min\": %d, \"n\": %u, \"mp\": %.4f}",
                    b > 0 ? "," : "", snr_lo, s->snr_n[b], smp);
        }
        fprintf(fp, "]\n");
        fprintf(fp, "    }%s\n", (i + 1 < qc->n_sigs) ? "," : "");
    }
    fprintf(fp, "  ]\n}\n");
    fclose(fp);
    return 1;
}

extern int obs_qc_write_csv(const obs_qc_t *qc, const char *path)
{
    FILE *fp;
    int i;
    if (!qc || !path || !*path) return 0;
    if (!(fp = fopen(path, "w"))) return 0;
    fprintf(fp, "sys,code,n_obs,n_code,n_phase,mean_snr,mp_rms_m,mp_n,mean_pstd_m,mean_lstd_cyc,pstd_cal_ratio,lli_slip_pct,halfc_pct,gf_slip_pct,dop_slip_pct,mw_slip_pct\n");
    for (i = 0; i < qc->n_sigs; i++) {
        const qc_sig_t *s = &qc->sigs[i];
        int sidx = sys_to_idx(s->sys);
        const char *cstr = code2obs(s->code);
        double mean_snr = s->n_obs > 0 ? s->sum_snr / s->n_obs : 0.0;
        double mp_rms = s->n_mp > 0 ? sqrt(s->sum_mp2 / s->n_mp) : 0.0;
        double mean_pstd = s->n_pstd > 0 ? s->sum_pstd / s->n_pstd : 0.0;
        double mean_lstd = s->n_lstd > 0 ? s->sum_lstd / s->n_lstd : 0.0;
        double pstd_cal = (mean_pstd > 0.0 && mp_rms > 0.0) ? mp_rms / mean_pstd : 0.0;
        fprintf(fp, "%c,%s,%u,%u,%u,%.2f,%.4f,%u,%.4f,%.5f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                idx_to_syschar(sidx), *cstr ? cstr : "--",
                s->n_obs, s->n_code, s->n_phase, mean_snr, mp_rms, s->n_mp,
                mean_pstd, mean_lstd, pstd_cal,
                s->n_phase > 0 ? 100.0 * s->n_lli_slip / s->n_phase : 0.0,
                s->n_phase > 0 ? 100.0 * s->n_halfc / s->n_phase : 0.0,
                s->n_phase > 0 ? 100.0 * s->n_gf_slip / s->n_phase : 0.0,
                s->n_phase > 0 ? 100.0 * s->n_dop_slip / s->n_phase : 0.0,
                s->n_phase > 0 ? 100.0 * s->n_mw_slip / s->n_phase : 0.0);
    }
    fclose(fp);
    return 1;
}

extern int obs_qc_write_skygrid_csv(const obs_qc_t *qc, const char *path)
{
    FILE *fp;
    int i, ab, eb;
    if (!qc || !path || !*path) return 0;
    if (!(fp = fopen(path, "w"))) return 0;
    fprintf(fp, "sys,code,az_deg,el_deg,n_pred,n_comp_obs,completeness_pct,n_obs,mean_snr,min_snr,mp_rms_m,n_mp,slip_pct,halfc_pct,mean_pstd_m,mean_lstd_cyc\n");
    for (i = 0; i < qc->n_sigs; i++) {
        const qc_sig_t *s = &qc->sigs[i];
        int sidx = sys_to_idx(s->sys);
        const char *cstr = code2obs(s->code);
        if (sidx < 0) continue;
        for (ab = 0; ab < QC_AZ_BINS; ab++) {
            for (eb = 0; eb < QC_EL_BINS; eb++) {
                int si = ab * QC_EL_BINS + eb;
                const qc_sky_cell_t *c = &s->sky[si];
                uint32_t np = qc->comp[sidx].pred_sky[si];
                uint32_t no = qc->comp[sidx].obs_sky[si];
                if (c->n_obs == 0 && np == 0) continue;
                fprintf(fp, "%c,%s,%.1f,%.1f,%u,%u,%.2f,%u,%.2f,%.1f,%.4f,%u,%.3f,%.3f,%.4f,%.5f\n",
                        idx_to_syschar(sidx), *cstr ? cstr : "--",
                        ab * 5.0 + 2.5, eb * 5.0 + 2.5,
                        np, no,
                        np > 0 ? 100.0 * no / np : 0.0,
                        c->n_obs,
                        c->n_obs > 0 ? c->sum_snr / c->n_obs : 0.0,
                        c->min_snr < 900.0 ? c->min_snr : 0.0,
                        c->n_mp > 0 ? sqrt(c->sum_mp2 / c->n_mp) : 0.0,
                        c->n_mp,
                        c->n_obs > 0 ? 100.0 * c->n_slip / c->n_obs : 0.0,
                        c->n_obs > 0 ? 100.0 * c->n_halfc / c->n_obs : 0.0,
                        c->n_pstd > 0 ? c->sum_pstd / c->n_pstd : 0.0,
                        c->n_lstd > 0 ? c->sum_lstd / c->n_lstd : 0.0);
            }
        }
    }
    fclose(fp);
    return 1;
}
