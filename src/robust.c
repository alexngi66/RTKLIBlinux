/*------------------------------------------------------------------------------
* robust.c : Phase 5 shared robust M-estimation, TDCP, EWL/WL & env classifier
*
*          Copyright (C) 2026 by RTKLIB-EX-LINUX Contributors
*
* notes :
*     - Engine-agnostic primitives shared by RTK (rtkpos.c), PPP (ppp.c),
*       SPP (pntpos.c), and stateless hold validation (Phase 5C).
*-----------------------------------------------------------------------------*/
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "rtklib.h"

#define SQR(x) ((x)*(x))
#define MIN(x,y) ((x)<=(y)?(x):(y))
#define MAX(x,y) ((x)>=(y)?(x):(y))
#define ROUND(x) ((int)floor((x)+0.5))
#define REL_HUMI 0.7

#define NP(opt)     ((opt)->dynamics==0?3:9)
#define NI(opt)     ((opt)->ionoopt!=IONOOPT_EST?0:MAXSAT)
#define NT(opt)     ((opt)->tropopt<TROPOPT_EST?0:((opt)->tropopt<TROPOPT_ESTG?2:6))
#define NL(opt)     ((opt)->glomodear!=GLO_ARMODE_AUTOCAL?0:NFREQGLO)
#define NR(opt)     (NP(opt)+NI(opt)+NT(opt)+NL(opt))
#define IB(s,f,opt) (NR(opt)+MAXSAT*(f)+(s)-1)

/* 3-zone IGG-III weight function ----------------------------------------------
* args   : double std_res  I  standardized residual |v|/sigma
*          double k0       I  full-weight threshold (typical 2.0-2.5)
*          double k1       I  zero-weight cutoff (typical 4.5-6.0)
* return : weight in [0.0, 1.0]
*-----------------------------------------------------------------------------*/
extern double igg3_weight(double std_res, double k0, double k1)
{
    double u = fabs(std_res), t;
    if (k0 <= 0.0) k0 = 2.5;
    if (k1 <= k0) k1 = k0 + 2.5;
    if (u <= k0) return 1.0;
    if (u >= k1) return 0.0;
    t = (k1 - u) / (k1 - k0);
    return (k0 / u) * t * t;
}
/* 3-zone IGG-III variance inflation scale -------------------------------------
* return : 1.0 (full weight), >1.0 (inflated variance), or 0.0 (reject)
*-----------------------------------------------------------------------------*/
extern double igg3_var_scale(double std_res, double k0, double k1)
{
    double w = igg3_weight(std_res, k0, k1);
    if (w <= 0.0) return 0.0;
    return (w < 1e-4) ? 1e4 : (1.0 / w);
}
/* choose cleanest shared band for TDCP on a matched obs pair ----------------*/
static int select_tdcp_band(const obsd_t *cur, const obsd_t *prv,
                            const nav_t *nav, const prcopt_t *opt,
                            double *freq_out)
{
    int f, best_f = -1, nf = MIN(opt ? opt->nf : NFREQ, NFREQ);
    double best_score = -1.0, best_freq = 0.0;

    for (f = 0; f < nf; f++) {
        double fq, score;
        if (cur->L[f] == 0.0 || prv->L[f] == 0.0) continue;
        if ((cur->LLI[f] & LLI_SLIP) || ((cur->LLI[f] ^ prv->LLI[f]) & LLI_HALFC)) continue;
        if (cur->SNR[f] > 0.0f && cur->SNR[f] < 24.0f) continue;
        fq = sat2freq(cur->sat, cur->code[f], nav);
        if (fq <= 0.0) continue;
        score = (cur->SNR[f] > 0.0f ? (double)cur->SNR[f] : 35.0) -
                (cur->Lstd[f] > 0.0f ? (double)cur->Lstd[f] * 200.0 : 0.0);
        if (best_f < 0 || score > best_score) {
            best_f = f;
            best_score = score;
            best_freq = fq;
        }
    }
    if (freq_out) *freq_out = best_freq;
    return best_f;
}
/* Doppler velocity fallback for delta-position --------------------------------*/
static int doppler_delta_pos(const obsd_t *obs_cur, int n_cur,
                             const tdcp_hist_t *prev, const nav_t *nav,
                             const prcopt_t *opt, double dt, tdcp_sol_t *sol)
{
    double *rs, *dts, *var, *H, *v, *var_m, x[4] = {0}, Q[16] = {0}, pos[3];
    int *svh, i, j, k, nv = 0, it, nf = MIN(opt ? opt->nf : NFREQ, NFREQ);
    double rms = 0.0;

    if (n_cur <= 0 || !prev || norm(prev->rr, 3) <= RE_WGS84 / 2.0) return 0;

    rs = mat(6, n_cur); dts = mat(2, n_cur); var = mat(1, n_cur);
    svh = imat(n_cur, 1);
    H = zeros(4, n_cur); v = mat(n_cur, 1); var_m = mat(n_cur, 1);

    satposs(obs_cur[0].time, obs_cur, n_cur, nav,
            opt ? opt->sateph : EPHOPT_BRDC, rs, dts, var, svh);
    ecef2pos(prev->rr, pos);

    for (it = 0; it < 4; it++) {
        nv = 0;
        for (i = 0; i < n_cur && i < MAXOBS; i++) {
            double r, e[3], azel[2], vs[3], rate, fq = 0.0, sig, sc;
            int sat = obs_cur[i].sat, f_sel = -1;

            if (satexclude(sat, var[i], svh[i], opt)) continue;
            if ((r = geodist(rs + i * 6, prev->rr, e)) <= 0.0) continue;
            if (satazel(pos, e, azel) < (opt ? opt->elmin : 15.0 * D2R)) continue;

            for (j = 0; j < nf; j++) {
                if (obs_cur[i].D[j] != 0.0 &&
                    (fq = sat2freq(sat, obs_cur[i].code[j], nav)) > 0.0) {
                    f_sel = j;
                    break;
                }
            }
            if (f_sel < 0) continue;

            for (k = 0; k < 3; k++) vs[k] = rs[k + 3 + i * 6];
            rate = dot(vs, e, 3) - CLIGHT * dts[1 + i * 2];
            v[nv] = (-CLIGHT / fq) * obs_cur[i].D[f_sel] -
                    (rate + dot(x, e, 3) * (-1.0) + x[3]);
            /* Linearized equation: -e^T * v_rcv + clk_drift = -lam*D - sat_rate */
            v[nv] = ((-CLIGHT / fq) * obs_cur[i].D[f_sel] - rate) -
                    (-dot(x, e, 3) + x[3]);

            sig = 0.20 / MAX(sin(azel[1]), 0.15);
            if (it > 0) {
                sc = igg3_var_scale(v[nv] / sig, 2.5, 5.0);
                if (sc <= 0.0) continue;
                sig *= sqrt(sc);
            }
            for (k = 0; k < 3; k++) H[k + nv * 4] = -e[k];
            H[3 + nv * 4] = 1.0;
            var_m[nv] = SQR(sig);
            nv++;
        }
        if (nv < 4) break;
        {
            double *Hw = mat(4, nv), *vw = mat(nv, 1), dx[4] = {0};
            for (i = 0; i < nv; i++) {
                double w = 1.0 / sqrt(var_m[i]);
                vw[i] = v[i] * w;
                for (k = 0; k < 4; k++) Hw[k + i * 4] = H[k + i * 4] * w;
            }
            if (lsq(Hw, vw, 4, nv, dx, Q) == 0) {
                for (k = 0; k < 4; k++) x[k] += dx[k];
            }
            free(Hw); free(vw);
        }
    }

    if (nv >= 4) {
        for (i = 0; i < nv; i++) rms += v[i] * v[i];
        rms = sqrt(rms / nv);
        sol->mode = 2;
        sol->n_used = nv;
        sol->dt = dt;
        for (k = 0; k < 3; k++) sol->dr[k] = x[k] * dt;
        sol->dclk = x[3] * dt;
        sol->rms = rms * fabs(dt);
        for (i = 0; i < 3; i++) for (j = 0; j < 3; j++) {
            sol->cov[i + j * 3] = Q[i + j * 4] * SQR(dt) * MAX(SQR(rms), 0.04);
        }
    }
    free(rs); free(dts); free(var); free(svh); free(H); free(v); free(var_m);
    return sol->mode == 2;
}
/* ambiguity-free multi-constellation TDCP / Doppler delta-position ------------
* args   : obsd_t *obs_cur   I  current rover observations
*          int n_cur         I  number of current rover observations
*          tdcp_hist_t *prev I  previous epoch snapshot
*          nav_t *nav        I  navigation data
*          prcopt_t *opt     I  processing options
*          tdcp_sol_t *sol   O  estimated ECEF displacement r(t) - r(t-1)
* return : 1:TDCP, 2:Doppler fallback, 0:unavailable
*-----------------------------------------------------------------------------*/
extern int tdcp_delta_pos(const obsd_t *obs_cur, int n_cur,
                          const tdcp_hist_t *prev, const nav_t *nav,
                          const prcopt_t *opt, tdcp_sol_t *sol)
{
    double dt, *rs_c, *dts_c, *var_c, *rs_p, *dts_p, *var_p;
    double x[4] = {0}, Q[16] = {0}, pos[3], *H, *v, *var_m, rms = 0.0;
    int *svh_c, *svh_p, idx_p[MAXSAT], i, j, k, it, nv = 0, n_match = 0;
    int m_sat[MAXOBS], m_ic[MAXOBS], m_ip[MAXOBS], m_f[MAXOBS];
    double m_fq[MAXOBS];

    if (!sol) return 0;
    memset(sol, 0, sizeof(*sol));
    if (!obs_cur || n_cur <= 0 || !prev || prev->n <= 0 || !nav) return 0;
    if (norm(prev->rr, 3) <= RE_WGS84 / 2.0) return 0;

    dt = timediff(obs_cur[0].time, prev->time);
    if (fabs(dt) < DTTOL || fabs(dt) > 5.0) return 0;

    for (i = 0; i < MAXSAT; i++) idx_p[i] = -1;
    for (i = 0; i < prev->n && i < MAXOBS; i++) {
        if (prev->obs[i].sat > 0 && prev->obs[i].sat <= MAXSAT) {
            idx_p[prev->obs[i].sat - 1] = i;
        }
    }
    for (i = 0; i < n_cur && i < MAXOBS && n_match < MAXOBS; i++) {
        int s = obs_cur[i].sat, ip, f_sel;
        double fq = 0.0;
        if (s <= 0 || s > MAXSAT || (ip = idx_p[s - 1]) < 0) continue;
        f_sel = select_tdcp_band(&obs_cur[i], &prev->obs[ip], nav, opt, &fq);
        if (f_sel < 0) continue;
        m_sat[n_match] = s;
        m_ic[n_match] = i;
        m_ip[n_match] = ip;
        m_f[n_match] = f_sel;
        m_fq[n_match] = fq;
        n_match++;
    }

    if (n_match < 4) {
        return doppler_delta_pos(obs_cur, n_cur, prev, nav, opt, dt, sol) ? 2 : 0;
    }

    rs_c = mat(6, n_cur); dts_c = mat(2, n_cur); var_c = mat(1, n_cur); svh_c = imat(n_cur, 1);
    rs_p = mat(6, prev->n); dts_p = mat(2, prev->n); var_p = mat(1, prev->n); svh_p = imat(prev->n, 1);
    H = zeros(4, n_match); v = mat(n_match, 1); var_m = mat(n_match, 1);

    satposs(obs_cur[0].time, obs_cur, n_cur, nav,
            opt ? opt->sateph : EPHOPT_BRDC, rs_c, dts_c, var_c, svh_c);
    satposs(prev->time, prev->obs, prev->n, nav,
            opt ? opt->sateph : EPHOPT_BRDC, rs_p, dts_p, var_p, svh_p);
    /* Phase 6B: Hybrid 4-constellation TDCP uses BRDC fallback for uncorrected SVs */
    if (opt && opt->hybrid_ppp && opt->sateph != EPHOPT_BRDC) {
        for (i = 0; i < n_match; i++) {
            int ic = m_ic[i], ip = m_ip[i];
            if (svh_c[ic] == -1 || norm(rs_c + ic * 6, 3) < RE_WGS84 / 2.0) {
                satposs(obs_cur[0].time, obs_cur + ic, 1, nav, EPHOPT_BRDC,
                        rs_c + ic * 6, dts_c + ic * 2, var_c + ic, svh_c + ic);
            }
            if (svh_p[ip] == -1 || norm(rs_p + ip * 6, 3) < RE_WGS84 / 2.0) {
                satposs(prev->time, prev->obs + ip, 1, nav, EPHOPT_BRDC,
                        rs_p + ip * 6, dts_p + ip * 2, var_p + ip, svh_p + ip);
            }
        }
    }
    ecef2pos(prev->rr, pos);

    /* Seed clock step with median range-rate change to stay immune to large jumps */
    {
        double init_clk[MAXOBS];
        int nc = 0;
        for (i = 0; i < n_match; i++) {
            int ic = m_ic[i], ip = m_ip[i], f = m_f[i], s = m_sat[i];
            double rc, rp, ec[3], ep[3], azel[2], dphi, dgeo;
            if (satexclude(s, var_c[ic], svh_c[ic], opt) ||
                satexclude(s, var_p[ip], svh_p[ip], opt)) continue;
            if ((rc = geodist(rs_c + ic * 6, prev->rr, ec)) <= 0.0) continue;
            if ((rp = geodist(rs_p + ip * 6, prev->rr, ep)) <= 0.0) continue;
            if (satazel(pos, ec, azel) < (opt ? opt->elmin : 15.0 * D2R)) continue;
            dphi = (obs_cur[ic].L[f] - prev->obs[ip].L[f]) * (CLIGHT / m_fq[i]);
            dgeo = (rc - rp) - CLIGHT * (dts_c[ic * 2] - dts_p[ip * 2]);
            init_clk[nc++] = dphi - dgeo;
        }
        if (nc >= 4) {
            int p, q;
            for (p = 1; p < nc; p++) {
                double key = init_clk[p];
                for (q = p - 1; q >= 0 && init_clk[q] > key; q--) init_clk[q + 1] = init_clk[q];
                init_clk[q + 1] = key;
            }
            x[3] = init_clk[nc / 2];
        }
    }

    for (it = 0; it < 8; it++) {
        double abs_res[MAXOBS], mad = 0.0;
        int n_abs = 0;

        if (it > 0) {
            for (i = 0; i < n_match; i++) {
                int ic = m_ic[i], ip = m_ip[i], f = m_f[i], s = m_sat[i];
                double rc, rp, ec[3], ep[3], azel[2], dphi, dgeo, rr_try[3];
                if (satexclude(s, var_c[ic], svh_c[ic], opt) ||
                    satexclude(s, var_p[ip], svh_p[ip], opt)) continue;
                for (k = 0; k < 3; k++) rr_try[k] = prev->rr[k] + x[k];
                if ((rc = geodist(rs_c + ic * 6, rr_try, ec)) <= 0.0) continue;
                if ((rp = geodist(rs_p + ip * 6, prev->rr, ep)) <= 0.0) continue;
                if (satazel(pos, ec, azel) < (opt ? opt->elmin : 15.0 * D2R)) continue;
                dphi = (obs_cur[ic].L[f] - prev->obs[ip].L[f]) * (CLIGHT / m_fq[i]);
                dgeo = (rc - rp) - CLIGHT * (dts_c[ic * 2] - dts_p[ip * 2]);
                abs_res[n_abs++] = fabs(dphi - (dgeo + x[3]));
            }
            if (n_abs >= 4) {
                int p, q;
                for (p = 1; p < n_abs; p++) {
                    double key = abs_res[p];
                    for (q = p - 1; q >= 0 && abs_res[q] > key; q--) abs_res[q + 1] = abs_res[q];
                    abs_res[q + 1] = key;
                }
                mad = 1.4826 * abs_res[n_abs / 2];
            }
        }

        nv = 0;
        for (i = 0; i < n_match; i++) {
            int ic = m_ic[i], ip = m_ip[i], f = m_f[i], s = m_sat[i];
            double rc, rp, ec[3], ep[3], azel[2], dphi, dgeo, sig, rob_sig, sc, rr_try[3];

            if (satexclude(s, var_c[ic], svh_c[ic], opt) ||
                satexclude(s, var_p[ip], svh_p[ip], opt)) continue;
            for (k = 0; k < 3; k++) rr_try[k] = prev->rr[k] + x[k];
            if ((rc = geodist(rs_c + ic * 6, rr_try, ec)) <= 0.0) continue;
            if ((rp = geodist(rs_p + ip * 6, prev->rr, ep)) <= 0.0) continue;
            if (satazel(pos, ec, azel) < (opt ? opt->elmin : 15.0 * D2R)) continue;

            dphi = (obs_cur[ic].L[f] - prev->obs[ip].L[f]) * (CLIGHT / m_fq[i]);
            dgeo = (rc - rp) - CLIGHT * (dts_c[ic * 2] - dts_p[ip * 2]);
            v[nv] = dphi - (dgeo + x[3]);

            sig = 0.006 / MAX(sin(azel[1]), 0.15);
            if (obs_cur[ic].Lstd[f] > 0.0f) {
                sig = MAX(sig, (double)obs_cur[ic].Lstd[f] * (CLIGHT / m_fq[i]) * 1.5);
            }
            if (it == 1 || it == 2) {
                rob_sig = MAX(sig, mad * 0.25);
                sig *= sqrt(1.0 + SQR(v[nv] / rob_sig));
            } else if (it >= 3) {
                rob_sig = MAX(sig, mad * 0.8);
                sc = igg3_var_scale(v[nv] / rob_sig, 2.5, 4.5);
                if (sc <= 0.0) continue;
                sig *= sqrt(sc);
            }
            for (k = 0; k < 3; k++) H[k + nv * 4] = -ec[k];
            H[3 + nv * 4] = 1.0;
            var_m[nv] = SQR(sig);
            nv++;
        }
        if (nv < 4) break;
        {
            double *Hw = mat(4, nv), *vw = mat(nv, 1), dx[4] = {0};
            for (i = 0; i < nv; i++) {
                double w = 1.0 / sqrt(var_m[i]);
                vw[i] = v[i] * w;
                for (k = 0; k < 4; k++) Hw[k + i * 4] = H[k + i * 4] * w;
            }
            if (lsq(Hw, vw, 4, nv, dx, Q) == 0) {
                for (k = 0; k < 4; k++) x[k] += dx[k];
                if (it >= 4 && norm(dx, 3) < 1e-4) {
                    free(Hw); free(vw);
                    break;
                }
            }
            free(Hw); free(vw);
        }
    }

    if (nv >= 4) {
        for (i = 0; i < nv; i++) rms += v[i] * v[i];
        rms = sqrt(rms / nv);
        sol->mode = 1;
        sol->n_used = nv;
        sol->dt = dt;
        for (k = 0; k < 3; k++) sol->dr[k] = x[k];
        sol->dclk = x[3];
        sol->rms = rms;
        for (i = 0; i < 3; i++) for (j = 0; j < 3; j++) {
            sol->cov[i + j * 3] = Q[i + j * 4] * MAX(SQR(rms), SQR(0.005));
        }
    }

    free(rs_c); free(dts_c); free(var_c); free(svh_c);
    free(rs_p); free(dts_p); free(var_p); free(svh_p);
    free(H); free(v); free(var_m);

    if (sol->mode == 0 || sol->rms > 0.25) {
        memset(sol, 0, sizeof(*sol));
        return doppler_delta_pos(obs_cur, n_cur, prev, nav, opt, dt, sol) ? 2 : 0;
    }
    return 1;
}
/* update TDCP previous-epoch observation history ----------------------------*/
extern void tdcp_update_hist(tdcp_hist_t *hist, gtime_t time, const double *rr,
                             const obsd_t *obs, int n)
{
    int i, k = 0;
    if (!hist || !obs || n <= 0 || !rr || norm(rr, 3) <= RE_WGS84 / 2.0) return;
    hist->time = time;
    for (i = 0; i < 3; i++) hist->rr[i] = rr[i];
    for (i = 0; i < n && k < MAXOBS; i++) {
        hist->obs[k++] = obs[i];
    }
    hist->n = k;
}
/* 3-band EWL/WL + TDCP cycle-slip repair (cycles or meters for PPP) --------
* return : number of repaired frequency bands (>= 0)
*-----------------------------------------------------------------------------*/
extern int ewl_wl_repair_sat_m(rtk_t *rtk, int sat, const obsd_t *obs_cur,
                               const obsd_t *obs_prev, int rcv, const nav_t *nav,
                               const tdcp_sol_t *tdcp, const double *rr_prev,
                               int unit_meters)
{
    double rs_c[6], dts_c[2], var_c, rs_p[6], dts_p[2], var_p;
    double ec[3], ep[3], rc, rp, rr_cur[3], drho;
    double freq[NFREQ] = {0}, dN_est[NFREQ] = {0}, dL_obs[NFREQ] = {0};
    int svh_c = 0, svh_p = 0, valid[NFREQ] = {0}, slip_f[NFREQ] = {0};
    int dN_int[NFREQ] = {0}, f, f1, f2, n_valid = 0, n_slipped = 0, n_rep = 0;
    int nf, is_ppp, nr_eff, nf_eff;

    if (!rtk || !obs_cur || !obs_prev || !nav || !tdcp || !rr_prev) return 0;
    if (rcv != 1 || sat <= 0 || sat > MAXSAT) return 0;
    if (tdcp->mode != 1 || tdcp->n_used < 5 || tdcp->rms > 0.03) return 0;
    if (norm(rr_prev, 3) <= RE_WGS84 / 2.0) return 0;

    nf = MIN(rtk->opt.nf, NFREQ);
    if (nf < 2) return 0;

    for (f = 0; f < nf; f++) {
        if (rtk->ssat[sat - 1].slip[f] & LLI_SLIP) slip_f[f] = 1;
        if (slip_f[f]) n_slipped++;
    }
    if (n_slipped == 0) return 0;

    satposs(obs_cur->time, obs_cur, 1, nav, rtk->opt.sateph, rs_c, dts_c, &var_c, &svh_c);
    if (svh_c < 0 || norm(rs_c, 3) < RE_WGS84 / 2.0) {
        if (rtk->opt.hybrid_ppp && rtk->opt.sateph != EPHOPT_BRDC) {
            satposs(obs_cur->time, obs_cur, 1, nav, EPHOPT_BRDC, rs_c, dts_c, &var_c, &svh_c);
        }
    }
    if (svh_c < 0 || norm(rs_c, 3) < RE_WGS84 / 2.0) return 0;

    satposs(obs_prev->time, obs_prev, 1, nav, rtk->opt.sateph, rs_p, dts_p, &var_p, &svh_p);
    if (svh_p < 0 || norm(rs_p, 3) < RE_WGS84 / 2.0) {
        if (rtk->opt.hybrid_ppp && rtk->opt.sateph != EPHOPT_BRDC) {
            satposs(obs_prev->time, obs_prev, 1, nav, EPHOPT_BRDC, rs_p, dts_p, &var_p, &svh_p);
        }
    }
    if (svh_p < 0 || norm(rs_p, 3) < RE_WGS84 / 2.0) return 0;
    if (satexclude(sat, var_c, svh_c, &rtk->opt) ||
        satexclude(sat, var_p, svh_p, &rtk->opt)) return 0;

    for (f = 0; f < 3; f++) rr_cur[f] = rr_prev[f] + tdcp->dr[f];
    if ((rc = geodist(rs_c, rr_cur, ec)) <= 0.0) return 0;
    if ((rp = geodist(rs_p, rr_prev, ep)) <= 0.0) return 0;
    drho = (rc - rp) - CLIGHT * (dts_c[0] - dts_p[0]);

    for (f = 0; f < nf; f++) {
        double fq, dL_pred;
        if (obs_cur->L[f] == 0.0 || obs_prev->L[f] == 0.0) continue;
        if ((obs_cur->LLI[f] & LLI_HALFC) || (obs_prev->LLI[f] & LLI_HALFC)) continue;
        fq = sat2freq(sat, obs_cur->code[f], nav);
        if (fq <= 0.0) continue;
        freq[f] = fq;
        dL_obs[f] = obs_cur->L[f] - obs_prev->L[f];
        dL_pred = (drho + tdcp->dclk) * fq / CLIGHT;
        dN_est[f] = dL_obs[f] - dL_pred;
        valid[f] = 1;
        n_valid++;
    }
    /* Require >= 2 frequency bands for EWL/WL/GF integer consistency */
    if (n_valid < 2) return 0;

    /* Check EWL/WL differences and individual integer residuals */
    for (f1 = 0; f1 < nf; f1++) {
        if (!valid[f1]) continue;
        if (fabs(dN_est[f1] - ROUND(dN_est[f1])) >= 0.22) return 0;
        dN_int[f1] = (int)ROUND(dN_est[f1]);
    }
    for (f1 = 0; f1 < nf; f1++) {
        if (!valid[f1]) continue;
        for (f2 = f1 + 1; f2 < nf; f2++) {
            double lam1, lam2, wl_est, gf_corr;
            if (!valid[f2]) continue;
            wl_est = dN_est[f1] - dN_est[f2];
            if (fabs(wl_est - ROUND(wl_est)) >= 0.25) return 0;
            if ((int)ROUND(wl_est) != (dN_int[f1] - dN_int[f2])) return 0;
            lam1 = CLIGHT / freq[f1];
            lam2 = CLIGHT / freq[f2];
            gf_corr = (dL_obs[f1] - dN_int[f1]) * lam1 -
                      (dL_obs[f2] - dN_int[f2]) * lam2;
            if (fabs(gf_corr) >= 0.035) return 0;
        }
    }

    is_ppp = (rtk->opt.mode >= PMODE_PPP_KINEMA && rtk->opt.mode <= PMODE_PPP_FIXED);
    nf_eff = (rtk->opt.ionoopt == IONOOPT_IFLC) ? 1 : MIN(rtk->opt.nf, NFREQ);
    nr_eff = is_ppp ? (rtk->nx - nf_eff * MAXSAT) : NR(&rtk->opt);
    if (nr_eff < 0) return 0;

    if (unit_meters && rtk->opt.ionoopt == IONOOPT_IFLC) {
        int if1 = -1, if2 = -1;
        int ib = nr_eff + sat - 1;
        if (ib < rtk->nx && rtk->x[ib] != 0.0 &&
            sel_iflc_pair(obs_cur, nav, &rtk->opt, &if1, &if2) &&
            valid[if1] && valid[if2] && (slip_f[if1] || slip_f[if2])) {
            double f_a = freq[if1], f_b = freq[if2];
            double c1 = SQR(f_a) / (SQR(f_a) - SQR(f_b));
            double c2 = -SQR(f_b) / (SQR(f_a) - SQR(f_b));
            rtk->x[ib] += c1 * dN_int[if1] * (CLIGHT / f_a) +
                          c2 * dN_int[if2] * (CLIGHT / f_b);
            for (f = 0; f < nf; f++) {
                if (slip_f[f] && valid[f]) {
                    rtk->ssat[sat - 1].slip[f] &= (uint8_t)(~LLI_SLIP);
                    rtk->ssat[sat - 1].rejc[f] = 0;
                    rtk->ssat[sat - 1].slip_rep_cnt++;
                    n_rep++;
                }
            }
        }
    }
    else {
        for (f = 0; f < nf; f++) {
            int ib = nr_eff + MAXSAT * f + sat - 1;
            if (!slip_f[f] || !valid[f]) continue;
            if (ib < 0 || ib >= rtk->nx || rtk->x[ib] == 0.0) continue;
            rtk->x[ib] += unit_meters ? ((double)dN_int[f] * (CLIGHT / freq[f])) : (double)dN_int[f];
            rtk->ssat[sat - 1].slip[f] &= (uint8_t)(~LLI_SLIP);
            rtk->ssat[sat - 1].rejc[f] = 0;
            rtk->ssat[sat - 1].slip_rep_cnt++;
            n_rep++;
        }
    }
    if (n_rep > 0) {
        trace(3, "ewl_wl_repair: sat=%3d repaired %d bands (tdcp_n=%d rms=%.4f unit_m=%d)\n",
              sat, n_rep, tdcp->n_used, tdcp->rms, unit_meters);
    }
    return n_rep;
}
extern int ewl_wl_repair_sat(rtk_t *rtk, int sat, const obsd_t *obs_cur,
                             const obsd_t *obs_prev, int rcv, const nav_t *nav,
                             const tdcp_sol_t *tdcp, const double *rr_prev)
{
    return ewl_wl_repair_sat_m(rtk, sat, obs_cur, obs_prev, rcv, nav, tdcp, rr_prev, 0);
}
/* one-shot stateless EWL/WL carrier solver for hold validation ---------------
* args   : obsd_t *obs       I  rover (0..nu-1) + base (nu..nu+nr-1)
*          int nu, nr        I  rover / base obs counts
*          nav_t *nav        I  nav data
*          prcopt_t *opt     I  options
*          double *rb        I  base ECEF position (m)
*          double *approx_rr I  linearization rover ECEF position (m)
*          double *pos_out   O  resolved 1-epoch WL ECEF position (m)
*          double *cov_out   O  3x3 position covariance (m^2)
*          int *n_used       O  number of WL DD pairs fixed
* return : 1:fixed EWL/WL check position available, 0:not fixed/insufficient
*-----------------------------------------------------------------------------*/
extern int ewl_wl_oneshot_pos(const obsd_t *obs, int nu, int nr,
                              const nav_t *nav, const prcopt_t *opt,
                              const double *rb, const double *approx_rr,
                              double *pos_out, double *cov_out, int *n_used)
{
    typedef struct {
        int sat, iu, ir, fa, fb;
        double fq_a, fq_b, lam_wl, dd_e[3], v_wl, sig_wl, mw_n;
    } wl_obs_t;
    double *rs, *dts, *var, posu[3], posb[3], *Nmat, *rhs, *Qfull;
    int *svh, n = nu + nr, i, j, k, m, ns = 0, iu[MAXSAT], ir[MAXSAT], sat[MAXSAT];
    int n_wl = 0, n_code = 0, nf = MIN(opt ? opt->nf : NFREQ, NFREQ);
    wl_obs_t *wls;
    int ok = 0;

    if (n_used) *n_used = 0;
    if (!obs || nu < 4 || nr < 4 || !nav || !rb || !approx_rr || !pos_out) return 0;
    if (norm(rb, 3) <= RE_WGS84 / 2.0 || norm(approx_rr, 3) <= RE_WGS84 / 2.0) return 0;
    if (nf < 2) return 0;

    rs = mat(6, n); dts = mat(2, n); var = mat(1, n); svh = imat(n, 1);
    satposs(obs[0].time, obs, n, nav, opt ? opt->sateph : EPHOPT_BRDC, rs, dts, var, svh);
    ecef2pos(approx_rr, posu);
    ecef2pos(rb, posb);

    for (i = 0, j = nu; i < nu && j < n && ns < MAXSAT;) {
        if (obs[i].sat < obs[j].sat) i++;
        else if (obs[i].sat > obs[j].sat) j++;
        else {
            double eu[3], eb[3], azu[2], azb[2];
            if (!satexclude(obs[i].sat, var[i], svh[i], opt) &&
                !satexclude(obs[j].sat, var[j], svh[j], opt) &&
                geodist(rs + i * 6, approx_rr, eu) > 0.0 &&
                geodist(rs + j * 6, rb, eb) > 0.0 &&
                satazel(posu, eu, azu) >= (opt ? opt->elmin : 15.0 * D2R) &&
                satazel(posb, eb, azb) >= (opt ? opt->elmin : 15.0 * D2R)) {
                sat[ns] = obs[i].sat;
                iu[ns] = i;
                ir[ns] = j;
                ns++;
            }
            i++; j++;
        }
    }
    if (ns < 4) {
        free(rs); free(dts); free(var); free(svh);
        return 0;
    }

    wls = (wl_obs_t *)calloc(MAXSAT * 2, sizeof(wl_obs_t));
    if (!wls) {
        free(rs); free(dts); free(var); free(svh);
        return 0;
    }

    /* Form DD EWL/WL observables per constellation using cleanest high-el ref SV */
    for (m = 0; m < 4; m++) {
        static const int sys_list[4] = {SYS_GPS, SYS_GAL, SYS_CMP, SYS_QZS};
        int sys_m = sys_list[m], fa, fb;
        for (fa = 0; fa < nf; fa++) {
            for (fb = fa + 1; fb < nf; fb++) {
                int ref_k = -1;
                double best_el = -1.0;
                double ref_lwl = 0.0, ref_pnl = 0.0, ref_rho = 0.0, ref_e[3] = {0};
                double ref_fq_a = 0.0, ref_fq_b = 0.0;

                for (k = 0; k < ns; k++) {
                    double fq_a, fq_b, eu[3], eb[3], azu[2], azb[2], ru, rb_d;
                    double trp_u, trp_b, lu_a, lb_a, lu_b, lb_b, pu_a, pb_a, pu_b, pb_b;
                    if (satsys(sat[k], NULL) != sys_m) continue;
                    lu_a = obs[iu[k]].L[fa]; lb_a = obs[ir[k]].L[fa];
                    lu_b = obs[iu[k]].L[fb]; lb_b = obs[ir[k]].L[fb];
                    pu_a = obs[iu[k]].P[fa]; pb_a = obs[ir[k]].P[fa];
                    pu_b = obs[iu[k]].P[fb]; pb_b = obs[ir[k]].P[fb];
                    if (lu_a == 0.0 || lb_a == 0.0 || lu_b == 0.0 || lb_b == 0.0 ||
                        pu_a == 0.0 || pb_a == 0.0 || pu_b == 0.0 || pb_b == 0.0) continue;
                    if ((obs[iu[k]].LLI[fa] & LLI_HALFC) || (obs[ir[k]].LLI[fa] & LLI_HALFC) ||
                        (obs[iu[k]].LLI[fb] & LLI_HALFC) || (obs[ir[k]].LLI[fb] & LLI_HALFC)) continue;
                    if ((obs[iu[k]].SNR[fa] > 0.0f && obs[iu[k]].SNR[fa] < 28.0f) ||
                        (obs[iu[k]].SNR[fb] > 0.0f && obs[iu[k]].SNR[fb] < 28.0f)) continue;
                    fq_a = sat2freq(sat[k], obs[iu[k]].code[fa], nav);
                    fq_b = sat2freq(sat[k], obs[iu[k]].code[fb], nav);
                    if (fq_a <= 0.0 || fq_b <= 0.0 || fabs(fq_a - fq_b) < 1e7) continue;

                    ru = geodist(rs + iu[k] * 6, approx_rr, eu);
                    rb_d = geodist(rs + ir[k] * 6, rb, eb);
                    satazel(posu, eu, azu);
                    satazel(posb, eb, azb);
                    trp_u = tropmodel(obs[0].time, posu, azu, REL_HUMI);
                    trp_b = tropmodel(obs[0].time, posb, azb, REL_HUMI);

                    {
                        double sign = (fq_a > fq_b) ? 1.0 : -1.0;
                        double lwl = sign * ((lu_a - lb_a) - (lu_b - lb_b));
                        double pnl = (fq_a * (pu_a - pb_a) + fq_b * (pu_b - pb_b)) / (fq_a + fq_b);
                        double rho = (ru - rb_d) - CLIGHT * (dts[iu[k] * 2] - dts[ir[k] * 2]) +
                                     (trp_u - trp_b);
                        if (ref_k < 0 || azu[1] > best_el) {
                            best_el = azu[1];
                            ref_k = k;
                            ref_lwl = lwl;
                            ref_pnl = pnl;
                            ref_rho = rho;
                            ref_fq_a = fq_a;
                            ref_fq_b = fq_b;
                            for (j = 0; j < 3; j++) ref_e[j] = eu[j];
                        }
                    }
                }
                if (ref_k < 0) continue;

                for (k = 0; k < ns && n_wl < MAXSAT * 2; k++) {
                    double fq_a, fq_b, eu[3], eb[3], azu[2], azb[2], ru, rb_d;
                    double trp_u, trp_b, lu_a, lb_a, lu_b, lb_b, pu_a, pb_a, pu_b, pb_b;
                    double sign, lwl, pnl, rho, lam_wl, dd_lwl, dd_pnl, dd_rho;
                    if (k == ref_k || satsys(sat[k], NULL) != sys_m) continue;
                    lu_a = obs[iu[k]].L[fa]; lb_a = obs[ir[k]].L[fa];
                    lu_b = obs[iu[k]].L[fb]; lb_b = obs[ir[k]].L[fb];
                    pu_a = obs[iu[k]].P[fa]; pb_a = obs[ir[k]].P[fa];
                    pu_b = obs[iu[k]].P[fb]; pb_b = obs[ir[k]].P[fb];
                    if (lu_a == 0.0 || lb_a == 0.0 || lu_b == 0.0 || lb_b == 0.0 ||
                        pu_a == 0.0 || pb_a == 0.0 || pu_b == 0.0 || pb_b == 0.0) continue;
                    if ((obs[iu[k]].LLI[fa] & LLI_HALFC) || (obs[ir[k]].LLI[fa] & LLI_HALFC) ||
                        (obs[iu[k]].LLI[fb] & LLI_HALFC) || (obs[ir[k]].LLI[fb] & LLI_HALFC)) continue;
                    if ((obs[iu[k]].SNR[fa] > 0.0f && obs[iu[k]].SNR[fa] < 28.0f) ||
                        (obs[iu[k]].SNR[fb] > 0.0f && obs[iu[k]].SNR[fb] < 28.0f)) continue;
                    fq_a = sat2freq(sat[k], obs[iu[k]].code[fa], nav);
                    fq_b = sat2freq(sat[k], obs[iu[k]].code[fb], nav);
                    if (fabs(fq_a - ref_fq_a) > 1e5 || fabs(fq_b - ref_fq_b) > 1e5) continue;

                    ru = geodist(rs + iu[k] * 6, approx_rr, eu);
                    rb_d = geodist(rs + ir[k] * 6, rb, eb);
                    satazel(posu, eu, azu);
                    satazel(posb, eb, azb);
                    trp_u = tropmodel(obs[0].time, posu, azu, REL_HUMI);
                    trp_b = tropmodel(obs[0].time, posb, azb, REL_HUMI);

                    sign = (fq_a > fq_b) ? 1.0 : -1.0;
                    lam_wl = CLIGHT / fabs(fq_a - fq_b);
                    lwl = sign * ((lu_a - lb_a) - (lu_b - lb_b));
                    pnl = (fq_a * (pu_a - pb_a) + fq_b * (pu_b - pb_b)) / (fq_a + fq_b);
                    rho = (ru - rb_d) - CLIGHT * (dts[iu[k] * 2] - dts[ir[k] * 2]) +
                          (trp_u - trp_b);

                    dd_lwl = ref_lwl - lwl;
                    dd_pnl = ref_pnl - pnl;
                    dd_rho = ref_rho - rho;

                    wls[n_wl].sat = sat[k];
                    wls[n_wl].iu = iu[k]; wls[n_wl].ir = ir[k];
                    wls[n_wl].fa = fa; wls[n_wl].fb = fb;
                    wls[n_wl].fq_a = fq_a; wls[n_wl].fq_b = fq_b;
                    wls[n_wl].lam_wl = lam_wl;
                    for (j = 0; j < 3; j++) wls[n_wl].dd_e[j] = -ref_e[j] + eu[j];
                    wls[n_wl].v_wl = dd_lwl * lam_wl - dd_rho;
                    wls[n_wl].mw_n = dd_lwl - dd_pnl / lam_wl;
                    wls[n_wl].sig_wl = (lam_wl > 1.2) ? 0.04 / MAX(sin(azu[1]), 0.2)
                                                      : 0.025 / MAX(sin(azu[1]), 0.2);
                    n_wl++;
                }
            }
        }
    }

    if (n_wl >= 4) {
        int dim = 3 + n_wl;
        Nmat = zeros(dim, dim);
        rhs = zeros(dim, 1);
        Qfull = zeros(dim, dim);

        /* Weak position prior (20 m std) + wideband MW/code DD + WL carrier DD */
        for (i = 0; i < 3; i++) Nmat[i + i * dim] = 1.0 / SQR(20.0);

        for (i = 0; i < n_wl; i++) {
            double w_phi = 1.0 / SQR(wls[i].sig_wl);
            double sig_mw = MAX(0.60 / wls[i].lam_wl, 0.35);
            double w_mw = 1.0 / SQR(sig_mw);
            double lam = wls[i].lam_wl;
            int bi = 3 + i;

            /* Carrier WL equation: v_wl = dd_e^T * dx + lam * N_wl */
            for (j = 0; j < 3; j++) {
                for (k = 0; k < 3; k++) {
                    Nmat[j + k * dim] += w_phi * wls[i].dd_e[j] * wls[i].dd_e[k];
                }
                Nmat[j + bi * dim] += w_phi * wls[i].dd_e[j] * lam;
                Nmat[bi + j * dim] += w_phi * lam * wls[i].dd_e[j];
                rhs[j] += w_phi * wls[i].dd_e[j] * wls[i].v_wl;
            }
            Nmat[bi + bi * dim] += w_phi * lam * lam + w_mw;
            rhs[bi] += w_phi * lam * wls[i].v_wl + w_mw * wls[i].mw_n;
            n_code++;
        }

        matcpy(Qfull, Nmat, dim, dim);
        if (!matinv(Qfull, dim)) {
            double *x_flt = mat(dim, 1), *y_wl = mat(n_wl, 1);
            double *Qb = mat(n_wl, n_wl), *Qab = mat(3, n_wl), *Qb_inv = mat(n_wl, n_wl);
            double *b_wl = mat(n_wl, 2), *dy = mat(n_wl, 1), *db = mat(n_wl, 1);
            double *QQ = mat(3, n_wl), s[2] = {0}, bsr = 0.0;

            matmul("NN", dim, 1, dim, Qfull, rhs, x_flt);
            for (i = 0; i < n_wl; i++) {
                y_wl[i] = x_flt[3 + i];
                for (j = 0; j < n_wl; j++) Qb[i + j * n_wl] = Qfull[(3 + i) + (3 + j) * dim];
                for (j = 0; j < 3; j++) Qab[j + i * 3] = Qfull[j + (3 + i) * dim];
            }
            if (!lambda_ex(n_wl, 2, y_wl, Qb, b_wl, s, &bsr) &&
                bsr >= 0.98 && (s[0] <= 0.0 || s[1] / s[0] >= 2.5)) {
                matcpy(Qb_inv, Qb, n_wl, n_wl);
                if (!matinv(Qb_inv, n_wl)) {
                    double dx_fix[3];
                    for (i = 0; i < n_wl; i++) dy[i] = y_wl[i] - b_wl[i];
                    for (i = 0; i < 3; i++) dx_fix[i] = x_flt[i];
                    matmul("NN", n_wl, 1, n_wl, Qb_inv, dy, db);
                    matmulm("NN", 3, 1, n_wl, Qab, db, dx_fix);
                    for (i = 0; i < 3; i++) pos_out[i] = approx_rr[i] + dx_fix[i];
                    if (cov_out) {
                        for (i = 0; i < 3; i++) for (j = 0; j < 3; j++) {
                            cov_out[i + j * 3] = Qfull[i + j * dim];
                        }
                        matmul("NN", 3, n_wl, n_wl, Qab, Qb_inv, QQ);
                        matmulm("NT", 3, 3, n_wl, QQ, Qab, cov_out);
                    }
                    if (n_used) *n_used = n_wl;
                    ok = 1;
                }
            }
            free(x_flt); free(y_wl); free(Qb); free(Qab); free(Qb_inv);
            free(b_wl); free(dy); free(db); free(QQ);
        }
        free(Nmat); free(rhs); free(Qfull);
    }

    free(wls); free(rs); free(dts); free(var); free(svh);
    return ok;
}
static int cmp_double_asc(const void *a, const void *b)
{
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}
/* Phase 5B real-time sky/environment classifier & CMC/SNR NLOS weighting -------*/
extern void env_classify_epoch(env_state_t *env, ssat_t *ssat,
                               const obsd_t *obs, int nu, const double *azel,
                               const nav_t *nav, const prcopt_t *opt)
{
    int i, f, nf = MIN(opt ? opt->nf : NFREQ, NFREQ);
    int n_high = 0, n_high_low_snr = 0, n_sig = 0, n_slip_hc = 0;
    int n_dsnr = 0, n_good_az = 0, n_good_all = 0, n_low_snr = 0, n_tot_sv = 0, n_cmc = 0;
    double sum_dsnr2 = 0.0, sum_cos = 0.0, sum_sin = 0.0, sum_cos_all = 0.0, sum_sin_all = 0.0;
    double cmc_list[MAXOBS * NFREQ];
    double canopy_raw, wall_raw, alpha = 0.25;

    if (!env || !ssat || !obs || nu <= 0) return;

    for (i = 0; i < nu && i < MAXOBS; i++) {
        int sat = obs[i].sat;
        double el = azel ? azel[1 + i * 2] : 0.0;
        double az = azel ? azel[i * 2] : 0.0;
        double max_snr_sv = 0.0, min_snr_sv = 99.0, sum_snr_sv = 0.0;
        int n_band_sv = 0;
        double dcmc_sv[NFREQ] = {0};

        if (sat <= 0 || sat > MAXSAT) continue;
        if (azel && el < (opt ? opt->elmin : 15.0 * D2R)) continue;
        n_tot_sv++;

        for (f = 0; f < nf; f++) {
            double snr = obs[i].SNR[f];
            double fq, cmc, dcmc = 0.0, nlos = 1.0;

            ssat[sat - 1].nlos_var[f] = 1.0f;
            if (obs[i].P[f] == 0.0 && obs[i].L[f] == 0.0) continue;

            n_sig++;
            if ((obs[i].LLI[f] & (LLI_SLIP | LLI_HALFC)) != 0) n_slip_hc++;

            if (snr > 0.0) {
                if (snr > max_snr_sv) max_snr_sv = snr;
                if (snr < min_snr_sv) min_snr_sv = snr;
                sum_snr_sv += snr;
                n_band_sv++;
                if (env->prev_snr[sat - 1][f] > 0.0f) {
                    double ds = snr - env->prev_snr[sat - 1][f];
                    sum_dsnr2 += ds * ds;
                    n_dsnr++;
                }
                env->prev_snr[sat - 1][f] = (float)snr;
            }
            if (obs[i].P[f] != 0.0 && obs[i].L[f] != 0.0 &&
                (fq = sat2freq(sat, obs[i].code[f], nav)) > 0.0) {
                cmc = obs[i].P[f] - (CLIGHT / fq) * obs[i].L[f];
                if (ssat[sat - 1].cmc_pt[f].time != 0 &&
                    fabs(timediff(obs[i].time, ssat[sat - 1].cmc_pt[f])) <= 2.5 &&
                    !(obs[i].LLI[f] & LLI_SLIP)) {
                    dcmc = fabs(cmc - ssat[sat - 1].cmc_prev[f]);
                    dcmc_sv[f] = dcmc;
                    if (n_cmc < MAXOBS * NFREQ) cmc_list[n_cmc++] = dcmc;
                    if (dcmc > 1.5) nlos *= MIN(SQR(dcmc / 1.5), 9.0);
                }
                ssat[sat - 1].cmc_prev[f] = cmc;
                ssat[sat - 1].cmc_pt[f] = obs[i].time;
            }
            if (obs[i].Lstd[f] > 0.025f) {
                nlos *= MIN(SQR((double)obs[i].Lstd[f] / 0.025), 4.0);
            }
            ssat[sat - 1].nlos_var[f] = (float)MIN(nlos, 16.0);
        }

        /* Cross-frequency C/N0 spread NLOS penalty on weaker band */
        if (n_band_sv >= 2 && (max_snr_sv - min_snr_sv) > 6.0) {
            for (f = 0; f < nf; f++) {
                double snr = obs[i].SNR[f];
                if (snr > 0.0 && (max_snr_sv - snr) > 6.0) {
                    double extra = MIN(1.0 + 0.25 * (max_snr_sv - snr - 6.0), 4.0);
                    ssat[sat - 1].nlos_var[f] =
                        (float)MIN((double)ssat[sat - 1].nlos_var[f] * extra, 16.0);
                }
            }
        }
        /* Receiver UBX-NAV-SIG multipath/quality telemetry when available */
        if (nav && nav->nav_sig.time.time > 0 &&
            fabs(timediff(obs[i].time, nav->nav_sig.time)) <= 5.0 &&
            nav->nav_sig.valid[sat - 1]) {
            double ns_scale = 1.0;
            double r_ratio = fabs((double)nav->nav_sig.pr_res[sat - 1]) / 2.5;
            if (r_ratio > 1.0) ns_scale *= MIN(r_ratio * r_ratio, 9.0);
            if (nav->nav_sig.qual[sat - 1] < 5 || !nav->nav_sig.pr_used[sat - 1]) {
                ns_scale *= 3.0;
            }
            if (ns_scale > 1.0) {
                for (f = 0; f < nf; f++) {
                    if (obs[i].P[f] == 0.0 && obs[i].L[f] == 0.0) continue;
                    ssat[sat - 1].nlos_var[f] =
                        (float)MIN((double)ssat[sat - 1].nlos_var[f] * ns_scale, 16.0);
                }
            }
        }

        if (max_snr_sv > 0.0 && n_band_sv > 0) {
            double mean_snr_sv = sum_snr_sv / n_band_sv;
            if (el >= 35.0 * D2R) {
                n_high++;
                if (mean_snr_sv < 40.0 || min_snr_sv < 37.0) n_high_low_snr++;
            }
            if (max_snr_sv >= 38.0) {
                sum_cos_all += cos(az);
                sum_sin_all += sin(az);
                n_good_all++;
                if (el < 65.0 * D2R) {
                    sum_cos += cos(az);
                    sum_sin += sin(az);
                    n_good_az++;
                }
            } else if (max_snr_sv < 34.0) {
                n_low_snr++;
            }
        }
        (void)dcmc_sv;
    }

    env->high_el_low_snr = (n_high >= 2) ? (float)n_high_low_snr / n_high : 0.0f;
    env->snr_fading_rms = (n_dsnr >= 4) ? (float)sqrt(sum_dsnr2 / n_dsnr) : 0.0f;
    env->halfc_slip_rate = (n_sig > 0) ? (float)n_slip_hc / n_sig : 0.0f;
    if (n_good_az >= 3) {
        env->az_asym = (float)(hypot(sum_cos, sum_sin) / n_good_az);
    } else if (n_good_all >= 3) {
        env->az_asym = (float)(hypot(sum_cos_all, sum_sin_all) / n_good_all);
    } else {
        env->az_asym = (n_tot_sv >= 4 ? 0.8f : 0.0f);
    }
    if (n_cmc > 0) {
        qsort(cmc_list, n_cmc, sizeof(double), cmp_double_asc);
        env->cmc_spread = (float)cmc_list[n_cmc / 2];
    } else {
        env->cmc_spread = 0.0f;
    }

    canopy_raw = 0.60 * MIN(env->high_el_low_snr / 0.65, 1.0) +
                 0.25 * MIN(env->snr_fading_rms / 2.5, 1.0) +
                 0.15 * MIN(env->halfc_slip_rate / 0.25, 1.0);

    {
        double asym_term = MAX(0.0, (env->az_asym - 0.35) / 0.55);
        double low_frac = (n_tot_sv > 0) ? (double)n_low_snr / n_tot_sv : 0.0;
        double cmc_term = MIN(env->cmc_spread / 2.5, 1.0);
        wall_raw = 0.60 * MIN(asym_term, 1.0) +
                   0.25 * MIN(low_frac / 0.50, 1.0) +
                   0.15 * cmc_term;
        if (env->az_asym < 0.42f && low_frac < 0.30) wall_raw *= 0.4;
    }

    if (env->canopy_score == 0.0f && env->wall_score == 0.0f) {
        env->canopy_score = (float)canopy_raw;
        env->wall_score = (float)wall_raw;
    } else {
        env->canopy_score = (float)((1.0 - alpha) * env->canopy_score + alpha * canopy_raw);
        env->wall_score = (float)((1.0 - alpha) * env->wall_score + alpha * wall_raw);
    }

    if (env->canopy_score >= 0.45f && env->wall_score >= 0.45f) {
        env->mode = ENV_URBAN_MIXED;
    } else if (env->canopy_score >= 0.45f) {
        env->mode = ENV_CANOPY;
    } else if (env->wall_score >= 0.45f) {
        env->mode = ENV_WALL;
    } else {
        env->mode = ENV_OPENSKY;
    }
}
