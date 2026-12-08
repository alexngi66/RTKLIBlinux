/*------------------------------------------------------------------------------
* rtklib unit test driver : Phase 5 (robust.c, env classifier, slip repair,
*                           hardened subset sep & stateless hold validation)
*-----------------------------------------------------------------------------*/
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../src/rtklib.h"

#define REL_HUMI 0.7
#define NP(opt)     ((opt)->dynamics==0?3:9)
#define NI(opt)     ((opt)->ionoopt!=IONOOPT_EST?0:MAXSAT)
#define NT(opt)     ((opt)->tropopt<TROPOPT_EST?0:((opt)->tropopt<TROPOPT_ESTG?2:6))
#define NL(opt)     ((opt)->glomodear!=GLO_ARMODE_AUTOCAL?0:NFREQGLO)
#define NR(opt)     (NP(opt)+NI(opt)+NT(opt)+NL(opt))
#define IB(s,f,opt) (NR(opt)+MAXSAT*(f)+(s)-1)

/* Build circular Keplerian eph_t placing each satellite in its azimuth sector */
static void build_constellation(gtime_t t0, const double *ref_xyz,
                                const int *sats, int nsat, eph_t *ephs,
                                double *az_out, double *el_out)
{
    double pos[3], rs[6], dts[2], var;
    int svh, k;

    ecef2pos(ref_xyz, pos);
    for (k = 0; k < nsat; k++) {
        double target_az = (k * (360.0 / nsat)) * D2R;
        double best_diff = 1e9, best_az = 0.0, best_el = 0.0;
        eph_t best = {0};
        int io, im;

        for (io = 0; io < 24; io++) {
            for (im = 0; im < 24; im++) {
                eph_t e = {0};
                nav_t tmp = {0};
                double ge[3], azel[2];
                e.sat = sats[k];
                e.toe = timeadd(t0, -10.0);
                e.toc = e.toe;
                e.ttr = e.toe;
                e.A = (satsys(sats[k], NULL) == SYS_GAL) ? 29600000.0 : 26560000.0;
                e.i0 = 56.0 * D2R;
                e.OMG0 = io * 15.0 * D2R;
                e.M0 = im * 15.0 * D2R;
                e.sva = 1;
                e.code = (satsys(sats[k], NULL) == SYS_GAL) ? (1 << 9) : 0;
                tmp.eph = &e;
                tmp.n = 1;
                if (!satpos(t0, t0, sats[k], EPHOPT_BRDC, &tmp, rs, dts, &var, &svh))
                    continue;
                if (geodist(rs, ref_xyz, ge) <= 0.0) continue;
                satazel(pos, ge, azel);
                if (azel[1] < 25.0 * D2R) continue;
                {
                    double diff = fabs(atan2(sin(azel[0] - target_az), cos(azel[0] - target_az)));
                    if (diff < best_diff) {
                        best_diff = diff;
                        best = e;
                        best_az = azel[0];
                        best_el = azel[1];
                    }
                }
            }
        }
        assert(best.sat == sats[k]);
        ephs[k] = best;
        if (az_out) az_out[k] = best_az;
        if (el_out) el_out[k] = best_el;
    }
    (void)pos;
}

static void fill_obs_at_pos(gtime_t t, const double *rr, const int *sats, int nsat,
                            const nav_t *nav, int rcv, obsd_t *obs,
                            const double *amb_l1, const double *amb_l2,
                            const double *amb_l5, const double *snr_arr)
{
    double rs[6], dts[2], var, e[3], r, pos[3], azel[2], trp;
    int svh, k;

    ecef2pos(rr, pos);
    for (k = 0; k < nsat; k++) {
        int sys = satsys(sats[k], NULL);
        double f0 = FREQL1;

        memset(&obs[k], 0, sizeof(obs[k]));
        obs[k].time = t;
        obs[k].sat = (uint8_t)sats[k];
        obs[k].rcv = (uint8_t)rcv;
        if (!satpos(t, t, sats[k], EPHOPT_BRDC, nav, rs, dts, &var, &svh)) assert(0);
        r = geodist(rs, rr, e);
        assert(r > 0.0);
        satazel(pos, e, azel);
        trp = tropmodel(t, pos, azel, REL_HUMI);
        r = r - CLIGHT * dts[0] + trp;

        if (sys == SYS_GAL) {
            obs[k].code[0] = CODE_L1X; obs[k].code[2] = CODE_L5X; obs[k].code[3] = CODE_L6X;
            obs[k].P[0] = r; obs[k].P[2] = r; obs[k].P[3] = r;
            obs[k].L[0] = r * FREQL1 / CLIGHT + (amb_l1 ? amb_l1[k] : 0.0);
            obs[k].L[2] = r * FREQL5 / CLIGHT + (amb_l2 ? amb_l2[k] : 0.0);
            obs[k].L[3] = r * FREQL6 / CLIGHT + (amb_l5 ? amb_l5[k] : 0.0);
        } else {
            obs[k].code[0] = CODE_L1C; obs[k].code[1] = CODE_L2X; obs[k].code[2] = CODE_L5X;
            obs[k].P[0] = r; obs[k].P[1] = r; obs[k].P[2] = r;
            obs[k].L[0] = r * FREQL1 / CLIGHT + (amb_l1 ? amb_l1[k] : 0.0);
            obs[k].L[1] = r * FREQL2 / CLIGHT + (amb_l2 ? amb_l2[k] : 0.0);
            obs[k].L[2] = r * FREQL5 / CLIGHT + (amb_l5 ? amb_l5[k] : 0.0);
        }
        {
            double vs[3];
            int j;
            for (j = 0; j < 3; j++) vs[j] = rs[j + 3];
            obs[k].D[0] = -(dot(vs, e, 3) - CLIGHT * dts[1]) * f0 / CLIGHT;
        }
        for (int j = 0; j < 4; j++) {
            obs[k].SNR[j] = snr_arr ? (float)snr_arr[k] : 45.0f;
            obs[k].Pstd[j] = 0.25f;
            obs[k].Lstd[j] = 0.004f;
        }
    }
}

static void utest_igg3(void)
{
    assert(igg3_weight(1.0, 2.5, 5.0) == 1.0);
    assert(igg3_var_scale(2.5, 2.5, 5.0) == 1.0);
    {
        double w = igg3_weight(3.5, 2.5, 5.0);
        double sc = igg3_var_scale(3.5, 2.5, 5.0);
        assert(w > 0.0 && w < 1.0);
        assert(fabs(sc - 1.0 / w) < 1e-9);
    }
    assert(igg3_weight(5.0, 2.5, 5.0) == 0.0);
    assert(igg3_var_scale(6.0, 2.5, 5.0) == 0.0);
    printf("t_phase5 utest_igg3 : OK\n");
}

static void utest_tdcp_and_slip_repair(void)
{
    gtime_t t0 = epoch2time((double[]){2026, 12, 8, 14, 0, 0});
    gtime_t t1 = timeadd(t0, 1.0);
    double r0[3] = {4294610.0, 640861.0, 4656842.0};
    double dr_true[3] = {0.45, -0.32, 0.18};
    double r1[3] = {r0[0] + dr_true[0], r0[1] + dr_true[1], r0[2] + dr_true[2]};
    int sats[8] = {
        satno(SYS_GPS, 1), satno(SYS_GPS, 5), satno(SYS_GPS, 12), satno(SYS_GPS, 20),
        satno(SYS_GAL, 2), satno(SYS_GAL, 9), satno(SYS_GAL, 19), satno(SYS_GAL, 25)
    };
    eph_t ephs[8];
    nav_t nav = {0};
    obsd_t obs0[8], obs1[8];
    tdcp_hist_t hist = {0};
    tdcp_sol_t sol = {0};
    prcopt_t opt = prcopt_default;
    int k;

    opt.nf = 4;
    build_constellation(t0, r0, sats, 8, ephs, NULL, NULL);
    nav.eph = ephs; nav.n = 8; nav.nmax = 8;

    fill_obs_at_pos(t0, r0, sats, 8, &nav, 1, obs0, NULL, NULL, NULL, NULL);
    fill_obs_at_pos(t1, r1, sats, 8, &nav, 1, obs1, NULL, NULL, NULL, NULL);

    /* Add receiver clock step (+15 m) and 10-cycle undetected slip on sat 0 */
    for (k = 0; k < 8; k++) {
        int sys = satsys(sats[k], NULL);
        obs1[k].L[0] += 15.0 * FREQL1 / CLIGHT;
        if (sys == SYS_GAL) {
            obs1[k].L[2] += 15.0 * FREQL5 / CLIGHT;
            obs1[k].L[3] += 15.0 * FREQL6 / CLIGHT;
        } else {
            obs1[k].L[1] += 15.0 * FREQL2 / CLIGHT;
            obs1[k].L[2] += 15.0 * FREQL5 / CLIGHT;
        }
    }
    obs1[0].L[0] += 10.0;
    obs1[0].L[1] -= 4.0;
    obs1[0].L[2] += 7.0;

    tdcp_update_hist(&hist, t0, r0, obs0, 8);
    assert(tdcp_delta_pos(obs1, 8, &hist, &nav, &opt, &sol) == 1);
    assert(sol.mode == 1 && sol.n_used >= 7);
    assert(fabs(sol.dr[0] - dr_true[0]) < 0.005);
    assert(fabs(sol.dr[1] - dr_true[1]) < 0.005);
    assert(fabs(sol.dr[2] - dr_true[2]) < 0.005);
    assert(fabs(sol.dclk - 15.0) < 0.01);

    /* Test 3-band EWL/WL cycle-slip repair on sat 0 */
    {
        rtk_t rtk;
        rtkinit(&rtk, &opt);
        rtk.x[IB(sats[0], 0, &opt)] = 100.0;
        rtk.x[IB(sats[0], 1, &opt)] = 200.0;
        rtk.x[IB(sats[0], 2, &opt)] = 300.0;
        rtk.ssat[sats[0] - 1].slip[0] = LLI_SLIP;
        rtk.ssat[sats[0] - 1].slip[1] = LLI_SLIP;
        rtk.ssat[sats[0] - 1].slip[2] = LLI_SLIP;

        int nrep = ewl_wl_repair_sat(&rtk, sats[0], &obs1[0], &obs0[0], 1, &nav, &sol, r0);
        assert(nrep == 3);
        assert(fabs(rtk.x[IB(sats[0], 0, &opt)] - 110.0) < 1e-6);
        assert(fabs(rtk.x[IB(sats[0], 1, &opt)] - 196.0) < 1e-6);
        assert(fabs(rtk.x[IB(sats[0], 2, &opt)] - 307.0) < 1e-6);
        assert((rtk.ssat[sats[0] - 1].slip[0] & LLI_SLIP) == 0);
        assert(rtk.ssat[sats[0] - 1].slip_rep_cnt == 3);

        /* Half-cycle parity must NOT be repaired */
        obs1[1].LLI[0] = LLI_HALFC;
        rtk.x[IB(sats[1], 0, &opt)] = 50.0;
        rtk.ssat[sats[1] - 1].slip[0] = LLI_SLIP;
        assert(ewl_wl_repair_sat(&rtk, sats[1], &obs1[1], &obs0[1], 1, &nav, &sol, r0) == 0);
        assert(fabs(rtk.x[IB(sats[1], 0, &opt)] - 50.0) < 1e-6);
        rtkfree(&rtk);
    }

    /* Doppler fallback when phase unavailable */
    for (k = 0; k < 8; k++) obs1[k].L[0] = obs1[k].L[1] = obs1[k].L[2] = obs1[k].L[3] = 0.0;
    assert(tdcp_delta_pos(obs1, 8, &hist, &nav, &opt, &sol) == 2);
    assert(sol.mode == 2 && sol.n_used >= 4);

    printf("t_phase5 utest_tdcp_and_slip_repair : OK\n");
}

static void utest_env_classifier(void)
{
    gtime_t t0 = epoch2time((double[]){2026, 12, 8, 14, 0, 0});
    double r0[3] = {4294610.0, 640861.0, 4656842.0};
    int sats[8] = {
        satno(SYS_GPS, 1), satno(SYS_GPS, 5), satno(SYS_GPS, 12), satno(SYS_GPS, 20),
        satno(SYS_GAL, 2), satno(SYS_GAL, 9), satno(SYS_GAL, 19), satno(SYS_GAL, 25)
    };
    eph_t ephs[8];
    nav_t nav = {0};
    obsd_t obs[8];
    double az[8], el[8], azel[16];
    prcopt_t opt = prcopt_default;
    int k;

    opt.nf = 4;
    build_constellation(t0, r0, sats, 8, ephs, az, el);
    nav.eph = ephs; nav.n = 8; nav.nmax = 8;

    /* 1. Open sky */
    {
        env_state_t env = {0};
        ssat_t ssat[MAXSAT] = {{0}};
        fill_obs_at_pos(t0, r0, sats, 8, &nav, 1, obs, NULL, NULL, NULL, NULL);
        for (k = 0; k < 8; k++) { azel[k * 2] = az[k]; azel[1 + k * 2] = el[k]; }
        env_classify_epoch(&env, ssat, obs, 8, azel, &nav, &opt);
        assert(env.mode == ENV_OPENSKY);
    }

    /* 2. Canopy: high-elevation SVs attenuated <38 dB-Hz + dSNR fading + HALFC */
    {
        env_state_t env = {0};
        ssat_t ssat[MAXSAT] = {{0}};
        double snrs1[8] = {33, 34, 31, 35, 32, 34, 30, 33};
        double snrs2[8] = {28, 39, 26, 40, 27, 38, 25, 39};
        for (k = 0; k < 8; k++) { azel[k * 2] = az[k]; azel[1 + k * 2] = 55.0 * D2R; }
        fill_obs_at_pos(t0, r0, sats, 8, &nav, 1, obs, NULL, NULL, NULL, snrs1);
        env_classify_epoch(&env, ssat, obs, 8, azel, &nav, &opt);
        fill_obs_at_pos(timeadd(t0, 1.0), r0, sats, 8, &nav, 1, obs, NULL, NULL, NULL, snrs2);
        obs[0].LLI[0] = obs[2].LLI[0] = obs[4].LLI[0] = LLI_HALFC;
        env_classify_epoch(&env, ssat, obs, 8, azel, &nav, &opt);
        assert(env.canopy_score >= 0.45f);
        assert(env.mode == ENV_CANOPY || env.mode == ENV_URBAN_MIXED);
    }

    /* 3. Wall asymmetry: clean high-SNR clustered in one azimuth sector + dCMC NLOS */
    {
        env_state_t env = {0};
        ssat_t ssat[MAXSAT] = {{0}};
        double snrs[8] = {47, 46, 48, 45, 27, 28, 26, 29};
        for (k = 0; k < 4; k++) { azel[k * 2] = (190.0 + k * 15.0) * D2R; azel[1 + k * 2] = 40.0 * D2R; }
        for (k = 4; k < 8; k++) { azel[k * 2] = (10.0 + (k - 4) * 15.0) * D2R; azel[1 + k * 2] = 25.0 * D2R; }
        fill_obs_at_pos(t0, r0, sats, 8, &nav, 1, obs, NULL, NULL, NULL, snrs);
        env_classify_epoch(&env, ssat, obs, 8, azel, &nav, &opt);
        fill_obs_at_pos(timeadd(t0, 1.0), r0, sats, 8, &nav, 1, obs, NULL, NULL, NULL, snrs);
        obs[4].P[0] += 4.5; /* specular NLOS code jump */
        env_classify_epoch(&env, ssat, obs, 8, azel, &nav, &opt);
        assert(env.az_asym > 0.7f);
        assert(env.wall_score >= 0.45f);
        assert(ssat[sats[4] - 1].nlos_var[0] > 4.0f);
        assert(env.mode == ENV_WALL);
    }

    printf("t_phase5 utest_env_classifier : OK\n");
}

static void utest_oneshot_ewl_and_hold_guard(void)
{
    gtime_t t0 = epoch2time((double[]){2026, 12, 8, 14, 0, 0});
    double rb[3] = {4294610.0, 640861.0, 4656842.0};
    double rr_true[3] = {4294611.0, 640860.5, 4656842.5};
    double rr_bad[3]  = {4294612.8, 640862.5, 4656844.0}; /* ~3.1 m wrong hold */
    int sats[10] = {
        satno(SYS_GPS, 1), satno(SYS_GPS, 5), satno(SYS_GPS, 12), satno(SYS_GPS, 20), satno(SYS_GPS, 25),
        satno(SYS_GAL, 2), satno(SYS_GAL, 9), satno(SYS_GAL, 19), satno(SYS_GAL, 25), satno(SYS_GAL, 30)
    };
    eph_t ephs[10];
    nav_t nav = {0};
    obsd_t obs[20];
    double amb1[10] = {12, -5, 8, 3, -11, 4, -7, 9, 2, -6};
    double amb2[10] = {3, 7, -2, 10, 1, -4, 6, -8, 12, 5};
    double amb5[10] = {-9, 2, 14, -3, 6, 11, -1, 4, -7, 8};
    prcopt_t opt = prcopt_default;
    double pos_wl[3] = {0}, cov_wl[9] = {0};
    int n_wl = 0;

    opt.nf = 4;
    opt.mode = PMODE_KINEMA;
    opt.modear = ARMODE_FIXHOLD;
    opt.minfix = 1;
    opt.dynamics = 0;
    opt.elmin = 15.0 * D2R;
    opt.thresar[1] = 10.0;
    for (int k = 0; k < NFREQ; k++) opt.eratio[k] = 100.0;
    for (int k = 0; k < 3; k++) opt.rb[k] = rb[k];

    build_constellation(t0, rb, sats, 10, ephs, NULL, NULL);
    nav.eph = ephs; nav.n = 10; nav.nmax = 10;

    /* Build dual-receiver observations (rover=obs[0..9], base=obs[10..19]) */
    fill_obs_at_pos(t0, rr_true, sats, 10, &nav, 1, obs, amb1, amb2, amb5, NULL);
    fill_obs_at_pos(t0, rb, sats, 10, &nav, 2, obs + 10, NULL, NULL, NULL, NULL);

    /* 1-shot stateless EWL/WL solver recovers true rr within a few cm even from rr_bad */
    assert(ewl_wl_oneshot_pos(obs, 10, 10, &nav, &opt, rb, rr_bad, pos_wl, cov_wl, &n_wl) == 1);
    assert(n_wl >= 8);
    {
        double err[3] = {pos_wl[0] - rr_true[0], pos_wl[1] - rr_true[1], pos_wl[2] - rr_true[2]};
        assert(norm(err, 3) < 0.05);
    }

    /* End-to-end rtkpos false-hold flush test */
    {
        rtk_t rtk;
        obsd_t obs_p[10];
        int k, j;
        rtkinit(&rtk, &opt);
        for (k = 0; k < 3; k++) rtk.rb[k] = rb[k];

        /* Epoch 0: carrier falsely fixes & holds at rr_bad while code points to rr_true */
        fill_obs_at_pos(t0, rr_true, sats, 10, &nav, 1, obs_p, amb1, amb2, amb5, NULL);
        fill_obs_at_pos(t0, rr_bad,  sats, 10, &nav, 1, obs,   amb1, amb2, amb5, NULL);
        for (k = 0; k < 10; k++) {
            for (j = 0; j < NFREQ; j++) obs[k].P[j] = obs_p[k].P[j];
        }
        assert(rtkpos(&rtk, obs, 20, &nav));
        if (!(rtk.sol.stat == SOLQ_FIX && rtk.holdamb == 1)) {
            fprintf(stderr, "Epoch0 fail: stat=%d hold=%d nfix=%d ratio=%.2f P0=%.4f err=%s\n",
                    rtk.sol.stat, rtk.holdamb, rtk.nfix, rtk.sol.ratio,
                    rtk.P[0], rtk.errbuf);
        }
        assert(rtk.sol.stat == SOLQ_FIX && rtk.holdamb == 1);

        /* Epoch 1: stateless validator detects held false fix vs code DGNSS and flushes */
        fill_obs_at_pos(timeadd(t0, 1.0), rr_true, sats, 10, &nav, 1, obs_p, amb1, amb2, amb5, NULL);
        fill_obs_at_pos(timeadd(t0, 1.0), rr_bad,  sats, 10, &nav, 1, obs,   amb1, amb2, amb5, NULL);
        for (k = 0; k < 10; k++) {
            for (j = 0; j < NFREQ; j++) obs[k].P[j] = obs_p[k].P[j];
        }
        fill_obs_at_pos(timeadd(t0, 1.0), rb, sats, 10, &nav, 2, obs + 10, NULL, NULL, NULL, NULL);
        rtkpos(&rtk, obs, 20, &nav);

        if (!(rtk.hold_val_flags != 0 && rtk.holdamb == 0)) {
            double e_true[3], e_bad[3];
            for (k = 0; k < 3; k++) {
                e_true[k] = rtk.xa[k] - rr_true[k];
                e_bad[k]  = rtk.xa[k] - rr_bad[k];
            }
            fprintf(stderr, "Epoch1 fail: stat=%d hold=%d flags=0x%x |xa-true|=%.3f |xa-bad|=%.3f err=%s\n",
                    rtk.sol.stat, rtk.holdamb, rtk.hold_val_flags,
                    norm(e_true, 3), norm(e_bad, 3), rtk.errbuf);
        }
        assert(rtk.hold_val_flags != 0 && rtk.holdamb == 0);
        rtkfree(&rtk);
    }

    printf("t_phase5 utest_oneshot_ewl_and_hold_guard : OK\n");
}

int main(void)
{
    utest_igg3();
    utest_tdcp_and_slip_repair();
    utest_env_classifier();
    utest_oneshot_ewl_and_hold_guard();
    return 0;
}
