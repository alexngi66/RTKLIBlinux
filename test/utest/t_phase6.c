/*------------------------------------------------------------------------------
* rtklib unit test driver : Phase 6 (SSR physics coasting, RTK<->SSR datum
*                           bridging, hybrid HAS-PPP + GLIDE, long-baseline AR)
*-----------------------------------------------------------------------------*/
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../src/rtklib.h"

#define SQR(x)      ((x)*(x))
#define REL_HUMI 0.7
#define NP(opt)     ((opt)->dynamics==0?3:9)
#define NI(opt)     ((opt)->ionoopt!=IONOOPT_EST?0:MAXSAT)
#define NT(opt)     ((opt)->tropopt<TROPOPT_EST?0:((opt)->tropopt<TROPOPT_ESTG?2:6))
#define NL(opt)     ((opt)->glomodear!=GLO_ARMODE_AUTOCAL?0:NFREQGLO)
#define NR(opt)     (NP(opt)+NI(opt)+NT(opt)+NL(opt))
#define IB(s,f,opt) (NR(opt)+MAXSAT*(f)+(s)-1)

static void build_constellation(gtime_t t0, const double *ref_xyz,
                                const int *sats, int nsat, eph_t *ephs)
{
    double pos[3], rs[6], dts[2], var;
    int svh, k;

    ecef2pos(ref_xyz, pos);
    for (k = 0; k < nsat; k++) {
        double target_az = (k * (360.0 / nsat)) * D2R;
        double best_diff = 1e9;
        eph_t best = {0};
        int io, im, sys = satsys(sats[k], NULL);

        for (io = 0; io < 24; io++) {
            for (im = 0; im < 24; im++) {
                eph_t e = {0};
                nav_t tmp = {0};
                double ge[3], azel[2];
                e.sat = sats[k];
                e.iode = 1;
                e.iodc = 1;
                e.toe = timeadd(t0, -10.0);
                e.toc = e.toe;
                e.ttr = e.toe;
                e.A = (sys == SYS_GAL) ? 29600000.0 :
                      (sys == SYS_CMP) ? 27906000.0 : 26560000.0;
                e.i0 = 56.0 * D2R;
                e.OMG0 = io * 15.0 * D2R;
                e.M0 = im * 15.0 * D2R;
                e.sva = 1;
                e.f0 = 1.0e-4;
                e.code = (sys == SYS_GAL) ? (1 << 9) : 0;
                tmp.eph = &e;
                tmp.n = 1;
                if (!satpos(t0, t0, sats[k], EPHOPT_BRDC, &tmp, rs, dts, &var, &svh))
                    continue;
                if (geodist(rs, ref_xyz, ge) <= 0.0) continue;
                satazel(pos, ge, azel);
                if (azel[1] < 25.0 * D2R) continue;
                {
                    double diff = fabs(atan2(sin(azel[0] - target_az),
                                             cos(azel[0] - target_az)));
                    if (diff < best_diff) {
                        best_diff = diff;
                        best = e;
                    }
                }
            }
        }
        assert(best.sat == sats[k]);
        ephs[k] = best;
    }
}

static void fill_obs(gtime_t t, const double *rr, const int *sats, int nsat,
                     const nav_t *nav, int ephopt, int rcv, obsd_t *obs,
                     const double *amb0, const double *amb1, const double *amb2,
                     const double *iono_m)
{
    double rs[6], dts[2], var, e[3], r, pos[3], azel[2], trp;
    int svh, k;

    ecef2pos(rr, pos);
    for (k = 0; k < nsat; k++) {
        int sys = satsys(sats[k], NULL), j;
        double f0, f1, f2, ion_v = iono_m ? iono_m[k] : 0.0;

        memset(&obs[k], 0, sizeof(obs[k]));
        obs[k].time = t;
        obs[k].sat = (uint8_t)sats[k];
        obs[k].rcv = (uint8_t)rcv;
        double r_tx = 22000000.0;
        int it;
        for (it = 0; it < 2; it++) {
            gtime_t t_tx = timeadd(t, -r_tx / CLIGHT);
            if (!satpos(t_tx, t, sats[k], ephopt, nav, rs, dts, &var, &svh)) {
                if (!satpos(t_tx, t, sats[k], EPHOPT_BRDC, nav, rs, dts, &var, &svh))
                    assert(0);
            }
            r_tx = geodist(rs, rr, e);
            assert(r_tx > 0.0);
        }
        r = r_tx;
        satazel(pos, e, azel);
        {
            const double zazel[] = {0.0, PI / 2.0};
            double zhd = tropmodel(t, pos, zazel, 0.0);
            trp = tropmapf(t, pos, azel, NULL) * zhd;
        }
        r = r - CLIGHT * dts[0] + trp;

        if (sys == SYS_GAL) {
            obs[k].code[0] = CODE_L1X;
            obs[k].code[1] = CODE_L7X;
            obs[k].code[2] = CODE_L5X;
        } else if (sys == SYS_CMP) {
            obs[k].code[0] = CODE_L2I;
            obs[k].code[1] = CODE_L7I;
            obs[k].code[2] = CODE_L6I;
        } else {
            obs[k].code[0] = CODE_L1C;
            obs[k].code[1] = CODE_L2X;
            obs[k].code[2] = CODE_L5X;
        }
        f0 = sat2freq(sats[k], obs[k].code[0], nav);
        f1 = sat2freq(sats[k], obs[k].code[1], nav);
        f2 = sat2freq(sats[k], obs[k].code[2], nav);
        assert(f0 > 0.0 && f1 > 0.0 && f2 > 0.0);

        obs[k].P[0] = r + ion_v * SQR(FREQL1 / f0);
        obs[k].P[1] = r + ion_v * SQR(FREQL1 / f1);
        obs[k].P[2] = r + ion_v * SQR(FREQL1 / f2);
        obs[k].L[0] = (r - ion_v * SQR(FREQL1 / f0)) * f0 / CLIGHT + (amb0 ? amb0[k] : 0.0);
        obs[k].L[1] = (r - ion_v * SQR(FREQL1 / f1)) * f1 / CLIGHT + (amb1 ? amb1[k] : 0.0);
        obs[k].L[2] = (r - ion_v * SQR(FREQL1 / f2)) * f2 / CLIGHT + (amb2 ? amb2[k] : 0.0);
        obs[k].D[0] = -(dot(rs + 3, e, 3) - CLIGHT * dts[1]) * f0 / CLIGHT;
        for (j = 0; j < 3; j++) {
            obs[k].SNR[j] = 45.0f;
            obs[k].Pstd[j] = 0.25f;
            obs[k].Lstd[j] = 0.004f;
        }
    }
}

static void add_ssr_all(nav_t *nav, gtime_t t0, const int *sats, int nsat,
                        int skip_bds, const double *shift_xyz)
{
    int k, c;
    for (k = 0; k < nsat; k++) {
        int s = sats[k];
        int sys = satsys(s, NULL);
        ssr_t *ssr = &nav->ssr[s - 1];
        memset(ssr, 0, sizeof(*ssr));
        if (skip_bds && sys == SYS_CMP) continue;
        ssr->t0[0] = t0;
        ssr->t0[1] = t0;
        ssr->t0[2] = t0;
        ssr->t0[4] = t0;
        ssr->udi[0] = 30.0;
        ssr->udi[1] = 10.0;
        ssr->iode = 1;
        ssr->iod[0] = ssr->iod[1] = ssr->iod[2] = 1;
        ssr->ura = 2; /* small URA index */
        if (shift_xyz) {
            /* Force deterministic ECEF frame shift in satellite position by deph:
             * Note in satpos_ssr, dpos is radial/along/cross so instead we zero
             * deph and test datum_dr via rb shifted vs true rover, OR set small dclk */
            (void)shift_xyz;
        }
        for (c = 0; c < MAXCODE; c++) ssr->cbias[c] = 0.0f;
        ssr->update = 1;
    }
}

/* 1. SSR physics coasting & clock class variance separation -----------------*/
static void utest_ssr_physics_coast(void)
{
    double ep[6] = {2026, 12, 3, 12, 0, 0};
    gtime_t t0 = epoch2time(ep);
    nav_t nav = {0};
    eph_t eph_gal = {0};
    geph_t geph_glo = {0};
    int sat_gal = satno(SYS_GAL, 5);   /* FOC PHM */
    int sat_glo = satno(SYS_GLO, 5);   /* GLO-M Cs */
    double rs_g[6], dts_g[2], var_g, rs_r[6], dts_r[2], var_r;
    double dts5[2], dts60[2], dts180[2];
    int svh_g, svh_r, en = 0;
    double max_age = 0.0;

    eph_gal.sat = sat_gal;
    eph_gal.iode = 1;
    eph_gal.iodc = 1;
    eph_gal.toe = t0;
    eph_gal.toc = t0;
    eph_gal.ttr = t0;
    eph_gal.A = 29600000.0;
    eph_gal.i0 = 56.0 * D2R;
    eph_gal.sva = 1;
    eph_gal.code = (1 << 9);

    geph_glo.sat = sat_glo;
    geph_glo.iode = 1;
    geph_glo.toe = t0;
    geph_glo.tof = t0;
    geph_glo.pos[0] = 25500000.0;
    geph_glo.vel[1] = 3950.0;
    geph_glo.sva = 2;

    nav.eph = &eph_gal; nav.n = 1; nav.nmax = 1;
    nav.geph = &geph_glo; nav.ng = 1; nav.ngmax = 1;
    nav.ssr[sat_gal - 1].t0[0] = nav.ssr[sat_gal - 1].t0[1] = nav.ssr[sat_gal - 1].t0[2] = t0;
    nav.ssr[sat_gal - 1].iode = 1;
    nav.ssr[sat_gal - 1].hrclk = 3.0;
    nav.ssr[sat_gal - 1].dclk[0] = 0.5;
    nav.ssr[sat_gal - 1].dclk[1] = 1e-4;
    nav.ssr[sat_gal - 1].deph[0] = 0.2;
    nav.ssr[sat_gal - 1].ddeph[0] = 1e-4;
    nav.ssr[sat_gal - 1].ura = 2;
    nav.ssr[sat_gal - 1].update = 1;

    nav.ssr[sat_glo - 1].t0[0] = nav.ssr[sat_glo - 1].t0[1] = nav.ssr[sat_glo - 1].t0[2] = t0;
    nav.ssr[sat_glo - 1].iode = 1;
    nav.ssr[sat_glo - 1].dclk[0] = 0.5;
    nav.ssr[sat_glo - 1].ura = 2;
    nav.ssr[sat_glo - 1].update = 1;

    satpos_ssr_set_coast(0, 600.0);
    satpos_ssr_get_coast(&en, &max_age);
    assert(en == 0 && fabs(max_age - 600.0) < 1e-9);
    assert(!satpos(timeadd(t0, 120.0), timeadd(t0, 120.0), sat_gal,
                   EPHOPT_SSRCOM, &nav, rs_g, dts_g, &var_g, &svh_g));

    satpos_ssr_set_coast(1, 600.0);
    assert(satpos(timeadd(t0, 5.0), timeadd(t0, 5.0), sat_gal,
                  EPHOPT_SSRCOM, &nav, rs_g, dts5, &var_g, &svh_g) && svh_g >= 0);
    assert(satpos(timeadd(t0, 60.0), timeadd(t0, 60.0), sat_gal,
                  EPHOPT_SSRCOM, &nav, rs_g, dts60, &var_g, &svh_g) && svh_g >= 0);
    assert(satpos(timeadd(t0, 180.0), timeadd(t0, 180.0), sat_gal,
                  EPHOPT_SSRCOM, &nav, rs_g, dts180, &var_g, &svh_g) && svh_g >= 0);
    assert(dts5[0] > dts60[0] && dts60[0] > dts180[0]);

    assert(satpos(timeadd(t0, 300.0), timeadd(t0, 300.0), sat_gal,
                  EPHOPT_SSRCOM, &nav, rs_g, dts_g, &var_g, &svh_g) && svh_g >= 0);
    assert(satpos(timeadd(t0, 300.0), timeadd(t0, 300.0), sat_glo,
                  EPHOPT_SSRCOM, &nav, rs_r, dts_r, &var_r, &svh_r) && svh_r >= 0);
    assert(var_g < var_r);

    assert(!satpos(timeadd(t0, 650.0), timeadd(t0, 650.0), sat_gal,
                   EPHOPT_SSRCOM, &nav, rs_g, dts_g, &var_g, &svh_g));
    printf("utest_ssr_physics_coast: OK (var_gal_300s=%.4f < var_glo_300s=%.4f)\n",
           var_g, var_r);
}

/* 2. RTK <-> HAS-PPP datum bridging across base outage ----------------------*/
static void utest_datum_bridge_slew(void)
{
    double ep[6] = {2026, 12, 3, 12, 0, 0};
    gtime_t t0 = epoch2time(ep);
    double pos[3] = {47.1946 * D2R, 8.4873 * D2R, 476.0};
    double rr_ssr_true[3], dr_datum[3] = {0.45, -0.52, 0.58};
    double rb_etrf[3], rr_rtk_true[3], prev_rr[3] = {0};
    int sats[10];
    eph_t ephs[10];
    nav_t nav = {0};
    prcopt_t opt = prcopt_default;
    rtk_t rtk;
    int i, epk;
    double step_out = 0.0, step_back = 0.0;

    pos2ecef(pos, rr_ssr_true);
    for (i = 0; i < 3; i++) {
        rb_etrf[i] = rr_ssr_true[i] + dr_datum[i] + ((i == 0) ? 120.0 : 0.0);
        rr_rtk_true[i] = rr_ssr_true[i] + dr_datum[i];
    }
    for (i = 0; i < 6; i++) sats[i] = satno(SYS_GPS, i + 1);
    for (i = 0; i < 4; i++) sats[6 + i] = satno(SYS_GAL, i + 1);

    build_constellation(t0, rr_ssr_true, sats, 10, ephs);
    nav.eph = ephs; nav.n = 10; nav.nmax = 10;

    opt.mode = PMODE_KINEMA;
    opt.navsys = SYS_GPS | SYS_GAL;
    opt.nf = 2;
    opt.sateph = EPHOPT_SSRAPC;
    opt.ionoopt = IONOOPT_OFF;
    opt.tropopt = TROPOPT_SAAS;
    opt.modear = ARMODE_CONT;
    opt.glomodear = GLO_ARMODE_OFF;
    opt.elmin = 10.0 * D2R;
    opt.datum_bridge = 1;
    opt.ssr_coast = 1;
    opt.ssr_coast_max = 600.0;
    opt.hybrid_ppp = 1;
    opt.robust = 1;
    opt.dynamics = 1;
    opt.eratio[0] = opt.eratio[1] = 100.0;
    for (i = 0; i < 3; i++) opt.rb[i] = rb_etrf[i];
    for (i = 0; i < 3; i++) opt.ru[i] = rr_rtk_true[i];

    rtkinit(&rtk, &opt);
    for (epk = 0; epk < 45; epk++) {
        gtime_t t = timeadd(t0, (double)epk);
        obsd_t all_obs[20];
        int nr = (epk >= 18 && epk < 30) ? 0 : 10;
        double amb[10];

        add_ssr_all(&nav, t, sats, 10, 0, NULL);
        for (i = 0; i < 10; i++) amb[i] = 100.0 + i * 3.0;
        /* Rover physically tracked near rr_ssr_true while base coords have dr_datum
         * shift -> true RTK coordinate in base datum is rr_rtk_true */
        fill_obs(t, rr_ssr_true, sats, 10, &nav, EPHOPT_SSRAPC, 1, all_obs, amb, amb, amb, NULL);
        if (nr > 0) {
            double rb_phys[3] = {rr_ssr_true[0] + 120.0, rr_ssr_true[1], rr_ssr_true[2]};
            fill_obs(t, rb_phys, sats, 10, &nav, EPHOPT_SSRAPC, 2, all_obs + 10, amb, amb, amb, NULL);
        }
        assert(rtkpos(&rtk, all_obs, 10 + nr, &nav));
        if (epk == 17) {
            for (i = 0; i < 3; i++) prev_rr[i] = rtk.sol.rr[i];
            assert(rtk.datum_valid);
        }
        if (epk == 18) {
            double d[3];
            assert(rtk.sol.stat == SOLQ_PPP);
            for (i = 0; i < 3; i++) d[i] = rtk.sol.rr[i] - prev_rr[i];
            step_out = norm(d, 3);
            for (i = 0; i < 3; i++) prev_rr[i] = rtk.sol.rr[i];
        }
        if (epk == 29) {
            for (i = 0; i < 3; i++) prev_rr[i] = rtk.sol.rr[i];
        }
        if (epk == 30) {
            double d[3];
            for (i = 0; i < 3; i++) d[i] = rtk.sol.rr[i] - prev_rr[i];
            step_back = norm(d, 3);
        }
    }
    assert(step_out < 0.25 && step_back < 0.25);
    rtkfree(&rtk);
    printf("utest_datum_bridge_slew: OK (step_out=%.4fm step_back=%.4fm)\n",
           step_out, step_back);
}

/* 3. Hybrid 4-sys HAS-PPP + TDCP slip repair + GLIDE IODE absorption --------*/
static void utest_hybrid_ppp_slip_and_glide(void)
{
    double ep[6] = {2026, 12, 3, 12, 0, 0};
    gtime_t t0 = epoch2time(ep);
    double pos[3] = {47.1946 * D2R, 8.4873 * D2R, 476.0};
    double rr_true[3], prev_rr[3] = {0};
    int sats[12];
    eph_t ephs[24];
    nav_t nav = {0};
    prcopt_t opt = prcopt_default;
    rtk_t rtk;
    obsd_t obs[12];
    double iono[12];
    double amb0[12], amb1[12], amb2[12];
    int i, epk;

    pos2ecef(pos, rr_true);
    for (i = 0; i < 5; i++) sats[i] = satno(SYS_GPS, i + 1);
    for (i = 0; i < 4; i++) sats[5 + i] = satno(SYS_GAL, i + 1);
    for (i = 0; i < 3; i++) sats[9 + i] = satno(SYS_CMP, i + 19);

    build_constellation(t0, rr_true, sats, 12, ephs);
    nav.eph = ephs; nav.n = 12; nav.nmax = 24;
    nav_t nav_phys = nav;
    eph_t ephs_phys[12];
    memcpy(ephs_phys, ephs, sizeof(ephs_phys));
    nav_phys.eph = ephs_phys; nav_phys.n = 12; nav_phys.nmax = 12;
    for (i = 0; i < 12; i++) {
        iono[i] = 0.4 + 0.02 * i;
        amb0[i] = 50.0 + i;
        amb1[i] = 70.0 + i;
        amb2[i] = 90.0 + i;
    }

    opt.mode = PMODE_PPP_KINEMA;
    opt.navsys = SYS_GPS | SYS_GAL | SYS_CMP;
    opt.nf = 3;
    opt.sateph = EPHOPT_SSRAPC;
    opt.ionoopt = IONOOPT_EST;
    opt.tropopt = TROPOPT_EST;
    opt.elmin = 10.0 * D2R;
    opt.hybrid_ppp = 1;
    opt.ssr_coast = 1;
    opt.ssr_coast_max = 600.0;
    opt.robust = 1;
    opt.dynamics = 0;

    /* Verify pntpos with HAS cbias + BDS BRDC fallback */
    add_ssr_all(&nav, t0, sats, 12, 1, NULL);
    fill_obs(t0, rr_true, sats, 12, &nav, EPHOPT_SSRAPC, 1, obs, amb0, amb1, amb2, iono);
    {
        sol_t sol = {0};
        ssat_t ssat[MAXSAT];
        char msg[128] = {0};
        memset(ssat, 0, sizeof(ssat));
        assert(pntpos(obs, 12, &nav, &opt, &sol, NULL, ssat, msg));
        assert(sol.ns >= 10);
    }

    /* GLIDE BRDC PPP + TDCP slip repair + IODE step absorption */
    opt.sateph = EPHOPT_BRDC;
    opt.glide_mode = 1;
    opt.hybrid_ppp = 1;
    rtkinit(&rtk, &opt);

    for (epk = 0; epk < 12; epk++) {
        gtime_t t = timeadd(t0, (double)epk);
        if (epk == 8) {
            /* Inject cycle slip on G01 across all 3 bands */
            amb0[0] += 3.0; amb1[0] += 2.0; amb2[0] += 1.0;
        }
        if (epk == 9) {
            /* Append IODE=2 ephemeris on sat 0 with +4 ns (+1.2 m) broadcast model step */
            eph_t e2 = ephs[0];
            e2.iode = 2; e2.iodc = 2;
            e2.f0 += 4.0e-9;
            ephs[12] = e2;
            nav.n = 13;
        }
        fill_obs(t, rr_true, sats, 12, &nav_phys, EPHOPT_BRDC, 1, obs, amb0, amb1, amb2, iono);
        if (epk == 8) {
            obs[0].LLI[0] |= LLI_SLIP;
            obs[0].LLI[1] |= LLI_SLIP;
            obs[0].LLI[2] |= LLI_SLIP;
        }
        assert(rtkpos(&rtk, obs, 12, &nav));
        if (epk == 8) {
            for (i = 0; i < 3; i++) prev_rr[i] = rtk.sol.rr[i];
        }
        if (epk == 9) {
            double d[3];
            for (i = 0; i < 3; i++) d[i] = rtk.sol.rr[i] - prev_rr[i];
            if (norm(d, 3) >= 0.15) {
                fprintf(stderr, "DBG epk=9: step=%.4f stat=%d ns=%d slip_rep=%u iode_prev=%d\n",
                        norm(d, 3), rtk.sol.stat, rtk.sol.ns,
                        rtk.ssat[sats[0] - 1].slip_rep_cnt,
                        rtk.ppp_iode_prev[sats[0] - 1]);
            }
            assert(norm(d, 3) < 0.15);
            assert(rtk.ppp_iode_prev[sats[0] - 1] == 3); /* iode 2 + 1 */
        }
    }
    assert(rtk.tdcp_sol.mode == 1 && rtk.tdcp_sol.n_used >= 5);
    assert(rtk.ssat[sats[0] - 1].slip_rep_cnt > 0);
    printf("utest_hybrid_ppp_slip_and_glide: OK (slip_rep=%u tdcp_n=%d)\n",
           rtk.ssat[sats[0] - 1].slip_rep_cnt, rtk.tdcp_sol.n_used);
    rtkfree(&rtk);
}

/* 4. Long-baseline OU ionosphere & cascaded WL->NL AR ---------------------*/
static void utest_longbase_ou_iono_and_cascade_ar(void)
{
    double ep[6] = {2026, 12, 3, 12, 0, 0};
    gtime_t t0 = epoch2time(ep);
    double pos_b[3] = {46.8771 * D2R, 7.4652 * D2R, 956.0};
    double pos_u[3] = {47.1946 * D2R, 8.4873 * D2R, 476.0};
    double rb[3], ru[3], iono_u[10], iono_b[10], amb0[10], amb1[10], amb2[10];
    int sats[10];
    eph_t ephs[10];
    nav_t nav = {0};
    prcopt_t opt = prcopt_default;
    rtk_t rtk;
    int i, epk, fix_cnt = 0;
    double p_iono_60s = 0.0;

    pos2ecef(pos_b, rb);
    pos2ecef(pos_u, ru);
    assert(norm(ru, 3) > 1e5);

    for (i = 0; i < 6; i++) sats[i] = satno(SYS_GPS, i + 1);
    for (i = 0; i < 4; i++) sats[6 + i] = satno(SYS_GAL, i + 1);
    build_constellation(t0, ru, sats, 10, ephs);
    nav.eph = ephs; nav.n = 10; nav.nmax = 10;

    for (i = 0; i < 10; i++) {
        iono_b[i] = 0.8;
        iono_u[i] = 0.8 + 0.12 * sin((double)i);
        amb0[i] = 42.0 + i;
        amb1[i] = 55.0 + i;
        amb2[i] = 68.0 + i;
    }

    opt.mode = PMODE_KINEMA;
    opt.navsys = SYS_GPS | SYS_GAL;
    opt.nf = 3;
    opt.sateph = EPHOPT_BRDC;
    opt.ionoopt = IONOOPT_EST;
    opt.tropopt = TROPOPT_EST;
    opt.modear = ARMODE_CONT;
    opt.glomodear = GLO_ARMODE_OFF;
    opt.elmin = 10.0 * D2R;
    opt.longbase_ar = 1;
    opt.robust = 1;
    opt.dynamics = 1;
    opt.eratio[0] = opt.eratio[1] = opt.eratio[2] = 100.0;
    opt.thresar[1] = 1.0;
    for (i = 0; i < 3; i++) opt.rb[i] = rb[i];
    for (i = 0; i < 3; i++) opt.ru[i] = ru[i];

    rtkinit(&rtk, &opt);
    for (epk = 0; epk < 25; epk++) {
        double t_off = (epk >= 12) ? (55.0 + (double)epk) : (double)epk;
        gtime_t t = timeadd(t0, t_off);
        obsd_t obs[20];
        fill_obs(t, ru, sats, 10, &nav, EPHOPT_BRDC, 1, obs, amb0, amb1, amb2, iono_u);
        fill_obs(t, rb, sats, 10, &nav, EPHOPT_BRDC, 2, obs + 10, amb0, amb1, amb2, iono_b);
        assert(rtkpos(&rtk, obs, 20, &nav));
        if (rtk.sol.stat == SOLQ_FIX) fix_cnt++;
        if (epk == 12) {
            int ii_idx = NP(&opt) + sats[0] - 1;
            p_iono_60s = rtk.P[ii_idx + ii_idx * rtk.nx];
        }
    }
    assert(fix_cnt >= 3);
    assert(p_iono_60s > 0.0 && p_iono_60s <= SQR(2.5) * 1.5);
    rtkfree(&rtk);
    printf("utest_longbase_ou_iono_and_cascade_ar: OK (fix_cnt=%d p_iono_60s=%.4f)\n",
           fix_cnt, p_iono_60s);
}

int main(void)
{
    utest_ssr_physics_coast();
    utest_datum_bridge_slew();
    utest_hybrid_ppp_slip_and_glide();
    utest_longbase_ou_iono_and_cascade_ar();
    printf("t_phase6: ALL TESTS PASSED\n");
    return 0;
}
