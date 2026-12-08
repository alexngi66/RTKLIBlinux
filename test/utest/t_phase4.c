/*------------------------------------------------------------------------------
* rtklib unit test driver : Phase 4 (sat_qual & obs_qc)
*-----------------------------------------------------------------------------*/
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../../src/rtklib.h"

static void utest_sat_qual_classify(void)
{
    nav_t nav = {0};
    eph_t ephs[4] = {{0}};
    sat_qual_info_t info;
    gtime_t t = epoch2time((double[]){2026, 12, 3, 8, 0, 0});
    int g01 = satno(SYS_GPS, 1);
    int g03 = satno(SYS_GPS, 3);
    int e01 = satno(SYS_GAL, 1);
    int e14 = satno(SYS_GAL, 14);
    int c59 = satno(SYS_CMP, 59);
    int c20 = satno(SYS_CMP, 20);
    int r01 = satno(SYS_GLO, 1);

    nav.eph = ephs;
    nav.n = 2;

    strcpy(nav.pcvs[g01 - 1].type, "BLOCK IIIA");
    strcpy(nav.pcvs[g03 - 1].type, "BLOCK IIF");
    strcpy(nav.pcvs[e01 - 1].type, "GALILEO-2");
    strcpy(nav.pcvs[e14 - 1].type, "GALILEO-2");
    strcpy(nav.pcvs[c59 - 1].type, "BEIDOU-3G-CAST");
    strcpy(nav.pcvs[c20 - 1].type, "BEIDOU-3M-CAST");
    strcpy(nav.pcvs[r01 - 1].type, "GLONASS-M");

    ephs[0].sat = e14; ephs[0].toe = t; ephs[0].e = 0.162; /* eccentric Galileo */
    ephs[1].sat = e01; ephs[1].toe = t; ephs[1].e = 0.0003;

    sat_qual_classify(g01, t, &nav, &info);
    assert(info.clk_class == SVCLK_RB_NEW && info.hw_factor < 1.0 && info.l5_ifcb_var == 0.0);

    sat_qual_classify(g03, t, &nav, &info);
    assert(info.l5_ifcb_var > 0.01);

    sat_qual_classify(e01, t, &nav, &info);
    assert(info.clk_class == SVCLK_PHM && info.orb_class == SVORB_MEO && info.hw_factor < 0.95);

    sat_qual_classify(e14, t, &nav, &info);
    assert(info.orb_class == SVORB_ECC && info.hw_factor > 1.3);

    sat_qual_classify(c59, t, &nav, &info);
    assert(info.orb_class == SVORB_GEO && info.hw_factor >= 2.5);

    sat_qual_classify(c20, t, &nav, &info);
    assert(info.orb_class == SVORB_MEO && info.hw_factor < 1.0);

    sat_qual_classify(r01, t, &nav, &info);
    assert(info.clk_class == SVCLK_CS && info.hw_factor > 1.2);

    /* Physics fallback without ANTEX */
    nav.pcvs[c59 - 1].type[0] = '\0';
    sat_qual_classify(c59, t, &nav, &info);
    assert(info.orb_class == SVORB_GEO && info.hw_factor >= 2.5);

    printf("t_phase4 utest_sat_qual_classify : OK\n");
}

static void utest_sat_qual_sig_and_ref(void)
{
    nav_t nav = {0};
    ssat_t s_good = {0}, s_bad = {0};
    gtime_t t = epoch2time((double[]){2026, 12, 3, 8, 0, 0});
    int e01 = satno(SYS_GAL, 1);
    int e11 = satno(SYS_GAL, 11);
    double sc_good, sc_bad;

    /* Code modulation ordering */
    assert(sat_qual_sig_factor(SYS_GPS, CODE_L5X, 1) < sat_qual_sig_factor(SYS_GPS, CODE_L1X, 1));
    assert(sat_qual_sig_factor(SYS_GPS, CODE_L1X, 1) < sat_qual_sig_factor(SYS_GPS, CODE_L1C, 1));
    assert(sat_qual_sig_factor(SYS_GAL, CODE_L1C, 1) < 1.0);
    assert(sat_qual_sig_factor(SYS_CMP, CODE_L5X, 1) < sat_qual_sig_factor(SYS_CMP, CODE_L1X, 1));

    strcpy(nav.pcvs[e01 - 1].type, "GALILEO-2");
    strcpy(nav.pcvs[e11 - 1].type, "GALILEO-1");
    s_good.azel[1] = 60.0 * D2R; s_good.lock[0] = 30;
    s_bad.azel[1]  = 60.0 * D2R; s_bad.lock[0]  = 1;
    sat_qual_update_emp(&s_bad, 0.09, 0.01);

    sc_good = sat_qual_ref_score(e01, t, &nav, &s_good, 0, 0.01, 0, 0);
    sc_bad  = sat_qual_ref_score(e11, t, &nav, &s_bad,  0, 0.01, 0, 1);
    assert(s_bad.emp_var > 1.1);
    assert(sc_good < sc_bad * 0.4);

    printf("t_phase4 utest_sat_qual_sig_and_ref : OK\n");
}

static void utest_obs_qc_synthetic(void)
{
    double xyz[3] = {4294610.755, 640861.109, 4656842.224};
    obs_qc_t *qc = obs_qc_create(xyz);
    rcv_rf_mon_t rf = {0};
    obsd_t obs = {0};
    nav_t nav = {0};
    eph_t eph = {0};
    gtime_t t0 = epoch2time((double[]){2026, 12, 3, 8, 0, 0});
    int k, g01 = satno(SYS_GPS, 1);
    FILE *fp;
    char buf[512];
    int saw_g1c = 0;

    assert(qc != NULL);
    eph.sat = g01; eph.toe = t0; eph.toc = t0;
    eph.A = 26560000.0; eph.i0 = 55.0 * D2R; eph.sva = 1;
    nav.eph = &eph; nav.n = 1;

    rf.nblocks = 2; rf.jam_state[0] = 1; rf.jam_ind[0] = 12; rf.agc[0] = 3500; rf.noise[0] = 100;
    obs_qc_rf(qc, &rf);

    for (k = 0; k < 20; k++) {
        memset(&obs, 0, sizeof(obs));
        obs.time = timeadd(t0, (double)k);
        obs.sat = (uint8_t)g01;
        obs.rcv = 1;
        obs.code[0] = CODE_L1C;
        obs.code[2] = CODE_L5X;
        obs.SNR[0] = 42.0f;
        obs.SNR[2] = 46.0f;
        obs.Pstd[0] = 0.30f;
        obs.Lstd[0] = 0.004f;
        /* Constant range with alternating +-0.5m multipath on L1, zero on L5 */
        double r = 20200000.0;
        obs.L[0] = r * FREQL1 / CLIGHT;
        obs.L[2] = r * FREQL5 / CLIGHT;
        obs.P[0] = r + ((k % 2 == 0) ? 0.5 : -0.5);
        obs.P[2] = r;
        if (k == 10) obs.LLI[0] = LLI_HALFC;
        obs_qc_epoch(qc, &obs, 1, &nav);
    }
    obs_qc_finalize(qc);
    assert(obs_qc_write_json(qc, "/tmp/t_phase4_qc.json"));
    assert(obs_qc_write_csv(qc, "/tmp/t_phase4_qc.csv"));
    assert(obs_qc_write_skygrid_csv(qc, "/tmp/t_phase4_skygrid.csv"));
    obs_qc_free(qc);

    fp = fopen("/tmp/t_phase4_qc.csv", "r");
    assert(fp != NULL);
    while (fgets(buf, sizeof(buf), fp)) {
        if (strncmp(buf, "G,1C,", 5) == 0) saw_g1c = 1;
    }
    fclose(fp);
    assert(saw_g1c);

    printf("t_phase4 utest_obs_qc_synthetic : OK\n");
}

int main(void)
{
    utest_sat_qual_classify();
    utest_sat_qual_sig_and_ref();
    utest_obs_qc_synthetic();
    return 0;
}
