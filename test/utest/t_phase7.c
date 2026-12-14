/*------------------------------------------------------------------------------
* t_phase7.c : unit tests for Phase 7 (7A L5-only + jamming fallback,
*              7B Galileo OSNMA cryptographic engine, 7C Galileo EWSS/CAMF)
*-----------------------------------------------------------------------------*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#include <openssl/evp.h>
#include <openssl/ec.h>
#include <openssl/ecdsa.h>
#include <openssl/hmac.h>
#include <openssl/bn.h>
#include "../../src/rtklib.h"

static void set_bits_u(uint8_t *buf, int pos, int len, uint32_t val)
{
    for (int i = 0; i < len; i++) {
        int p = pos + i;
        uint8_t b = (uint8_t)((val >> (len - 1 - i)) & 1u);
        if (b) buf[p >> 3] |= (uint8_t)(1u << (7 - (p & 7)));
        else   buf[p >> 3] &= (uint8_t)~(1u << (7 - (p & 7)));
    }
}

static void copy_bits_u(uint8_t *dst, int dp, const uint8_t *src, int sp, int len)
{
    for (int i = 0; i < len; i++) {
        int s = sp + i, d = dp + i;
        uint8_t b = (uint8_t)((src[s >> 3] >> (7 - (s & 7))) & 1u);
        if (b) dst[d >> 3] |= (uint8_t)(1u << (7 - (d & 7)));
        else   dst[d >> 3] &= (uint8_t)~(1u << (7 - (d & 7)));
    }
}

static void test_phase7a_l5_only(void)
{
    obsd_t obs = {0};
    nav_t nav = {0};
    prcopt_t opt = prcopt_default;
    int f1 = -1, f2 = -1;

    obs.sat = satno(SYS_GPS, 1);
    obs.P[0] = 21000000.0; obs.L[0] = 110000000.0; obs.code[0] = CODE_L1C;
    obs.P[2] = 21000010.0; obs.L[2] =  82000000.0; obs.code[2] = CODE_L5X;
    opt.nf = 6;
    opt.l5_only = 0;
    assert(sel_primary_freq(&obs, &nav, &opt) == 0);
    assert(sel_iflc_pair(&obs, &nav, &opt, &f1, &f2) == 1);

    opt.l5_only = 1;
    assert(sel_primary_freq(&obs, &nav, &opt) == 2);
    assert(sel_iflc_pair(&obs, &nav, &opt, &f1, &f2) == 0);

    /* BDS-3 B1C + B2a: normal selects B1C (4), l5_only selects B2a (2) */
    memset(&obs, 0, sizeof(obs));
    obs.sat = satno(SYS_CMP, 20);
    obs.P[4] = 22000000.0; obs.code[4] = CODE_L1P;
    obs.P[2] = 22000015.0; obs.code[2] = CODE_L5X;
    opt.l5_only = 0;
    assert(sel_primary_freq(&obs, &nav, &opt) == 4);
    opt.l5_only = 1;
    assert(sel_primary_freq(&obs, &nav, &opt) == 2);

    /* GPS CNAV MT30 ISC_L5I5 / ISC_L5Q5 */
    uint8_t cnav[38] = {0};
    eph_t eph = {0};
    eph.sat = satno(SYS_GPS, 1);
    set_bits_u(cnav, 14, 6, 30);      /* MT30 */
    set_bits_u(cnav, 127, 13, 100);   /* TGD */
    set_bits_u(cnav, 166, 13, 200);   /* ISC_L5I5 */
    set_bits_u(cnav, 179, 13, 300);   /* ISC_L5Q5 */
    decode_gps_cnav(cnav, eph.sat, (gtime_t){0}, &eph, NULL, NULL);
    assert(fabs(eph.tgd[0] - 100 * P2_35) < 1e-15);
    assert(fabs(eph.tgd[3] - 200 * P2_35) < 1e-15);
    assert(fabs(eph.tgd[4] - 300 * P2_35) < 1e-15);

    /* Automatic UBX-MON-RF L1-jamming fallback in rtkpos() */
    rtk_t rtk;
    opt = prcopt_default;
    opt.mode = PMODE_SINGLE;
    opt.nf = 6;
    opt.l5_only = 2; /* auto */
    rtkinit(&rtk, &opt);
    rtk.rf_mon.nblocks = 2;
    rtk.rf_mon.jam_state[0] = 3; /* critical L1 jamming */
    rtk.rf_mon.jam_ind[0] = 220;
    obsd_t dummy_obs = {0};
    dummy_obs.sat = satno(SYS_GPS, 1);
    dummy_obs.time = gpst2time(2300, 100.0);
    rtkpos(&rtk, &dummy_obs, 1, &nav);
    assert(rtk.l5_fallback == 1);
    assert(rtk.opt.l5_only == 2); /* caller option preserved */
    rtkfree(&rtk);

    printf("  [PASS] Phase 7A: L5-only selection, CNAV ISC_L5, MON-RF fallback\n");
}

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
static void test_phase7b_osnma(void)
{
    raw_t raw;
    assert(init_raw(&raw, STRFMT_UBX));

    /* Generate ECDSA P-256 keypair */
    EC_KEY *eckey = EC_KEY_new_by_curve_name(NID_X9_62_prime256v1);
    assert(eckey && EC_KEY_generate_key(eckey) == 1);
    EC_KEY_set_conv_form(eckey, POINT_CONVERSION_COMPRESSED);
    uint8_t pub_comp[33];
    int pklen = i2o_ECPublicKey(eckey, NULL);
    assert(pklen == 33);
    uint8_t *pp = pub_comp;
    assert(i2o_ECPublicKey(eckey, &pp) == 33);

    /* Build Merkle tree for NPKID=1, NPKT=1 (P-256) */
    uint8_t leaf_in[34];
    leaf_in[0] = (1 << 4) | 1;
    memcpy(leaf_in + 1, pub_comp, 33);
    uint8_t h[32], itn[4][32];
    EVP_MD_CTX *mctx = EVP_MD_CTX_new();
    unsigned int olen = 0;
    assert(EVP_DigestInit_ex(mctx, EVP_sha256(), NULL) == 1 &&
           EVP_DigestUpdate(mctx, leaf_in, 34) == 1 &&
           EVP_DigestFinal_ex(mctx, h, &olen) == 1);
    for (int lvl = 0; lvl < 4; lvl++) {
        memset(itn[lvl], (uint8_t)(0x10 + lvl), 32);
        uint8_t cat[64];
        memcpy(cat, h, 32);
        memcpy(cat + 32, itn[lvl], 32);
        assert(EVP_DigestInit_ex(mctx, EVP_sha256(), NULL) == 1 &&
               EVP_DigestUpdate(mctx, cat, 64) == 1 &&
               EVP_DigestFinal_ex(mctx, h, &olen) == 1);
    }

    /* Trigger context allocation on first page, then set Merkle root */
    int gal_sat = satno(SYS_GAL, 5);
    int wn = 2300;
    double tow0 = 3600.0; /* TOWH=1 */
    /* Build TESLA chain K0 (KROOT) <- K1 <- K2 */
    uint8_t alpha[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
    uint8_t k2[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    uint8_t k1[16], k0[16];
    for (int step = 0; step < 2; step++) {
        const uint8_t *kin = (step == 0) ? k2 : k1;
        uint8_t *kout = (step == 0) ? k1 : k0;
        uint32_t sf_prev = (uint32_t)(((wn * 604800u + 3600u) / 30u) + (1 - step));
        uint32_t tow_p = (sf_prev * 30u) % 604800u;
        uint32_t gst_p = (((uint32_t)wn & 0xFFFu) << 20) | (tow_p & 0xFFFFFu);
        uint8_t buf[26], out[32];
        memcpy(buf, kin, 16);
        buf[16] = (uint8_t)(gst_p >> 24); buf[17] = (uint8_t)(gst_p >> 16);
        buf[18] = (uint8_t)(gst_p >> 8);  buf[19] = (uint8_t)(gst_p);
        memcpy(buf + 20, alpha, 6);
        assert(EVP_DigestInit_ex(mctx, EVP_sha256(), NULL) == 1 &&
               EVP_DigestUpdate(mctx, buf, 26) == 1 &&
               EVP_DigestFinal_ex(mctx, out, &olen) == 1);
        memcpy(kout, out, 16);
    }

    /* Build DSM-PKR (13 blocks of 104b = 1352b >= 1304b) */
    uint8_t dsm_pkr[13 * 13] = {0};
    set_bits_u(dsm_pkr, 0, 4, 13); /* NB_DP = 13 */
    set_bits_u(dsm_pkr, 4, 4, 0);  /* MID = 0 (all left) */
    int p = 8;
    for (int i = 0; i < 4; i++) { copy_bits_u(dsm_pkr, p, itn[i], 0, 256); p += 256; }
    set_bits_u(dsm_pkr, p, 4, 1); p += 4; /* NPKID = 1 */
    set_bits_u(dsm_pkr, p, 4, 1); p += 4; /* NPKT = 1 (P-256) */
    copy_bits_u(dsm_pkr, p, pub_comp, 0, 264);

    /* Build DSM-KROOT (8 blocks of 104b = 832b >= 744b) */
    uint8_t dsm_kr[13 * 8] = {0};
    uint8_t nma_hdr = (2 << 6) | (0 << 4) | (1 << 1); /* NMAS=2, CID=0, CPKS=1 */
    set_bits_u(dsm_kr, 0, 4, 8);   /* NB_DK = 8 */
    set_bits_u(dsm_kr, 4, 4, 1);   /* PKID = 1 */
    set_bits_u(dsm_kr, 8, 2, 0);   /* CIDKR = 0 */
    set_bits_u(dsm_kr, 12, 2, 0);  /* HF = SHA256 */
    set_bits_u(dsm_kr, 14, 2, 0);  /* MF = HMAC-SHA256 */
    set_bits_u(dsm_kr, 16, 4, 4);  /* KS = 128b */
    set_bits_u(dsm_kr, 20, 4, 9);  /* TS = 40b */
    set_bits_u(dsm_kr, 24, 8, 1);  /* MACLT = 1 */
    set_bits_u(dsm_kr, 36, 12, (uint32_t)wn);
    set_bits_u(dsm_kr, 48, 8, 1);  /* TOWH = 1 */
    copy_bits_u(dsm_kr, 56, alpha, 0, 48);
    copy_bits_u(dsm_kr, 104, k0, 0, 128);

    uint8_t signed_msg[128] = {0};
    signed_msg[0] = nma_hdr;
    copy_bits_u(signed_msg + 1, 0, dsm_kr, 4, 228);
    uint8_t digest[32];
    assert(EVP_DigestInit_ex(mctx, EVP_sha256(), NULL) == 1 &&
           EVP_DigestUpdate(mctx, signed_msg, 1 + 29) == 1 &&
           EVP_DigestFinal_ex(mctx, digest, &olen) == 1);
    ECDSA_SIG *sig = ECDSA_do_sign(digest, 32, eckey);
    assert(sig != NULL);
    const BIGNUM *br = NULL, *bs = NULL;
    ECDSA_SIG_get0(sig, &br, &bs);
    uint8_t sig_r[32], sig_s[32];
    assert(BN_bn2binpad(br, sig_r, 32) == 32);
    assert(BN_bn2binpad(bs, sig_s, 32) == 32);
    copy_bits_u(dsm_kr, 232, sig_r, 0, 256);
    copy_bits_u(dsm_kr, 232 + 256, sig_s, 0, 256);

    /* Feed 1st page to initialize ctx, then set Merkle root */
    raw.gal_osnma.valid = 1;
    raw.gal_osnma.sat = gal_sat;
    raw.gal_osnma.wtype = 1;
    raw.gal_osnma.time = gpst2time(wn, tow0);
    raw.gal_osnma.osnma[0] = nma_hdr;
    gal_osnma_process(&raw);
    assert(gal_osnma_set_merkle_root(raw.gal_osnma_ctx, h, 32) == 1);

    /* Feed 13 subframes of DSM-PKR */
    for (int blk = 0; blk < 13; blk++) {
        double t_sf = tow0 + blk * 30.0;
        for (int pg = 0; pg < 15; pg++) {
            raw.gal_osnma.time = gpst2time(wn, t_sf + pg * 2.0);
            raw.gal_osnma.wtype = (uint8_t)((pg % 5) + 1);
            raw.gal_osnma.osnma[0] = (pg == 0) ? nma_hdr :
                                     (pg == 1) ? (uint8_t)((12 << 4) | blk) :
                                     dsm_pkr[blk * 13 + (pg - 2)];
            gal_osnma_process(&raw);
        }
    }

    /* Subframe 1 (tow=3630): send KROOT blk 0..6, and in sf=1 send I/NAV WT1..5 + MACK with Tag0 for ADKD=0 */
    uint32_t sf1 = ((uint32_t)wn * 604800u + 3630u) / 30u;
    uint32_t tow1 = (sf1 * 30u) % 604800u;
    uint32_t gst1 = (((uint32_t)wn & 0xFFFu) << 20) | (tow1 & 0xFFFFFu);
    uint8_t words[6][16];
    for (int wt = 1; wt <= 5; wt++) {
        memset(words[wt], (uint8_t)(0x30 + wt), 16);
        set_bits_u(words[wt], 0, 6, (uint32_t)wt);
    }

    /* Compute Tag0 for sf1 using K2 (revealed in sf2) */
    uint8_t mac_in[96] = {0};
    int mp = 0;
    set_bits_u(mac_in, mp, 8, 5); mp += 8;
    set_bits_u(mac_in, mp, 8, 5); mp += 8;
    set_bits_u(mac_in, mp, 32, gst1); mp += 32;
    set_bits_u(mac_in, mp, 8, 1); mp += 8;
    set_bits_u(mac_in, mp, 2, 2); mp += 2;
    for (int wt = 1; wt <= 4; wt++) { copy_bits_u(mac_in, mp, words[wt], 6, 120); mp += 120; }
    copy_bits_u(mac_in, mp, words[5], 6, 69); mp += 69;
    uint8_t tag0_full[32];
    assert(HMAC(EVP_sha256(), k2, 16, mac_in, (size_t)((mp + 7) / 8), tag0_full, &olen) != NULL);

    uint8_t mack1[60] = {0};
    copy_bits_u(mack1, 16, tag0_full, 0, 40);

    /* Feed DSM-KROOT blocks 0..7 */
    for (int blk = 0; blk < 8; blk++) {
        double t_sf = tow0 + (13 + blk) * 30.0;
        for (int pg = 0; pg < 15; pg++) {
            raw.gal_osnma.time = gpst2time(wn, t_sf + pg * 2.0);
            raw.gal_osnma.wtype = (uint8_t)((pg % 5) + 1);
            raw.gal_osnma.osnma[0] = (pg == 0) ? nma_hdr :
                                     (pg == 1) ? (uint8_t)((1 << 4) | blk) :
                                     dsm_kr[blk * 13 + (pg - 2)];
            gal_osnma_process(&raw);
        }
    }

    /* Feed sf1 (tow=3630) with WT1..5 and mack1 */
    for (int pg = 0; pg < 15; pg++) {
        int wt = (pg % 5) + 1;
        raw.gal_osnma.time = gpst2time(wn, 3630.0 + pg * 2.0);
        raw.gal_osnma.wtype = (uint8_t)wt;
        memcpy(raw.gal_osnma.word, words[wt], 16);
        raw.gal_osnma.osnma[0] = (pg == 0) ? nma_hdr : 0;
        memcpy(raw.gal_osnma.osnma + 1, mack1 + pg * 4, 4);
        gal_osnma_process(&raw);
    }

    /* Feed sf2 (tow=3660) with K2 in last 128 bits of MACK -> authenticates sf1! */
    uint8_t mack2[60] = {0};
    copy_bits_u(mack2, 480 - 128, k2, 0, 128);
    for (int pg = 0; pg < 15; pg++) {
        raw.gal_osnma.time = gpst2time(wn, 3660.0 + pg * 2.0);
        raw.gal_osnma.wtype = (uint8_t)((pg % 5) + 1);
        memcpy(raw.gal_osnma.word, words[raw.gal_osnma.wtype], 16);
        raw.gal_osnma.osnma[0] = (pg == 0) ? nma_hdr : 0;
        memcpy(raw.gal_osnma.osnma + 1, mack2 + pg * 4, 4);
        gal_osnma_process(&raw);
    }

    assert(gal_osnma_get_sat_auth(raw.gal_osnma_ctx, gal_sat) == AUTH_OK);
    assert(raw.nav.osnma_auth[gal_sat - 1] == AUTH_OK);

    ECDSA_SIG_free(sig);
    EVP_MD_CTX_free(mctx);
    EC_KEY_free(eckey);
    free_raw(&raw);
    printf("  [PASS] Phase 7B: OSNMA DSM-PKR + DSM-KROOT + TESLA + ADKD=0\n");
}
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

static uint32_t get_bits_u(const uint8_t *buf, int pos, int len)
{
    uint32_t v = 0;
    for (int i = 0; i < len; i++) {
        int p = pos + i;
        v = (v << 1) | ((buf[p >> 3] >> (7 - (p & 7))) & 1u);
    }
    return v;
}

static void test_phase7c_ewss(void)
{
    uint8_t camf[16] = {0}, camf_b1[16] = {0}, msg160[20] = {0};
    gal_ewss_alert_t alert = {0}, alert_b1 = {0};
    raw_t raw;
    gtime_t t0 = epoch2time((double[]){2026, 12, 14, 15, 0, 0});
    int gal_sat = satno(SYS_GAL, 11);

    /* Encode 122-bit CAMF v1.2 alert centered at Munich (48.1351 N, 11.5820 E) */
    uint32_t lat_idx = (uint32_t)llround((48.1351 + 90.0) * 65535.0 / 180.0);
    uint32_t lon_idx = (uint32_t)llround((11.5820 + 180.0) * 131071.0 / 360.0);
    set_bits_u(camf,   0,  2, 1);       /* A1: Alert */
    set_bits_u(camf,   2,  9, 276);     /* A2: DE */
    set_bits_u(camf,  11,  5, 3);       /* A3: Provider */
    set_bits_u(camf,  16,  7, 12);      /* A4: Category */
    set_bits_u(camf,  23,  2, 3);       /* A5: Extreme */
    set_bits_u(camf,  25,  1, 1);       /* A6: Next week */
    set_bits_u(camf,  26, 14, 1440);    /* A7: Tuesday 00:00 UTC (min) */
    set_bits_u(camf,  40,  2, 2);       /* A8: 6-12h */
    set_bits_u(camf,  42,  1, 0);       /* A9: International library */
    set_bits_u(camf,  43,  3, 6);       /* A10: Library #7 */
    set_bits_u(camf,  46,  5, 3);       /* A11 List A */
    set_bits_u(camf,  51,  5, 2);       /* A11 List B */
    set_bits_u(camf,  56, 16, lat_idx); /* A12 */
    set_bits_u(camf,  72, 17, lon_idx); /* A13 */
    set_bits_u(camf,  89,  5, 12);      /* A14: 8.085 km (Table A14 index 12) */
    set_bits_u(camf,  94,  5, 8);       /* A15: 2.418 km (Table A15 index 8) */
    set_bits_u(camf,  99,  6, 32);      /* A16: -90 + 32*180/64 = 0.0 deg (East) */
    set_bits_u(camf, 105,  2, 1);       /* A17: B2 (coarse main ellipse resolution) */
    set_bits_u(camf, 107, 15, 42);      /* A18 */

    assert(gal_ewss_decode_camf(camf, &alert) == 1);
    assert(alert.msg_type == 1 && alert.country == 276 && alert.provider == 3);
    assert(alert.category == 12 && alert.severity == 3);
    assert(alert.onset_week == 1 && alert.onset_tow == 1440 && alert.duration == 2);
    assert(alert.lib_type == 0 && alert.lib_ver == 6 && alert.instr_a == 3 && alert.instr_b == 2);
    assert(alert.spec_type == 1 && alert.spec_data == 42);
    assert(alert.alert_id == ((276ULL << 27) | (3ULL << 22) | (12ULL << 15) | (1ULL << 14) | 1440ULL));
    assert(fabs(alert.lat - 48.1351) < 0.003);
    assert(fabs(alert.lon - 11.5820) < 0.003);
    assert(fabs(alert.semi_major_km - 8.085) < 0.002);
    assert(fabs(alert.semi_minor_km - 2.418) < 0.002);
    assert(fabs(alert.azimuth_deg - 0.0) < 1e-6);

    /* Verify East-to-North (CCW from East) azimuth convention:
     * With azimuth = 0 deg (East), 5 km East is inside (a=8.085 km),
     * while 5 km North is outside (b=2.418 km). */
    double pos_in[3] = {alert.lat * D2R, (alert.lon + 0.067) * D2R, 500.0}, rr_in[3];
    pos2ecef(pos_in, rr_in);
    assert(gal_ewss_geofence(&alert, rr_in) == 1);
    assert(alert.in_geofence == 1);

    double pos_out[3] = {(alert.lat + 0.045) * D2R, alert.lon * D2R, 500.0}, rr_out[3];
    pos2ecef(pos_out, rr_out);
    assert(gal_ewss_geofence(&alert, rr_out) == 0);
    assert(alert.in_geofence == 0);

    /* Verify A17 == 0 (B1 improved ellipse resolution) interpolation */
    memcpy(camf_b1, camf, sizeof(camf));
    set_bits_u(camf_b1, 105,  2, 0);                            /* B1 */
    set_bits_u(camf_b1, 107, 15, (4u << 12) | (0u << 9) | (4u << 6) | (0u << 3));
    assert(gal_ewss_decode_camf(camf_b1, &alert_b1) == 1);
    assert(fabs((alert_b1.lat - alert.lat) - 0.5 * (180.0 / 65535.0)) < 1e-6);
    assert(alert_b1.semi_major_km < alert.semi_major_km && alert_b1.semi_major_km > 6.5);

    /* Verify OS SIS ICD Issue 2.3 8-part SAR/EWSS E1-B reassembly + 20-bit LRC */
    copy_bits_u(msg160,   4, camf,   0, 56);
    set_bits_u (msg160,  60,  4, 5u);       /* Message Code '0101' */
    copy_bits_u(msg160,  64, camf,  56, 56);
    copy_bits_u(msg160, 140, camf, 112, 10);

    uint32_t parts[8] = {0}, lrc = 0;
    for (int p = 0; p < 8; p++) parts[p] = get_bits_u(msg160, p * 20, 20);
    for (int p = 0; p < 8; p++) if (p != 6) lrc ^= parts[p];
    parts[6] = lrc & 0xFFFFFu;

    init_raw(&raw, STRFMT_UBX);
    /* Negative guard: I/NAV Word Type 22 (ARAIM ISM) with S/L=0 must NOT decode EWSS */
    raw.gal_osnma.valid = 1;
    raw.gal_osnma.is_e1b = 1;
    raw.gal_osnma.wtype = 22;
    raw.gal_osnma.sat = gal_sat;
    raw.gal_osnma.time = t0;
    raw.gal_osnma.sar_ewss = 0u;
    assert(gal_ewss_process(&raw) == 0 && raw.gal_ewss.valid == 0);

    /* Feed all 8 parts cleanly on E1-B (wtype=2 nominal pages at 2s cadence) */
    for (int p = 0; p < 8; p++) {
        uint32_t start = (p == 0) ? 1u : 0u;
        raw.gal_osnma.valid = 1;
        raw.gal_osnma.is_e1b = 1;
        raw.gal_osnma.wtype = 2;
        raw.gal_osnma.sat = gal_sat;
        raw.gal_osnma.time = timeadd(t0, (double)p * 2.0);
        raw.gal_osnma.sar_ewss = (start << 21) | (1u << 20) | parts[p];
        int res = gal_ewss_process(&raw);
        if (p < 7) assert(res == 0);
        else       assert(res == 1);
    }
    assert(raw.gal_ewss.valid == 1 && raw.gal_ewss.country == 276);
    assert(fabs(raw.gal_ewss.semi_major_km - 8.085) < 0.002);

    /* Corrupt 1 bit -> 20-bit column LRC must reject */
    raw.gal_ewss.valid = 0;
    for (int p = 0; p < 8; p++) {
        uint32_t start = (p == 0) ? 1u : 0u;
        uint32_t dat = parts[p] ^ ((p == 3) ? 1u : 0u);
        raw.gal_osnma.time = timeadd(t0, 30.0 + (double)p * 2.0);
        raw.gal_osnma.sar_ewss = (start << 21) | (1u << 20) | dat;
        assert(gal_ewss_process(&raw) == 0);
    }
    assert(raw.gal_ewss.valid == 0);

    free_raw(&raw);
    printf("  [PASS] Phase 7C: EWSS OS SIS ICD 2.3 8-part SAR/EWSS + CAMF 1.2 & geo-fencing\n");
}

int main(void)
{
    printf("Running Phase 7 unit tests...\n");
    test_phase7a_l5_only();
    test_phase7b_osnma();
    test_phase7c_ewss();
    printf("All Phase 7 tests passed!\n");
    return 0;
}
