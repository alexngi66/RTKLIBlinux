/*------------------------------------------------------------------------------
* gal_ewss.c : Galileo Emergency Warning Satellite Service (EWSS) / EWM
*              OS SIS ICD Issue 2.3 (SAR/EWSS 8-part + 20-bit LRC) and
*              EWSS CAMF Issue 1.2 (122-bit payload + ellipse geo-fencing)
*
*          Copyright (C) 2026 RTKLIB-EX-LINUX Contributors
*-----------------------------------------------------------------------------*/
#include "rtklib.h"

#define EWSS_MAX_GAL    36
#define EWSS_PARTS      8
#define EWSS_MSG_CODE   5u      /* Message code '0101' for EWSS EWM */

typedef struct {
    uint32_t parts[EWSS_PARTS]; /* 20-bit EWSS data part per page */
    gtime_t  last_t;            /* time of most recently buffered part */
    int      count;             /* consecutive collected parts (0..8) */
} ewss_sv_buf_t;

typedef struct {
    ewss_sv_buf_t sv[EWSS_MAX_GAL];
} gal_ewss_ctx_t;

static uint32_t ewss_get_bits(const uint8_t *buf, int pos, int len)
{
    uint32_t v = 0;
    int i;
    for (i = 0; i < len; i++) {
        int p = pos + i;
        v = (v << 1) | ((buf[p >> 3] >> (7 - (p & 7))) & 1u);
    }
    return v;
}

static void ewss_set_bits(uint8_t *dst, int pos, int len, uint32_t val)
{
    int i;
    for (i = 0; i < len; i++) {
        int p = pos + i;
        uint8_t b = (uint8_t)((val >> (len - 1 - i)) & 1u);
        if (b) dst[p >> 3] |= (uint8_t)(1u << (7 - (p & 7)));
        else   dst[p >> 3] &= (uint8_t)~(1u << (7 - (p & 7)));
    }
}

static void ewss_copy_bits(uint8_t *dst, int dst_pos, const uint8_t *src,
                           int src_pos, int len)
{
    int i;
    for (i = 0; i < len; i++) {
        int sp = src_pos + i;
        int dp = dst_pos + i;
        uint8_t b = (uint8_t)((src[sp >> 3] >> (7 - (sp & 7))) & 1u);
        if (b) dst[dp >> 3] |= (uint8_t)(1u << (7 - (dp & 7)));
        else   dst[dp >> 3] &= (uint8_t)~(1u << (7 - (dp & 7)));
    }
}

static double ewss_axis_km(uint32_t idx)
{
    /* L_min = sqrt(1/2) * (RE * pi / (2^16 - 1)) ~= 0.21614 km, L_max = 2500 km */
    static const double l_max = 2500.0;
    double l_min = sqrt(0.5) * (RE_WGS84 * 1e-3 * PI / 65535.0);
    double log_min = log10(l_min);
    double log_max = log10(l_max);
    return pow(10.0, log_min + ((double)idx / 31.0) * (log_max - log_min));
}

extern void gal_ewss_free(void *ctx)
{
    if (ctx) free(ctx);
}

/* Decode 122-bit CAMF Issue 1.2 payload into gal_ewss_alert_t ----------------*/
extern int gal_ewss_decode_camf(const uint8_t *bits122, gal_ewss_alert_t *alert)
{
    uint32_t lat_idx, lon_idx, a_idx, b_idx, az_idx;
    double dlat, dlon, a_km, b_km;

    if (!bits122 || !alert) return 0;

    alert->msg_type   = (uint8_t) ewss_get_bits(bits122,   0,  2);
    alert->country    = (uint16_t)ewss_get_bits(bits122,   2,  9);
    alert->provider   = (uint8_t) ewss_get_bits(bits122,  11,  5);
    alert->category   = (uint8_t) ewss_get_bits(bits122,  16,  7);
    alert->severity   = (uint8_t) ewss_get_bits(bits122,  23,  2);
    alert->onset_week = (uint8_t) ewss_get_bits(bits122,  25,  1);
    alert->onset_tow  = (uint16_t)ewss_get_bits(bits122,  26, 14);
    alert->duration   = (uint8_t) ewss_get_bits(bits122,  40,  2);
    alert->lib_type   = (uint8_t) ewss_get_bits(bits122,  42,  1);
    alert->lib_ver    = (uint8_t) ewss_get_bits(bits122,  43,  3);
    alert->instr_a    = (uint8_t) ewss_get_bits(bits122,  46,  5);
    alert->instr_b    = (uint8_t) ewss_get_bits(bits122,  51,  5);
    lat_idx           =           ewss_get_bits(bits122,  56, 16);
    lon_idx           =           ewss_get_bits(bits122,  72, 17);
    a_idx             =           ewss_get_bits(bits122,  89,  5);
    b_idx             =           ewss_get_bits(bits122,  94,  5);
    az_idx            =           ewss_get_bits(bits122,  99,  6);
    alert->spec_type  = (uint8_t) ewss_get_bits(bits122, 105,  2);
    alert->spec_data  = (uint16_t)ewss_get_bits(bits122, 107, 15);

    /* Composite Alert ID (A2 | A3 | A4 | A6 | A7) per CAMF v1.2 Section 3.4 */
    alert->alert_id = ((uint64_t)alert->country    << 27) |
                      ((uint64_t)alert->provider   << 22) |
                      ((uint64_t)alert->category   << 15) |
                      ((uint64_t)alert->onset_week << 14) |
                      (uint64_t)alert->onset_tow;

    dlat = 180.0 / 65535.0;
    dlon = 360.0 / 131071.0;
    alert->lat = -90.0  + (double)lat_idx * dlat;
    alert->lon = -180.0 + (double)lon_idx * dlon;

    a_km = ewss_axis_km(a_idx);
    b_km = ewss_axis_km(b_idx);

    /* B1: Improved resolution of main ellipse (spec_type == 0) */
    if (alert->spec_type == 0) {
        uint32_t c1 = (alert->spec_data >> 12) & 7u;
        uint32_t c2 = (alert->spec_data >>  9) & 7u;
        uint32_t c3 = (alert->spec_data >>  6) & 7u;
        uint32_t c4 = (alert->spec_data >>  3) & 7u;
        double delta_a = (a_idx > 0) ? (a_km - ewss_axis_km(a_idx - 1u)) : a_km;
        double delta_b = (b_idx > 0) ? (b_km - ewss_axis_km(b_idx - 1u)) : b_km;

        alert->lat += ((double)c1 / 8.0) * dlat;
        alert->lon += ((double)c2 / 8.0) * dlon;
        if (alert->lat >  90.0) alert->lat =  90.0;
        if (alert->lon > 180.0) alert->lon -= 360.0;
        a_km -= ((double)c3 / 8.0) * delta_a;
        b_km -= ((double)c4 / 8.0) * delta_b;
    }

    if (b_km > a_km) b_km = a_km;
    alert->semi_major_km = a_km;
    alert->semi_minor_km = b_km;
    /* A16: azimuth measured positive from East toward North [-90, +87.1875] deg */
    alert->azimuth_deg   = -90.0 + (double)az_idx * (180.0 / 64.0);
    alert->valid = 1;
    return 1;
}

/* Point-in-ellipse geo-fence check against receiver ECEF position rr -------*/
extern int gal_ewss_geofence(gal_ewss_alert_t *alert, const double *rr)
{
    double pos_c[3], rr_c[3], dr[3], enu[3];
    double theta, u, v, a_m, b_m, norm_d;

    if (!alert || !alert->valid || !rr || norm(rr, 3) < RE_WGS84 * 0.5) {
        if (alert) alert->in_geofence = 0;
        return 0;
    }

    pos_c[0] = alert->lat * D2R;
    pos_c[1] = alert->lon * D2R;
    pos_c[2] = 0.0;
    pos2ecef(pos_c, rr_c);

    for (int i = 0; i < 3; i++) dr[i] = rr[i] - rr_c[i];
    ecef2enu(pos_c, dr, enu);

    alert->dist_km = sqrt(enu[0] * enu[0] + enu[1] * enu[1]) * 1e-3;

    theta = alert->azimuth_deg * D2R;
    /* Major axis azimuth theta is positive from East toward North (CCW from East) */
    u =  enu[0] * cos(theta) + enu[1] * sin(theta);
    v = -enu[0] * sin(theta) + enu[1] * cos(theta);

    a_m = alert->semi_major_km * 1000.0;
    b_m = alert->semi_minor_km * 1000.0;
    if (a_m < 1.0) a_m = 1.0;
    if (b_m < 1.0) b_m = 1.0;
    norm_d = (u * u) / (a_m * a_m) + (v * v) / (b_m * b_m);

    alert->in_geofence = (norm_d <= 1.0) ? 1 : 0;
    return alert->in_geofence;
}

/* Accumulate 22-bit E1-B SAR/EWSS page parts and decode complete EWM -------*/
extern int gal_ewss_process(raw_t *raw)
{
    gal_ewss_ctx_t *ctx;
    ewss_sv_buf_t *sv;
    int prn = 0, i;
    uint32_t sar22, start_bit, sl_flag, data20, lrc_chk = 0;
    uint8_t msg160[20] = {0}, bits122[16] = {0};

    if (!raw || !raw->gal_osnma.valid || !raw->gal_osnma.is_e1b) return 0;
    if (satsys(raw->gal_osnma.sat, &prn) != SYS_GAL ||
        prn < 1 || prn > EWSS_MAX_GAL) return 0;

    if (!raw->gal_ewss_ctx) {
        raw->gal_ewss_ctx = calloc(1, sizeof(gal_ewss_ctx_t));
        if (!raw->gal_ewss_ctx) return 0;
    }
    ctx = (gal_ewss_ctx_t *)raw->gal_ewss_ctx;
    sv  = &ctx->sv[prn - 1];

    sar22     = raw->gal_osnma.sar_ewss & 0x3FFFFFu;
    start_bit = (sar22 >> 21) & 1u;
    sl_flag   = (sar22 >> 20) & 1u;
    data20    = sar22 & 0xFFFFFu;

    /* EWSS EWM requires Short/Long Message Identifier == 1 (OS SIS ICD Table 63) */
    if (!sl_flag) {
        sv->count = 0;
        return 0;
    }

    if (start_bit) {
        sv->parts[0] = data20;
        sv->last_t   = raw->gal_osnma.time;
        sv->count    = 1;
        return 0;
    }

    if (sv->count <= 0 || sv->count >= EWSS_PARTS) {
        sv->count = 0;
        return 0;
    }
    /* Require consecutive 2 s E1-B nominal pages to keep 1/8..8/8 alignment */
    double dt = timediff(raw->gal_osnma.time, sv->last_t);
    if (dt < 0.5 || dt > 3.5) {
        sv->count = 0;
        return 0;
    }

    sv->parts[sv->count++] = data20;
    sv->last_t = raw->gal_osnma.time;
    if (sv->count < EWSS_PARTS) return 0;

    sv->count = 0;

    /* Verify 20-bit column-wise even-parity LRC across parts (1/8..8/8) */
    for (i = 0; i < EWSS_PARTS; i++) {
        lrc_chk ^= sv->parts[i];
    }
    if ((lrc_chk & 0xFFFFFu) != 0u) {
        trace(2, "gal_ewss: LRC parity failure on E%02d\n", prn);
        return 0;
    }

    /* Pack 8 x 20-bit parts into 160-bit EWM frame (Table 67) */
    for (i = 0; i < EWSS_PARTS; i++) {
        ewss_set_bits(msg160, i * 20, 20, sv->parts[i]);
    }
    /* Message Code bits 61..64 (0-indexed 60..63) must be '0101' for EWSS EWM */
    if (ewss_get_bits(msg160, 60, 4) != EWSS_MSG_CODE) {
        return 0;
    }

    /* Reassemble 122-bit CAMF payload: [4..59] (56b) + [64..119] (56b) + [140..149] (10b) */
    ewss_copy_bits(bits122,   0, msg160,   4, 56);
    ewss_copy_bits(bits122,  56, msg160,  64, 56);
    ewss_copy_bits(bits122, 112, msg160, 140, 10);

    if (!gal_ewss_decode_camf(bits122, &raw->gal_ewss)) return 0;

    raw->gal_ewss.time = raw->gal_osnma.time;
    raw->gal_ewss.sat  = raw->gal_osnma.sat;
    raw->gal_ewss.osnma_auth = (uint8_t)gal_osnma_get_adkd2_auth(
        raw->gal_osnma_ctx, raw->gal_osnma.sat);
    return 1;
}
