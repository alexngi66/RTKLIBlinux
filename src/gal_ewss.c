/*------------------------------------------------------------------------------
* gal_ewss.c : Galileo Emergency Warning Satellite Service (EWSS) / EWM
*              122-bit CAMF payload decoder and point-in-ellipse geo-fencing
*
*          Copyright (C) 2026 RTKLIB-EX-LINUX Contributors
*-----------------------------------------------------------------------------*/
#include "rtklib.h"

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

extern void gal_ewss_free(void *ctx)
{
    if (ctx) free(ctx);
}

/* Decode 122-bit CAMF EWM payload into gal_ewss_alert_t ---------------------*/
extern int gal_ewss_decode_camf(const uint8_t *bits122, gal_ewss_alert_t *alert)
{
    uint32_t lat_raw, lon_raw, a_idx, b_idx, az_idx;

    if (!bits122 || !alert) return 0;

    alert->msg_type  = (uint8_t) ewss_get_bits(bits122,   0,  2);
    alert->country   = (uint16_t)ewss_get_bits(bits122,   2,  9);
    alert->provider  = (uint8_t) ewss_get_bits(bits122,  11,  5);
    alert->category  = (uint8_t) ewss_get_bits(bits122,  16,  7);
    alert->severity  = (uint8_t) ewss_get_bits(bits122,  23,  2);
    alert->onset     = (uint8_t) ewss_get_bits(bits122,  25,  5);
    alert->duration  = (uint8_t) ewss_get_bits(bits122,  30,  3);
    alert->guidance  =           ewss_get_bits(bits122,  33, 19);
    lat_raw          =           ewss_get_bits(bits122,  52, 17);
    lon_raw          =           ewss_get_bits(bits122,  69, 18);
    a_idx            =           ewss_get_bits(bits122,  87,  5);
    b_idx            =           ewss_get_bits(bits122,  92,  5);
    az_idx           =           ewss_get_bits(bits122,  97,  6);
    alert->alert_id  = (uint16_t)ewss_get_bits(bits122, 103, 19);

    alert->lat = -90.0  + (double)lat_raw * (180.0 / 131071.0);
    alert->lon = -180.0 + (double)lon_raw * (360.0 / 262143.0);
    alert->semi_major_km = 0.25 * pow(2.0, (double)a_idx * 0.5);
    alert->semi_minor_km = 0.25 * pow(2.0, (double)b_idx * 0.5);
    if (alert->semi_minor_km > alert->semi_major_km) {
        alert->semi_minor_km = alert->semi_major_km;
    }
    alert->azimuth_deg = (double)az_idx * (180.0 / 64.0);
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
    /* u along semi-major axis (azimuth CW from North), v along semi-minor */
    u =  enu[1] * cos(theta) + enu[0] * sin(theta);
    v = -enu[1] * sin(theta) + enu[0] * cos(theta);

    a_m = alert->semi_major_km * 1000.0;
    b_m = alert->semi_minor_km * 1000.0;
    if (a_m < 1.0) a_m = 1.0;
    if (b_m < 1.0) b_m = 1.0;
    norm_d = (u * u) / (a_m * a_m) + (v * v) / (b_m * b_m);

    alert->in_geofence = (norm_d <= 1.0) ? 1 : 0;
    return alert->in_geofence;
}

/* Process I/NAV word if it carries an EWSS / EWM payload (WT=22) -----------*/
extern int gal_ewss_process(raw_t *raw)
{
    uint8_t bits122[16] = {0};

    if (!raw || !raw->gal_osnma.valid || raw->gal_osnma.wtype != 22) return 0;
    ewss_copy_bits(bits122, 0, raw->gal_osnma.word, 6, 122);
    if (!gal_ewss_decode_camf(bits122, &raw->gal_ewss)) return 0;

    raw->gal_ewss.time = raw->gal_osnma.time;
    raw->gal_ewss.sat  = raw->gal_osnma.sat;
    raw->gal_ewss.osnma_auth = (uint8_t)gal_osnma_get_adkd2_auth(
        raw->gal_osnma_ctx, raw->gal_osnma.sat);
    return 1;
}
