/*------------------------------------------------------------------------------
* gal_has.c : Galileo High Accuracy Service (HAS) E6-B SIS decoder
*
*          Implements vertical Reed-Solomon RS(255,32) over GF(2^8) (0x11D,
*          fcr=1) page reconstruction and MT1 (Mask, Orbit, Clock Full-Set /
*          Sub-Set, and Code Bias) decoding into RTKLIB nav_t.ssr[].
*
* reference :
*     [1] European Union, Galileo High Accuracy Service Signal-in-Space
*         Interface Control Document (HAS SIS ICD), Issue 1.0, May 2022
*
* version : $Revision:$ $Date:$
*-----------------------------------------------------------------------------*/
#include "rtklib.h"

#define HAS_PAGE_LEN    53      /* 424-bit HAS page payload in bytes */
#define HAS_MAX_MS      32      /* max message size in RS pages */
#define HAS_MAX_SYS     4       /* max constellations in MT1 mask */
#define HAS_MAX_SAT_SYS 40      /* max satellites per constellation mask */
#define HAS_MAX_SIG     16      /* max signal mask width */
#define HAS_SLOTS       8       /* concurrent page accumulator slots */
#define HAS_SLOT_TTL    90.0    /* expire slot before 5-bit MID wraps around */

static const double VI_TBL[16] = {
    5, 10, 15, 20, 30, 60, 90, 120, 180, 240, 300, 600, 900, 1800, 3600, 0
};

typedef struct {
    uint8_t valid;
    uint8_t nsys;
    uint8_t gid[HAS_MAX_SYS];
    uint8_t nav_m[HAS_MAX_SYS];
    uint8_t nsat[HAS_MAX_SYS];
    uint8_t nsig[HAS_MAX_SYS];
    uint8_t prn[HAS_MAX_SYS][HAS_MAX_SAT_SYS];
    uint8_t sig_idx[HAS_MAX_SYS][HAS_MAX_SIG];
    uint8_t cell[HAS_MAX_SYS][HAS_MAX_SAT_SYS][HAS_MAX_SIG];
} has_mask_t;

typedef struct {
    uint8_t active;
    uint8_t decoded;
    uint8_t mt;
    uint8_t mid;
    uint8_t ms;
    gtime_t t_first;
    uint8_t pids[HAS_MAX_MS];
    uint8_t pages[HAS_MAX_MS][HAS_PAGE_LEN];
    int npages;
} has_slot_t;

typedef struct {
    has_slot_t slots[HAS_SLOTS];
    has_mask_t masks[32];
} gal_has_ctx_t;

/* GF(2^8) tables & RS(255,32) generator matrix (poly 0x11D, fcr=1) ---------*/
static uint8_t gf_exp[512];
static uint8_t gf_log[256];
static uint8_t G_HAS[255][32];
static int rs_initialized = 0;

static uint8_t gf_mul(uint8_t a, uint8_t b)
{
    if (!a || !b) return 0;
    return gf_exp[gf_log[a] + gf_log[b]];
}

static uint8_t gf_div(uint8_t a, uint8_t b)
{
    if (!a) return 0;
    if (!b) return 0;
    return gf_exp[(gf_log[a] - gf_log[b] + 255) % 255];
}

static void init_rs_tables(void)
{
    uint8_t g[224] = {0};
    int i, j, k, x = 1;

    if (rs_initialized) return;

    for (i = 0; i < 255; i++) {
        gf_exp[i] = (uint8_t)x;
        gf_log[x] = (uint8_t)i;
        x <<= 1;
        if (x & 0x100) x ^= 0x11D;
    }
    for (i = 255; i < 512; i++) {
        gf_exp[i] = gf_exp[i - 255];
    }

    /* generator poly g(x) = prod_{i=1..223} (x - alpha^i), highest degree first */
    g[0] = 1;
    for (i = 1; i <= 223; i++) {
        uint8_t a = gf_exp[i % 255];
        for (k = i; k >= 1; k--) {
            g[k] ^= gf_mul(g[k - 1], a);
        }
    }

    /* systematic encoding matrix G_HAS[255][32] */
    memset(G_HAS, 0, sizeof(G_HAS));
    for (k = 0; k < 32; k++) {
        uint8_t rem[255] = {0};
        rem[k] = 1;
        for (i = 0; i < 32; i++) {
            uint8_t coef = rem[i];
            if (coef) {
                for (j = 0; j < 224; j++) {
                    rem[i + j] ^= gf_mul(coef, g[j]);
                }
            }
        }
        G_HAS[k][k] = 1;
        for (j = 0; j < 223; j++) {
            G_HAS[32 + j][k] = rem[32 + j];
        }
    }
    rs_initialized = 1;
}

/* Reconstruct message of ms*53 bytes from ms unique RS-encoded pages --------*/
static int rs_reconstruct(const has_slot_t *slot, uint8_t *out_msg)
{
    uint8_t M[HAS_MAX_MS][HAS_MAX_MS];
    uint8_t Y[HAS_MAX_MS][HAS_PAGE_LEN];
    int ms = slot->ms;
    int r, c, rr, piv;

    init_rs_tables();
    if (ms <= 0 || ms > HAS_MAX_MS || slot->npages < ms) return 0;

    for (r = 0; r < ms; r++) {
        int pid = slot->pids[r];
        if (pid < 1 || pid > 255) return 0;
        for (c = 0; c < ms; c++) M[r][c] = G_HAS[pid - 1][c];
        memcpy(Y[r], slot->pages[r], HAS_PAGE_LEN);
    }

    for (r = 0; r < ms; r++) {
        uint8_t inv;
        for (piv = r; piv < ms; piv++) {
            if (M[piv][r] != 0) break;
        }
        if (piv == ms) return 0;
        if (piv != r) {
            for (c = 0; c < ms; c++) {
                uint8_t t = M[r][c]; M[r][c] = M[piv][c]; M[piv][c] = t;
            }
            for (c = 0; c < HAS_PAGE_LEN; c++) {
                uint8_t t = Y[r][c]; Y[r][c] = Y[piv][c]; Y[piv][c] = t;
            }
        }
        inv = gf_div(1, M[r][r]);
        for (c = 0; c < ms; c++) M[r][c] = gf_mul(M[r][c], inv);
        for (c = 0; c < HAS_PAGE_LEN; c++) Y[r][c] = gf_mul(Y[r][c], inv);

        for (rr = 0; rr < ms; rr++) {
            if (rr != r && M[rr][r] != 0) {
                uint8_t fac = M[rr][r];
                for (c = 0; c < ms; c++) M[rr][c] ^= gf_mul(fac, M[r][c]);
                for (c = 0; c < HAS_PAGE_LEN; c++) Y[rr][c] ^= gf_mul(fac, Y[r][c]);
            }
        }
    }

    for (r = 0; r < ms; r++) {
        memcpy(out_msg + r * HAS_PAGE_LEN, Y[r], HAS_PAGE_LEN);
    }
    return 1;
}

/* Resolve 12-bit Time-of-Hour (0..3599s) against current receiver time ------*/
static gtime_t resolve_toh(gtime_t ref, int toh)
{
    int week;
    double tow = time2gpst(ref, &week);
    double hr = floor(tow / 3600.0) * 3600.0;
    gtime_t t = gpst2time(week, hr + (double)toh);
    double dt = timediff(t, ref);
    if      (dt >  1800.0) t = timeadd(t, -3600.0);
    else if (dt < -1800.0) t = timeadd(t,  3600.0);
    return t;
}

static int has_gid_to_sys(int gid)
{
    switch (gid) {
        case 0: return SYS_GPS;
        case 2: return SYS_GAL;
        default: return 0;
    }
}

/* Map HAS SIS ICD Table 20 signal index to RTKLIB primary & combined codes --*/
static void has_sig_to_codes(int gid, int sig_idx, uint8_t *prim, uint8_t *comb)
{
    *prim = CODE_NONE;
    *comb = CODE_NONE;
    if (gid == 0) { /* GPS */
        switch (sig_idx) {
            case  0: *prim = CODE_L1C; break;
            case  1: *prim = CODE_L1S; *comb = CODE_L1X; break;
            case  2: *prim = CODE_L1L; *comb = CODE_L1X; break;
            case  3: *prim = CODE_L1X; break;
            case  5: *prim = CODE_L2S; *comb = CODE_L2X; break;
            case  7: *prim = CODE_L2L; *comb = CODE_L2X; break;
            case  8: *prim = CODE_L2X; *comb = CODE_L2S; break;
            case  9: *prim = CODE_L2P; *comb = CODE_L2W; break;
            case 10: *prim = CODE_L5I; *comb = CODE_L5X; break;
            case 11: *prim = CODE_L5Q; *comb = CODE_L5X; break;
            case 12: *prim = CODE_L5X; break;
        }
    }
    else if (gid == 2) { /* Galileo */
        switch (sig_idx) {
            case  0: *prim = CODE_L1B; *comb = CODE_L1X; break;
            case  1: *prim = CODE_L1C; *comb = CODE_L1X; break;
            case  2: *prim = CODE_L1X; *comb = CODE_L1B; break;
            case  3: *prim = CODE_L5I; *comb = CODE_L5X; break;
            case  4: *prim = CODE_L5Q; *comb = CODE_L5X; break;
            case  5: *prim = CODE_L5X; *comb = CODE_L5I; break;
            case  6: *prim = CODE_L7I; *comb = CODE_L7X; break;
            case  7: *prim = CODE_L7Q; *comb = CODE_L7X; break;
            case  8: *prim = CODE_L7X; *comb = CODE_L7I; break;
            case 12: *prim = CODE_L6B; *comb = CODE_L6X; break;
            case 13: *prim = CODE_L6C; *comb = CODE_L6X; break;
            case 14: *prim = CODE_L6X; *comb = CODE_L6B; break;
        }
    }
}

/* Parse MT1 payload into raw->nav.ssr[] -------------------------------------*/
static int parse_mt1(raw_t *raw, gal_has_ctx_t *ctx, const uint8_t *msg,
                     int ms_bytes)
{
    int nbits = ms_bytes * 8;
    int pos = 0;
    int toh, f_mask, f_orb, f_clkf, f_clks, f_cb, f_pb, mask_id, iod_set;
    int g, s, c, updated = 0;
    uint8_t touched[MAXSAT] = {0};
    has_mask_t *mask;
    gtime_t t_has;

    if (nbits < 32) return 0;
    toh     = (int)getbitu(msg, pos, 12); pos += 12;
    f_mask  = (int)getbitu(msg, pos,  1); pos +=  1;
    f_orb   = (int)getbitu(msg, pos,  1); pos +=  1;
    f_clkf  = (int)getbitu(msg, pos,  1); pos +=  1;
    f_clks  = (int)getbitu(msg, pos,  1); pos +=  1;
    f_cb    = (int)getbitu(msg, pos,  1); pos +=  1;
    f_pb    = (int)getbitu(msg, pos,  1); pos +=  1;
    pos    += 4; /* reserved */
    mask_id = (int)getbitu(msg, pos,  5); pos +=  5;
    iod_set = (int)getbitu(msg, pos,  5); pos +=  5;

    t_has = resolve_toh(raw->time, toh);
    mask = &ctx->masks[mask_id];

    if (f_mask) {
        has_mask_t nm;
        int nsys;
        memset(&nm, 0, sizeof(nm));
        if (pos + 4 > nbits) return 0;
        nsys = (int)getbitu(msg, pos, 4); pos += 4;
        if (nsys <= 0 || nsys > HAS_MAX_SYS) {
            trace(2, "gal_has: invalid nsys=%d\n", nsys);
            return 0;
        }
        nm.nsys = (uint8_t)nsys;
        for (g = 0; g < nsys; g++) {
            uint64_t satm_hi, satm_lo;
            uint32_t sigm;
            int gid, cma, nav_m, k, ns = 0, ng = 0;
            if (pos + 61 > nbits) return 0;
            gid     = (int)getbitu(msg, pos, 4); pos += 4;
            satm_hi = (uint64_t)getbitu(msg, pos, 8); pos += 8;
            satm_lo = (uint64_t)getbitu(msg, pos, 32); pos += 32;
            sigm    = getbitu(msg, pos, 16); pos += 16;
            cma     = (int)getbitu(msg, pos, 1); pos += 1;

            nm.gid[g] = (uint8_t)gid;
            for (k = 0; k < 40; k++) {
                int bit = (k < 8) ? (int)((satm_hi >> (7 - k)) & 1ULL)
                                  : (int)((satm_lo >> (39 - k)) & 1ULL);
                if (bit && ns < HAS_MAX_SAT_SYS) {
                    nm.prn[g][ns++] = (uint8_t)(k + 1);
                }
            }
            for (k = 0; k < 16; k++) {
                if ((sigm >> (15 - k)) & 1U) {
                    nm.sig_idx[g][ng++] = (uint8_t)k;
                }
            }
            nm.nsat[g] = (uint8_t)ns;
            nm.nsig[g] = (uint8_t)ng;
            if (pos + (cma ? ns * ng : 0) + 3 > nbits) return 0;
            for (s = 0; s < ns; s++) {
                for (c = 0; c < ng; c++) {
                    nm.cell[g][s][c] = cma ? (uint8_t)getbitu(msg, pos++, 1) : 1;
                }
            }
            nav_m = (int)getbitu(msg, pos, 3); pos += 3;
            nm.nav_m[g] = (uint8_t)nav_m;
        }
        if (pos + 6 > nbits) return 0;
        pos += 6; /* reserved */
        nm.valid = 1;
        *mask = nm;
    }

    if (!mask->valid) {
        trace(3, "gal_has: waiting for MaskID=%d before decoding MT1 body\n", mask_id);
        return 0;
    }

    if (f_orb) {
        double vi_orb;
        if (pos + 4 > nbits) return 0;
        vi_orb = VI_TBL[getbitu(msg, pos, 4)]; pos += 4;
        for (g = 0; g < mask->nsys; g++) {
            int sys = has_gid_to_sys(mask->gid[g]);
            int iod_bits = (mask->gid[g] == 2) ? 10 : 8;
            for (s = 0; s < mask->nsat[g]; s++) {
                int iod, dr, di, dc, sat;
                if (pos + iod_bits + 37 > nbits) return 0;
                iod = (int)getbitu(msg, pos, iod_bits); pos += iod_bits;
                dr  = getbits(msg, pos, 13); pos += 13;
                di  = getbits(msg, pos, 12); pos += 12;
                dc  = getbits(msg, pos, 12); pos += 12;
                if (!sys || !(sat = satno(sys, mask->prn[g][s]))) continue;
                ssr_t *ssr = &raw->nav.ssr[sat - 1];
                if (dr == -4096 || di == -2048 || dc == -2048) {
                    ssr->t0[0].time = 0;
                    continue;
                }
                /* Negate HAS additive NTW orbit delta for RTKLIB satpos_ssr() subtraction */
                ssr->deph[0]  = -dr * 0.0025;
                ssr->deph[1]  = -di * 0.008;
                ssr->deph[2]  = -dc * 0.008;
                ssr->ddeph[0] = ssr->ddeph[1] = ssr->ddeph[2] = 0.0;
                ssr->iode     = iod;
                ssr->t0[0]    = t_has;
                ssr->udi[0]   = vi_orb;
                ssr->iod[0]   = iod_set & 0x0F;
                ssr->ura      = 10;
                ssr->refd     = 0;
                touched[sat - 1] = 1;
            }
        }
    }

    if (f_clkf) {
        double vi_clk;
        int dcm[HAS_MAX_SYS];
        if (pos + 4 + 2 * mask->nsys > nbits) return 0;
        vi_clk = VI_TBL[getbitu(msg, pos, 4)]; pos += 4;
        for (g = 0; g < mask->nsys; g++) {
            dcm[g] = (int)getbitu(msg, pos, 2) + 1; pos += 2;
        }
        for (g = 0; g < mask->nsys; g++) {
            int sys = has_gid_to_sys(mask->gid[g]);
            for (s = 0; s < mask->nsat[g]; s++) {
                int dc0, sat;
                if (pos + 13 > nbits) return 0;
                dc0 = getbits(msg, pos, 13); pos += 13;
                if (!sys || !(sat = satno(sys, mask->prn[g][s]))) continue;
                ssr_t *ssr = &raw->nav.ssr[sat - 1];
                if (dc0 == -4096 || dc0 == -4095) {
                    ssr->t0[1].time = 0;
                    ssr->dclk[0] = 0.0;
                    continue;
                }
                ssr->dclk[0] = dc0 * 0.0025 * (double)dcm[g];
                ssr->dclk[1] = ssr->dclk[2] = 0.0;
                ssr->t0[1]   = t_has;
                ssr->udi[1]  = vi_clk;
                ssr->iod[1]  = iod_set & 0x0F;
                touched[sat - 1] = 1;
            }
        }
    }

    if (f_clks) {
        double vi_clks;
        int nsys_s;
        if (pos + 6 > nbits) return 0;
        vi_clks = VI_TBL[getbitu(msg, pos, 4)]; pos += 4;
        nsys_s  = (int)getbitu(msg, pos, 2); pos += 2;
        for (int gs = 0; gs < nsys_s; gs++) {
            int gid, dcm_s, gm = -1, ns;
            uint8_t sub_idx[HAS_MAX_SAT_SYS];
            int nsub = 0;
            if (pos + 6 > nbits) return 0;
            gid   = (int)getbitu(msg, pos, 4); pos += 4;
            dcm_s = (int)getbitu(msg, pos, 2) + 1; pos += 2;
            for (g = 0; g < mask->nsys; g++) {
                if (mask->gid[g] == gid) { gm = g; break; }
            }
            if (gm < 0) return 0;
            ns = mask->nsat[gm];
            if (pos + ns > nbits) return 0;
            for (s = 0; s < ns; s++) {
                if (getbitu(msg, pos++, 1)) sub_idx[nsub++] = mask->prn[gm][s];
            }
            if (pos + nsub * 13 > nbits) return 0;
            for (s = 0; s < nsub; s++) {
                int dc0 = getbits(msg, pos, 13); pos += 13;
                int sys = has_gid_to_sys(gid);
                int sat = sys ? satno(sys, sub_idx[s]) : 0;
                if (!sat) continue;
                ssr_t *ssr = &raw->nav.ssr[sat - 1];
                if (dc0 == -4096 || dc0 == -4095) {
                    ssr->t0[1].time = 0;
                    ssr->dclk[0] = 0.0;
                    continue;
                }
                ssr->dclk[0] = dc0 * 0.0025 * (double)dcm_s;
                ssr->dclk[1] = ssr->dclk[2] = 0.0;
                ssr->t0[1]   = t_has;
                ssr->udi[1]  = vi_clks;
                ssr->iod[1]  = iod_set & 0x0F;
                touched[sat - 1] = 1;
            }
        }
    }

    if (f_cb) {
        double vi_cb;
        if (pos + 4 > nbits) return 0;
        vi_cb = VI_TBL[getbitu(msg, pos, 4)]; pos += 4;
        for (g = 0; g < mask->nsys; g++) {
            int sys = has_gid_to_sys(mask->gid[g]);
            for (s = 0; s < mask->nsat[g]; s++) {
                int sat = sys ? satno(sys, mask->prn[g][s]) : 0;
                ssr_t *ssr = sat ? &raw->nav.ssr[sat - 1] : NULL;
                int has_any = 0;
                if (ssr) memset(ssr->cbias, 0, sizeof(ssr->cbias));
                for (c = 0; c < mask->nsig[g]; c++) {
                    int cb;
                    if (!mask->cell[g][s][c]) continue;
                    if (pos + 11 > nbits) return 0;
                    cb = getbits(msg, pos, 11); pos += 11;
                    if (!ssr || cb == -1024) continue;
                    uint8_t prim = CODE_NONE, comb = CODE_NONE;
                    /* Negate HAS additive code bias so ppp.c (P - cbias) subtracts cleanly */
                    float bval = -(float)(cb * 0.02);
                    has_sig_to_codes(mask->gid[g], mask->sig_idx[g][c], &prim, &comb);
                    if (prim != CODE_NONE) {
                        ssr->cbias[prim - 1] = bval;
                        has_any = 1;
                    }
                    if (comb != CODE_NONE && ssr->cbias[comb - 1] == 0.0f) {
                        ssr->cbias[comb - 1] = bval;
                    }
                }
                if (ssr && has_any) {
                    ssr->t0[4]  = t_has;
                    ssr->udi[4] = vi_cb;
                    ssr->iod[4] = iod_set & 0x0F;
                    touched[sat - 1] = 1;
                }
            }
        }
    }

    (void)f_pb; /* Phase bias block reserved for future SL2 / HAS extensions */

    for (s = 0; s < MAXSAT; s++) {
        if (!touched[s]) continue;
        ssr_t *ssr = &raw->nav.ssr[s];
        if (ssr->t0[0].time && ssr->t0[1].time && ssr->iod[0] == ssr->iod[1]) {
            ssr->update = 1;
            updated = 1;
        }
    }
    raw->has_msg_cnt++;
    trace(3, "gal_has: decoded MT1 maskID=%d iod=%d toh=%d (M%dO%dCf%dCs%dCb%d) upd=%d\n",
          mask_id, iod_set, toh, f_mask, f_orb, f_clkf, f_clks, f_cb, updated);
    return updated ? 10 : 0;
}

extern void gal_has_free(void *ctx)
{
    free(ctx);
}

/* Accumulate CRC-valid E6-B HAS page (raw->gal_has) and decode on MS pages --*/
extern int gal_has_decode_page(raw_t *raw)
{
    gal_has_ctx_t *ctx;
    gal_has_page_t *p;
    has_slot_t *slot = NULL;
    uint8_t msg[HAS_MAX_MS * HAS_PAGE_LEN];
    int ms, i, oldest = 0;

    if (!raw || !raw->gal_has.valid) return 0;
    p = &raw->gal_has;

    /* Operational HAS MT1 only (skip dummy/alert/test MT=0/2/3 or PID=0) */
    if (p->status != 1 || p->mt != 1 || p->pid == 0) return 0;

    ms = (int)p->ms + 1;
    if (ms < 1 || ms > HAS_MAX_MS) return 0;

    if (!raw->gal_has_ctx) {
        raw->gal_has_ctx = calloc(1, sizeof(gal_has_ctx_t));
        if (!raw->gal_has_ctx) return 0;
    }
    ctx = (gal_has_ctx_t *)raw->gal_has_ctx;

    /* Locate existing slot or retire stale (> 90s) slot */
    for (i = 0; i < HAS_SLOTS; i++) {
        has_slot_t *s = &ctx->slots[i];
        if (s->active && fabs(timediff(raw->time, s->t_first)) > HAS_SLOT_TTL) {
            s->active = 0;
        }
        if (s->active && s->mt == p->mt && s->mid == p->mid && s->ms == ms) {
            slot = s;
            break;
        }
    }
    if (!slot) {
        for (i = 0; i < HAS_SLOTS; i++) {
            if (!ctx->slots[i].active) { slot = &ctx->slots[i]; break; }
            if (timediff(ctx->slots[i].t_first, ctx->slots[oldest].t_first) < 0.0) {
                oldest = i;
            }
        }
        if (!slot) slot = &ctx->slots[oldest];
        memset(slot, 0, sizeof(*slot));
        slot->active  = 1;
        slot->mt      = p->mt;
        slot->mid     = p->mid;
        slot->ms      = (uint8_t)ms;
        slot->t_first = raw->time;
    }

    if (slot->decoded) return 0;

    /* Deduplicate PID */
    for (i = 0; i < slot->npages; i++) {
        if (slot->pids[i] == p->pid) return 0;
    }
    if (slot->npages < HAS_MAX_MS) {
        slot->pids[slot->npages] = p->pid;
        memcpy(slot->pages[slot->npages], p->page, HAS_PAGE_LEN);
        slot->npages++;
    }
    if (slot->npages < ms) return 0;

    if (!rs_reconstruct(slot, msg)) {
        return 0;
    }
    slot->decoded = 1;
    return parse_mt1(raw, ctx, msg, ms * HAS_PAGE_LEN);
}
