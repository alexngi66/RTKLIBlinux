/*------------------------------------------------------------------------------
* gal_osnma.c : Galileo OSNMA (Open Service Navigation Message Authentication)
*               SIS ICD v1.1 native C99 engine
*
*          Copyright (C) 2026 RTKLIB-EX-LINUX Contributors
*
* references :
*     [1] European Union, Galileo OSNMA Signal-in-Space Interface Control
*         Document (SIS ICD), Issue 1.1, October 2023.
*-----------------------------------------------------------------------------*/
#include "rtklib.h"
#include <openssl/evp.h>
#include <openssl/ec.h>
#include <openssl/ecdsa.h>
#include <openssl/hmac.h>
#include <openssl/bn.h>
#include <openssl/obj_mac.h>
#include <ctype.h>

#define OSNMA_MAX_GAL    36     /* max Galileo PRNs (E01..E36) */
#define OSNMA_PAGES_SF   15     /* 15 nominal pages per 30s subframe */
#define OSNMA_HIST_SF    12     /* keep 12 subframes (360s) for ADKD=12 */
#define OSNMA_MAX_PK     16     /* max stored public keys (PKID 0..15) */
#define OSNMA_MAX_DSM_B  16     /* max 104-bit DSM blocks */

/* key sizes in bits indexed by 4-bit KS field */
static const int ks_bits_tbl[16] = {
    96, 104, 112, 120, 128, 160, 192, 224, 256, 0, 0, 0, 0, 0, 0, 0
};
/* tag sizes in bits indexed by 4-bit TS field */
static const int ts_bits_tbl[16] = {
    0, 0, 0, 0, 0, 20, 24, 28, 32, 40, 0, 0, 0, 0, 0, 0
};

typedef struct {
    uint32_t sf_idx;                        /* GST subframe index (sec/30) */
    uint16_t page_mask;                     /* bitmask of 15 pages */
    uint8_t  hkroot[15];                    /* 120-bit HKROOT */
    uint8_t  mack[60];                      /* 480-bit MACK */
    uint8_t  words[16][16];                 /* I/NAV word types 0..15 (128b each) */
    uint16_t word_mask;                     /* bitmask of word types 0..15 */
    uint8_t  ewm_bits[16];                  /* 122-bit EWM payload if received */
    uint8_t  ewm_valid;                     /* 1 if EWM received in this sf */
} osnma_sf_t;

typedef struct {
    uint8_t  active;
    uint8_t  dsm_id;
    uint8_t  nb_blocks;
    uint16_t blk_mask;
    uint8_t  data[OSNMA_MAX_DSM_B * 13];    /* 104 bits = 13 bytes per block */
} osnma_dsm_asm_t;

typedef struct {
    uint8_t valid;
    uint8_t pktype;                         /* 1: P-256, 3: P-521 */
    uint8_t key[68];                        /* compressed EC point */
    int     key_len;
} osnma_pubkey_t;

typedef struct {
    /* Merkle root & public keys */
    uint8_t        merkle_root[32];
    uint8_t        merkle_root_set;
    osnma_pubkey_t pubkeys[OSNMA_MAX_PK];

    /* DSM-KROOT state */
    uint8_t  kroot_valid;
    uint8_t  cid;
    uint8_t  hf;                            /* 0: SHA-256, 2: SHA3-256 */
    uint8_t  mf;                            /* 0: HMAC-SHA-256, 1: CMAC-AES */
    int      ks_bits;                       /* TESLA key size (bits) */
    int      ts_bits;                       /* Tag size (bits) */
    uint8_t  maclt;
    uint16_t wn_k;
    uint8_t  towh_k;
    uint8_t  alpha[6];                      /* 48-bit chain salt */
    uint8_t  kroot[32];                     /* up to 256-bit root key */
    uint32_t kroot_sf;                      /* subframe index of KROOT */

    /* Cached latest verified TESLA key for fast walkback */
    uint8_t  k_cached[32];
    uint32_t k_cached_sf;
    uint8_t  k_cached_valid;

    /* DSM assemblers */
    osnma_dsm_asm_t dsm_pkr;
    osnma_dsm_asm_t dsm_kroot;

    /* Per-satellite subframe history */
    osnma_sf_t sf_hist[OSNMA_MAX_GAL][OSNMA_HIST_SF];
    int        sf_head[OSNMA_MAX_GAL];
    uint8_t    sat_auth[MAXSAT];
    uint8_t    adkd2_auth[MAXSAT];
    uint8_t    fail_cnt[MAXSAT];
    uint32_t   verified_tags;
    uint32_t   failed_tags;
} gal_osnma_ctx_t;

/* Bit-extraction helper for big-endian byte arrays -------------------------*/
static uint32_t get_bits(const uint8_t *buf, int pos, int len)
{
    uint32_t bits = 0;
    int i;
    for (i = 0; i < len; i++) {
        int p = pos + i;
        bits = (bits << 1) | ((buf[p >> 3] >> (7 - (p & 7))) & 1u);
    }
    return bits;
}

static void set_bits(uint8_t *buf, int pos, int len, uint32_t val)
{
    int i;
    for (i = 0; i < len; i++) {
        int p = pos + i;
        uint8_t bit = (uint8_t)((val >> (len - 1 - i)) & 1u);
        if (bit) buf[p >> 3] |= (uint8_t)(1u << (7 - (p & 7)));
        else     buf[p >> 3] &= (uint8_t)~(1u << (7 - (p & 7)));
    }
}

static void copy_bits(uint8_t *dst, int dst_pos, const uint8_t *src, int src_pos, int len)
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

/* OpenSSL crypto wrappers --------------------------------------------------*/
static int osnma_sha256(const uint8_t *in, size_t len, uint8_t *out32)
{
    unsigned int olen = 0;
    EVP_MD_CTX *md = EVP_MD_CTX_new();
    int ok = 0;
    if (!md) return 0;
    if (EVP_DigestInit_ex(md, EVP_sha256(), NULL) == 1 &&
        EVP_DigestUpdate(md, in, len) == 1 &&
        EVP_DigestFinal_ex(md, out32, &olen) == 1) {
        ok = 1;
    }
    EVP_MD_CTX_free(md);
    return ok;
}

static int osnma_sha3_256(const uint8_t *in, size_t len, uint8_t *out32)
{
    unsigned int olen = 0;
    const EVP_MD *alg = EVP_sha3_256();
    EVP_MD_CTX *md;
    int ok = 0;
    if (!alg) return osnma_sha256(in, len, out32);
    md = EVP_MD_CTX_new();
    if (!md) return 0;
    if (EVP_DigestInit_ex(md, alg, NULL) == 1 &&
        EVP_DigestUpdate(md, in, len) == 1 &&
        EVP_DigestFinal_ex(md, out32, &olen) == 1) {
        ok = 1;
    }
    EVP_MD_CTX_free(md);
    return ok;
}

static int osnma_hash(uint8_t hf, const uint8_t *in, size_t len, uint8_t *out32)
{
    if (hf == 2) return osnma_sha3_256(in, len, out32);
    return osnma_sha256(in, len, out32);
}

static int osnma_mac(uint8_t mf, const uint8_t *key, int klen_bytes,
                     const uint8_t *data, size_t dlen, uint8_t *out32)
{
    if (mf == 1) {
        /* CMAC-AES-128 */
        EVP_MAC *mac = EVP_MAC_fetch(NULL, "CMAC", NULL);
        EVP_MAC_CTX *ctx = NULL;
        OSSL_PARAM params[2];
        char cipher[] = "AES-128-CBC";
        size_t olen = 0;
        int ok = 0;
        if (!mac) return 0;
        ctx = EVP_MAC_CTX_new(mac);
        if (ctx) {
            params[0] = OSSL_PARAM_construct_utf8_string("cipher", cipher, 0);
            params[1] = OSSL_PARAM_construct_end();
            memset(out32, 0, 32);
            if (EVP_MAC_init(ctx, key, (size_t)klen_bytes, params) == 1 &&
                EVP_MAC_update(ctx, data, dlen) == 1 &&
                EVP_MAC_final(ctx, out32, &olen, 32) == 1) {
                ok = 1;
            }
            EVP_MAC_CTX_free(ctx);
        }
        EVP_MAC_free(mac);
        return ok;
    }
    else {
        unsigned int olen = 0;
        if (!HMAC(EVP_sha256(), key, klen_bytes, data, dlen, out32, &olen)) {
            return 0;
        }
        return 1;
    }
}

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
static int osnma_ecdsa_verify(uint8_t pktype, const uint8_t *pk, int pklen,
                              const uint8_t *msg, size_t mlen,
                              const uint8_t *sig_r, const uint8_t *sig_s, int rs_len)
{
    int nid = (pktype == 3) ? NID_secp521r1 : NID_X9_62_prime256v1;
    const EVP_MD *md_alg = (pktype == 3) ? EVP_sha512() : EVP_sha256();
    EC_KEY *eckey = NULL;
    ECDSA_SIG *sig = NULL;
    BIGNUM *br = NULL, *bs = NULL;
    uint8_t digest[64];
    unsigned int dlen = 0;
    EVP_MD_CTX *mctx = NULL;
    int ok = 0;

    eckey = EC_KEY_new_by_curve_name(nid);
    if (!eckey) goto cleanup;
    if (EC_KEY_oct2key(eckey, pk, (size_t)pklen, NULL) != 1) goto cleanup;

    mctx = EVP_MD_CTX_new();
    if (!mctx) goto cleanup;
    if (EVP_DigestInit_ex(mctx, md_alg, NULL) != 1 ||
        EVP_DigestUpdate(mctx, msg, mlen) != 1 ||
        EVP_DigestFinal_ex(mctx, digest, &dlen) != 1) {
        goto cleanup;
    }

    sig = ECDSA_SIG_new();
    br = BN_bin2bn(sig_r, rs_len, NULL);
    bs = BN_bin2bn(sig_s, rs_len, NULL);
    if (!sig || !br || !bs || ECDSA_SIG_set0(sig, br, bs) != 1) goto cleanup;
    br = bs = NULL; /* owned by sig */

    if (ECDSA_do_verify(digest, (int)dlen, sig, eckey) == 1) {
        ok = 1;
    }

cleanup:
    if (br) BN_free(br);
    if (bs) BN_free(bs);
    if (sig) ECDSA_SIG_free(sig);
    if (mctx) EVP_MD_CTX_free(mctx);
    if (eckey) EC_KEY_free(eckey);
    return ok;
}
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

/* Public API: free, root/pubkey setup --------------------------------------*/
extern void gal_osnma_free(void *ctx)
{
    if (ctx) free(ctx);
}

extern int gal_osnma_set_merkle_root(void *ctx_in, const uint8_t *root, int len)
{
    gal_osnma_ctx_t *ctx = (gal_osnma_ctx_t *)ctx_in;
    if (!ctx || !root || len != 32) return 0;
    memcpy(ctx->merkle_root, root, 32);
    ctx->merkle_root_set = 1;
    return 1;
}

extern int gal_osnma_set_pubkey(void *ctx_in, int pkid, int pktype,
                                const uint8_t *pk, int pklen)
{
    gal_osnma_ctx_t *ctx = (gal_osnma_ctx_t *)ctx_in;
    if (!ctx || pkid < 0 || pkid >= OSNMA_MAX_PK || !pk) return 0;
    if (pklen <= 0 || pklen > (int)sizeof(ctx->pubkeys[pkid].key)) return 0;
    ctx->pubkeys[pkid].valid = 1;
    ctx->pubkeys[pkid].pktype = (uint8_t)pktype;
    memcpy(ctx->pubkeys[pkid].key, pk, (size_t)pklen);
    ctx->pubkeys[pkid].key_len = pklen;
    return 1;
}

static int hex2bytes(const char *hex, uint8_t *out, int max_bytes)
{
    int n = 0;
    while (*hex && n < max_bytes) {
        while (*hex && !isxdigit((unsigned char)*hex)) hex++;
        if (!hex[0] || !hex[1]) break;
        unsigned int v = 0;
        if (sscanf(hex, "%2x", &v) != 1) break;
        out[n++] = (uint8_t)v;
        hex += 2;
    }
    return n;
}

extern int gal_osnma_load_xml(void *ctx_in, const char *path)
{
    gal_osnma_ctx_t *ctx = (gal_osnma_ctx_t *)ctx_in;
    FILE *fp;
    char line[1024];
    int loaded = 0;

    if (!ctx || !path || !path[0]) return 0;
    if (!(fp = fopen(path, "r"))) return 0;

    while (fgets(line, sizeof(line), fp)) {
        char *p;
        if ((p = strstr(line, "<MerkleTreeRoot>")) != NULL ||
            (p = strstr(line, "<root>")) != NULL) {
            char *gt = strchr(p, '>');
            if (gt) {
                uint8_t root[32];
                if (hex2bytes(gt + 1, root, 32) == 32) {
                    gal_osnma_set_merkle_root(ctx, root, 32);
                    loaded = 1;
                }
            }
        }
        else if ((p = strstr(line, "<point>")) != NULL ||
                 (p = strstr(line, "<PublicKey>")) != NULL) {
            char *gt = strchr(p, '>');
            if (gt) {
                uint8_t pk[68];
                int n = hex2bytes(gt + 1, pk, 68);
                if (n == 33 || n == 67) {
                    int pktype = (n == 67) ? 3 : 1;
                    gal_osnma_set_pubkey(ctx, 1, pktype, pk, n);
                    loaded = 1;
                }
            }
        }
    }
    fclose(fp);
    return loaded;
}

extern int gal_osnma_get_sat_auth(const void *ctx_in, int sat)
{
    const gal_osnma_ctx_t *ctx = (const gal_osnma_ctx_t *)ctx_in;
    if (!ctx || sat <= 0 || sat > MAXSAT) return AUTH_NONE;
    return ctx->sat_auth[sat - 1];
}

extern int gal_osnma_get_adkd2_auth(const void *ctx_in, int sat)
{
    const gal_osnma_ctx_t *ctx = (const gal_osnma_ctx_t *)ctx_in;
    if (!ctx || sat <= 0 || sat > MAXSAT) return AUTH_NONE;
    return ctx->adkd2_auth[sat - 1];
}

/* Process completed DSM-PKR message ----------------------------------------*/
static int process_dsm_pkr(gal_osnma_ctx_t *ctx, const uint8_t *buf)
{
    uint8_t mid = (uint8_t)get_bits(buf, 4, 4);
    int pos = 8;
    uint8_t itn[4][32];
    uint8_t npkid, npkt;
    int pklen_bits, pklen_bytes, i;
    uint8_t leaf_in[70];
    uint8_t cur_hash[32], cat[64];

    for (i = 0; i < 4; i++) {
        copy_bits(itn[i], 0, buf, pos, 256);
        pos += 256;
    }
    npkid = (uint8_t)get_bits(buf, pos, 4); pos += 4;
    npkt  = (uint8_t)get_bits(buf, pos, 4); pos += 4;
    pklen_bits = (npkt == 3) ? 536 : 264;
    pklen_bytes = pklen_bits / 8;

    memset(leaf_in, 0, sizeof(leaf_in));
    leaf_in[0] = (uint8_t)((npkid << 4) | (npkt & 0x0F));
    copy_bits(leaf_in + 1, 0, buf, pos, pklen_bits);

    if (!ctx->merkle_root_set) {
        return 0;
    }
    if (!osnma_sha256(leaf_in, (size_t)(1 + pklen_bytes), cur_hash)) return 0;

    for (i = 0; i < 4; i++) {
        if ((mid >> i) & 1u) {
            memcpy(cat, itn[i], 32);
            memcpy(cat + 32, cur_hash, 32);
        }
        else {
            memcpy(cat, cur_hash, 32);
            memcpy(cat + 32, itn[i], 32);
        }
        if (!osnma_sha256(cat, 64, cur_hash)) return 0;
    }
    if (memcmp(cur_hash, ctx->merkle_root, 32) != 0) {
        trace(2, "gal_osnma: DSM-PKR Merkle root mismatch (npkid=%d)\n", npkid);
        return 0;
    }
    gal_osnma_set_pubkey(ctx, npkid, npkt, leaf_in + 1, pklen_bytes);
    trace(3, "gal_osnma: DSM-PKR verified new pubkey npkid=%d type=%d\n", npkid, npkt);
    return 1;
}

/* Process completed DSM-KROOT message --------------------------------------*/
static int process_dsm_kroot(gal_osnma_ctx_t *ctx, uint8_t nma_hdr, const uint8_t *buf)
{
    uint8_t pkid   = (uint8_t)get_bits(buf, 4, 4);
    uint8_t cidkr  = (uint8_t)get_bits(buf, 8, 2);
    uint8_t hf     = (uint8_t)get_bits(buf, 12, 2);
    uint8_t mf     = (uint8_t)get_bits(buf, 14, 2);
    uint8_t ks_i   = (uint8_t)get_bits(buf, 16, 4);
    uint8_t ts_i   = (uint8_t)get_bits(buf, 20, 4);
    uint8_t maclt  = (uint8_t)get_bits(buf, 24, 8);
    uint16_t wn_k  = (uint16_t)get_bits(buf, 36, 12);
    uint8_t towh_k = (uint8_t)get_bits(buf, 48, 8);
    int ks_bits    = ks_bits_tbl[ks_i];
    int ts_bits    = ts_bits_tbl[ts_i];
    int k_bytes    = ks_bits / 8;
    int pos_alpha  = 56;
    int pos_kroot  = 104;
    int pos_ds     = pos_kroot + ks_bits;
    uint8_t alpha[6];
    uint8_t kroot[32];
    const osnma_pubkey_t *pk;
    int rs_len, msg_bits, msg_bytes;
    uint8_t sig_r[66], sig_s[66], signed_msg[128];

    if (ks_bits <= 0 || ts_bits <= 0 || pkid >= OSNMA_MAX_PK) return 0;
    pk = &ctx->pubkeys[pkid];
    if (!pk->valid) return 0;

    copy_bits(alpha, 0, buf, pos_alpha, 48);
    memset(kroot, 0, sizeof(kroot));
    copy_bits(kroot, 0, buf, pos_kroot, ks_bits);

    rs_len = (pk->pktype == 3) ? 66 : 32;
    copy_bits(sig_r, 0, buf, pos_ds, rs_len * 8);
    copy_bits(sig_s, 0, buf, pos_ds + rs_len * 8, rs_len * 8);

    /* Signed payload: NMA Header (8b) || KROOT body from bit 4 up to pos_ds */
    memset(signed_msg, 0, sizeof(signed_msg));
    signed_msg[0] = nma_hdr;
    msg_bits = pos_ds - 4;
    copy_bits(signed_msg + 1, 0, buf, 4, msg_bits);
    msg_bytes = 1 + (msg_bits + 7) / 8;

    if (!osnma_ecdsa_verify(pk->pktype, pk->key, pk->key_len,
                            signed_msg, (size_t)msg_bytes,
                            sig_r, sig_s, rs_len)) {
        trace(2, "gal_osnma: DSM-KROOT ECDSA verification failed (pkid=%d)\n", pkid);
        return 0;
    }

    ctx->kroot_valid = 1;
    ctx->cid     = cidkr;
    ctx->hf      = hf;
    ctx->mf      = mf;
    ctx->ks_bits = ks_bits;
    ctx->ts_bits = ts_bits;
    ctx->maclt   = maclt;
    ctx->wn_k    = wn_k;
    ctx->towh_k  = towh_k;
    memcpy(ctx->alpha, alpha, 6);
    memcpy(ctx->kroot, kroot, (size_t)k_bytes);
    ctx->kroot_sf = ((uint32_t)wn_k * 604800u + (uint32_t)towh_k * 3600u) / 30u;
    ctx->k_cached_valid = 0;

    trace(3, "gal_osnma: DSM-KROOT verified (pkid=%d cid=%d ks=%d ts=%d wn=%d towh=%d)\n",
          pkid, cidkr, ks_bits, ts_bits, wn_k, towh_k);
    return 1;
}

/* Assemble HKROOT DSM blocks across subframes -------------------------------*/
static void process_hkroot(gal_osnma_ctx_t *ctx, const uint8_t *hkroot)
{
    uint8_t nma_hdr = hkroot[0];
    uint8_t nmas    = (uint8_t)((nma_hdr >> 6) & 0x03);
    uint8_t dsm_id  = (uint8_t)((hkroot[1] >> 4) & 0x0F);
    uint8_t blk_id  = (uint8_t)(hkroot[1] & 0x0F);
    osnma_dsm_asm_t *asm_p;

    if (nmas == 3 || nmas == 0) return; /* Don't use / Reserved */
    asm_p = (dsm_id >= 12) ? &ctx->dsm_pkr : &ctx->dsm_kroot;

    if (!asm_p->active || asm_p->dsm_id != dsm_id) {
        memset(asm_p, 0, sizeof(*asm_p));
        asm_p->active = 1;
        asm_p->dsm_id = dsm_id;
    }
    if (blk_id >= OSNMA_MAX_DSM_B) return;

    memcpy(asm_p->data + blk_id * 13, hkroot + 2, 13);
    asm_p->blk_mask |= (uint16_t)(1u << blk_id);

    if (blk_id == 0) {
        asm_p->nb_blocks = (uint8_t)get_bits(asm_p->data, 0, 4);
        if (asm_p->nb_blocks == 0 || asm_p->nb_blocks > OSNMA_MAX_DSM_B) {
            asm_p->nb_blocks = 0;
        }
    }
    if (asm_p->nb_blocks > 0) {
        uint16_t need = (uint16_t)((1u << asm_p->nb_blocks) - 1u);
        if ((asm_p->blk_mask & need) == need) {
            if (dsm_id >= 12) process_dsm_pkr(ctx, asm_p->data);
            else              process_dsm_kroot(ctx, nma_hdr, asm_p->data);
            asm_p->active = 0;
        }
    }
}

/* Verify TESLA key K_i by hashing back to KROOT (or cached key) ------------*/
static int verify_tesla_key(gal_osnma_ctx_t *ctx, const uint8_t *k_in,
                            uint32_t key_sf)
{
    uint32_t target_sf;
    const uint8_t *target_key;
    uint32_t steps, s;
    uint8_t cur[32], next[32], in_buf[42];
    int k_bytes = ctx->ks_bits / 8;

    if (!ctx->kroot_valid || k_bytes <= 0 || k_bytes > 32) return 0;

    if (ctx->k_cached_valid && key_sf == ctx->k_cached_sf) {
        return memcmp(k_in, ctx->k_cached, (size_t)k_bytes) == 0;
    }
    if (ctx->k_cached_valid && key_sf > ctx->k_cached_sf &&
        (key_sf - ctx->k_cached_sf) < 2880u) {
        target_sf  = ctx->k_cached_sf;
        target_key = ctx->k_cached;
    }
    else if (key_sf >= ctx->kroot_sf && (key_sf - ctx->kroot_sf) < 2880u) {
        target_sf  = ctx->kroot_sf;
        target_key = ctx->kroot;
    }
    else {
        return 0;
    }

    steps = key_sf - target_sf;
    memcpy(cur, k_in, (size_t)k_bytes);

    for (s = 0; s < steps; s++) {
        uint32_t sf_prev = key_sf - 1u - s;
        uint32_t wn_prev = (sf_prev * 30u) / 604800u;
        uint32_t tow_prev = (sf_prev * 30u) % 604800u;
        uint32_t gst = ((wn_prev & 0xFFFu) << 20) | (tow_prev & 0xFFFFFu);

        memcpy(in_buf, cur, (size_t)k_bytes);
        in_buf[k_bytes + 0] = (uint8_t)(gst >> 24);
        in_buf[k_bytes + 1] = (uint8_t)(gst >> 16);
        in_buf[k_bytes + 2] = (uint8_t)(gst >> 8);
        in_buf[k_bytes + 3] = (uint8_t)(gst);
        memcpy(in_buf + k_bytes + 4, ctx->alpha, 6);

        if (!osnma_hash(ctx->hf, in_buf, (size_t)(k_bytes + 10), next)) return 0;
        memcpy(cur, next, (size_t)k_bytes);
    }

    if (memcmp(cur, target_key, (size_t)k_bytes) == 0) {
        memcpy(ctx->k_cached, k_in, (size_t)k_bytes);
        ctx->k_cached_sf = key_sf;
        ctx->k_cached_valid = 1;
        return 1;
    }
    return 0;
}

/* Build ADKD=0/4/12/2 NavData and verify single MAC tag --------------------*/
static int verify_tag_adkd(gal_osnma_ctx_t *ctx, const osnma_sf_t *sf_data,
                           uint8_t prn_a, uint8_t prn_d, uint8_t adkd,
                           uint8_t ctr, uint8_t nmas, uint32_t tag_sf,
                           const uint8_t *key, const uint8_t *tag_rx)
{
    uint8_t mac_in[96];
    int bit_pos = 0;
    uint32_t wn_t = (tag_sf * 30u) / 604800u;
    uint32_t tow_t = (tag_sf * 30u) % 604800u;
    uint32_t gst_t = ((wn_t & 0xFFFu) << 20) | (tow_t & 0xFFFFFu);
    uint8_t mac_out[32];
    int k_bytes = ctx->ks_bits / 8;
    int ts_bytes = (ctx->ts_bits + 7) / 8;
    uint8_t tag_mask;

    if (!sf_data) return -1;
    memset(mac_in, 0, sizeof(mac_in));

    set_bits(mac_in, bit_pos, 8, prn_d); bit_pos += 8;
    set_bits(mac_in, bit_pos, 8, prn_a); bit_pos += 8;
    set_bits(mac_in, bit_pos, 32, gst_t); bit_pos += 32;
    set_bits(mac_in, bit_pos, 8, ctr);   bit_pos += 8;
    set_bits(mac_in, bit_pos, 2, nmas);  bit_pos += 2;

    if (adkd == 0 || adkd == 12) {
        if ((sf_data->word_mask & 0x003Eu) != 0x003Eu) return -1; /* need WT 1..5 */
        /* WT1..WT4 (120b each) + WT5 (69b) = 549 bits */
        copy_bits(mac_in, bit_pos, sf_data->words[1], 6, 120); bit_pos += 120;
        copy_bits(mac_in, bit_pos, sf_data->words[2], 6, 120); bit_pos += 120;
        copy_bits(mac_in, bit_pos, sf_data->words[3], 6, 120); bit_pos += 120;
        copy_bits(mac_in, bit_pos, sf_data->words[4], 6, 120); bit_pos += 120;
        copy_bits(mac_in, bit_pos, sf_data->words[5], 6, 69);  bit_pos += 69;
    }
    else if (adkd == 4) {
        if (!(sf_data->word_mask & (1u << 6)) || !(sf_data->word_mask & (1u << 10))) {
            return -1;
        }
        copy_bits(mac_in, bit_pos, sf_data->words[6],  6, 120); bit_pos += 120;
        copy_bits(mac_in, bit_pos, sf_data->words[10], 6, 120); bit_pos += 120;
    }
    else if (adkd == 2) {
        if (!sf_data->ewm_valid) return -1;
        copy_bits(mac_in, bit_pos, sf_data->ewm_bits, 0, 122); bit_pos += 122;
    }
    else {
        return -1;
    }

    if (!osnma_mac(ctx->mf, key, k_bytes, mac_in, (size_t)((bit_pos + 7) / 8), mac_out)) {
        return -1;
    }

    /* Compare ts_bits MSB-first */
    for (int i = 0; i < ts_bytes - 1; i++) {
        if (mac_out[i] != tag_rx[i]) return 0;
    }
    if ((ctx->ts_bits % 8) == 0) {
        return mac_out[ts_bytes - 1] == tag_rx[ts_bytes - 1];
    }
    tag_mask = (uint8_t)(0xFFu << (8 - (ctx->ts_bits % 8)));
    return (mac_out[ts_bytes - 1] & tag_mask) == (tag_rx[ts_bytes - 1] & tag_mask);
}

static const osnma_sf_t *find_sf_hist(const gal_osnma_ctx_t *ctx, int prn_idx,
                                      uint32_t sf_idx)
{
    int i;
    if (prn_idx < 0 || prn_idx >= OSNMA_MAX_GAL) return NULL;
    for (i = 0; i < OSNMA_HIST_SF; i++) {
        if (ctx->sf_hist[prn_idx][i].sf_idx == sf_idx &&
            ctx->sf_hist[prn_idx][i].word_mask != 0) {
            return &ctx->sf_hist[prn_idx][i];
        }
    }
    return NULL;
}

/* Verify MACK tags from subframe (cur_sf - 1) using key K_i ----------------*/
static void process_mack(gal_osnma_ctx_t *ctx, int prn_a, uint32_t cur_sf,
                         const uint8_t *mack_cur, const uint8_t *mack_prev,
                         uint8_t nmas)
{
    uint8_t key[32];
    int k_bits = ctx->ks_bits;
    int t_bits = ctx->ts_bits;
    int k_bytes = k_bits / 8;
    int key_pos, n_tags, i, pos;
    uint32_t tag_sf;

    if (!ctx->kroot_valid || k_bits <= 0 || t_bits <= 0 || cur_sf == 0) return;

    key_pos = 480 - k_bits;
    memset(key, 0, sizeof(key));
    copy_bits(key, 0, mack_cur, key_pos, k_bits);

    if (!verify_tesla_key(ctx, key, cur_sf)) {
        return;
    }

    if (!mack_prev) return;
    tag_sf = cur_sf - 1u;

    /* Parse MACK from tag_sf: 16b hdr + Tag0(t_bits) + k*(16b TagInfo + t_bits Tag) */
    n_tags = 1 + (480 - k_bits - 16 - t_bits) / (16 + t_bits);
    pos = 16;

    for (i = 0; i < n_tags; i++) {
        uint8_t prn_d, adkd;
        uint8_t tag_rx[8] = {0};
        const osnma_sf_t *sf_data;
        uint32_t data_sf;
        int sat_d, res;

        if (i == 0) {
            prn_d = (uint8_t)prn_a;
            adkd  = 0;
        }
        else {
            prn_d = (uint8_t)get_bits(mack_prev, pos, 8);
            adkd  = (uint8_t)get_bits(mack_prev, pos + 8, 4);
            pos += 16;
        }
        copy_bits(tag_rx, 0, mack_prev, pos, t_bits);
        pos += t_bits;

        if (prn_d == 0 || prn_d > OSNMA_MAX_GAL) continue;
        sat_d = satno(SYS_GAL, prn_d);
        if (sat_d <= 0 || sat_d > MAXSAT) continue;

        data_sf = (adkd == 12 && tag_sf >= 10u) ? (tag_sf - 10u) : tag_sf;
        sf_data = find_sf_hist(ctx, prn_d - 1, data_sf);

        res = verify_tag_adkd(ctx, sf_data, (uint8_t)prn_a, prn_d, adkd,
                              (uint8_t)(i + 1), nmas, tag_sf, key, tag_rx);
        if (res == 1) {
            ctx->verified_tags++;
            ctx->fail_cnt[sat_d - 1] = 0;
            if (adkd == 2) ctx->adkd2_auth[sat_d - 1] = AUTH_OK;
            else           ctx->sat_auth[sat_d - 1]   = AUTH_OK;
        }
        else if (res == 0) {
            ctx->failed_tags++;
            if (adkd == 2) {
                ctx->adkd2_auth[sat_d - 1] = AUTH_FAILED;
            }
            else {
                ctx->fail_cnt[sat_d - 1]++;
                ctx->sat_auth[sat_d - 1] = (ctx->fail_cnt[sat_d - 1] >= 2)
                                           ? AUTH_SPOOFED : AUTH_FAILED;
            }
        }
    }
}

/* Main entry: consume CRC-24Q-verified E1-B I/NAV word + 40-bit OSNMA ------*/
extern int gal_osnma_process(raw_t *raw)
{
    gal_osnma_ctx_t *ctx;
    int prn = 0, sys, week = 0, pidx, idx, i;
    double tow;
    uint32_t sf_idx;
    osnma_sf_t *sf;

    if (!raw || !raw->gal_osnma.valid) return 0;
    sys = satsys(raw->gal_osnma.sat, &prn);
    if (sys != SYS_GAL || prn <= 0 || prn > OSNMA_MAX_GAL) return 0;

    if (!raw->gal_osnma_ctx) {
        raw->gal_osnma_ctx = calloc(1, sizeof(gal_osnma_ctx_t));
        if (!raw->gal_osnma_ctx) return 0;
    }
    ctx = (gal_osnma_ctx_t *)raw->gal_osnma_ctx;

    tow = time2gpst(raw->gal_osnma.time, &week);
    if (week <= 0) return 0;
    sf_idx = ((uint32_t)week * 604800u + (uint32_t)floor(tow + 0.5)) / 30u;
    pidx   = (((int)floor(tow + 0.5)) % 30) / 2;
    if (pidx < 0 || pidx >= OSNMA_PAGES_SF) return 0;

    /* Locate or allocate subframe slot in ring buffer */
    idx = ctx->sf_head[prn - 1];
    sf  = &ctx->sf_hist[prn - 1][idx];
    if (sf->sf_idx != sf_idx) {
        idx = (idx + 1) % OSNMA_HIST_SF;
        ctx->sf_head[prn - 1] = idx;
        sf = &ctx->sf_hist[prn - 1][idx];
        memset(sf, 0, sizeof(*sf));
        sf->sf_idx = sf_idx;
    }

    sf->hkroot[pidx] = raw->gal_osnma.osnma[0];
    memcpy(sf->mack + pidx * 4, raw->gal_osnma.osnma + 1, 4);
    sf->page_mask |= (uint16_t)(1u << pidx);

    if (raw->gal_osnma.wtype < 16) {
        memcpy(sf->words[raw->gal_osnma.wtype], raw->gal_osnma.word, 16);
        sf->word_mask |= (uint16_t)(1u << raw->gal_osnma.wtype);
    }
    else if (raw->gal_osnma.wtype == 22) {
        copy_bits(sf->ewm_bits, 0, raw->gal_osnma.word, 6, 122);
        sf->ewm_valid = 1;
    }

    if (ctx->sat_auth[raw->gal_osnma.sat - 1] == AUTH_NONE) {
        ctx->sat_auth[raw->gal_osnma.sat - 1] = AUTH_PENDING;
    }

    /* When all 15 pages of the 30s subframe are complete */
    if (sf->page_mask == 0x7FFFu) {
        const osnma_sf_t *sf_prev = find_sf_hist(ctx, prn - 1, sf_idx - 1u);
        uint8_t nmas = (uint8_t)((sf->hkroot[0] >> 6) & 0x03);
        process_hkroot(ctx, sf->hkroot);
        process_mack(ctx, prn, sf_idx, sf->mack,
                     (sf_prev && sf_prev->page_mask == 0x7FFFu) ? sf_prev->mack : NULL,
                     nmas);
        for (i = 0; i < MAXSAT; i++) {
            raw->nav.osnma_auth[i] = ctx->sat_auth[i];
        }
        return 1;
    }
    raw->nav.osnma_auth[raw->gal_osnma.sat - 1] = ctx->sat_auth[raw->gal_osnma.sat - 1];
    return 0;
}
