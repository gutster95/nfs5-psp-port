/* EA MAD movie player (format: tools/ea_mad.py).

   A reader thread walks the file's chunks: SCDl audio blocks (EA-XA stereo, 22050 Hz unless the SCHl header says
   otherwise) are decoded into an audio ring the mixer plays (movie_mix), MAD video chunks are queued. The main thread
   decodes the queued frames when they are due (movie_update): the clock is the audio played so far, or the wall
   clock for films without sound / shown muted. Decoder: per 16x16 macroblock six 8x8 blocks, intra blocks by the
   MPEG-1 coefficient VLC and the EA integer IDCT, P-frame blocks copied from the previous frame with a motion vector
   and a constant added. The picture is converted to ABGR for the front end's image drawing. */
#include <pspkernel.h>
#include <pspiofilemgr.h>
#include <pspfpu.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include "movie.h"

/* ---- MPEG-1 DCT coefficient VLC (table B.14), run/level per symbol, then escape and end of block ---- */
static const uint16_t k_vlc[113][2] = {
    {0x3, 2}, {0x4, 4}, {0x5, 5}, {0x6, 7}, {0x26, 8}, {0x21, 8}, {0xa, 10}, {0x1d, 12}, {0x18, 12}, {0x13, 12},
    {0x10, 12}, {0x1a, 13}, {0x19, 13}, {0x18, 13}, {0x17, 13}, {0x1f, 14}, {0x1e, 14}, {0x1d, 14}, {0x1c, 14},
    {0x1b, 14}, {0x1a, 14}, {0x19, 14}, {0x18, 14}, {0x17, 14}, {0x16, 14}, {0x15, 14}, {0x14, 14}, {0x13, 14},
    {0x12, 14}, {0x11, 14}, {0x10, 14}, {0x18, 15}, {0x17, 15}, {0x16, 15}, {0x15, 15}, {0x14, 15}, {0x13, 15},
    {0x12, 15}, {0x11, 15}, {0x10, 15}, {0x3, 3}, {0x6, 6}, {0x25, 8}, {0xc, 10}, {0x1b, 12}, {0x16, 13},
    {0x15, 13}, {0x1f, 15}, {0x1e, 15}, {0x1d, 15}, {0x1c, 15}, {0x1b, 15}, {0x1a, 15}, {0x19, 15}, {0x13, 16},
    {0x12, 16}, {0x11, 16}, {0x10, 16}, {0x5, 4}, {0x4, 7}, {0xb, 10}, {0x14, 12}, {0x14, 13}, {0x7, 5},
    {0x24, 8}, {0x1c, 12}, {0x13, 13}, {0x6, 5}, {0xf, 10}, {0x12, 12}, {0x7, 6}, {0x9, 10}, {0x12, 13}, {0x5, 6},
    {0x1e, 12}, {0x14, 16}, {0x4, 6}, {0x15, 12}, {0x7, 7}, {0x11, 12}, {0x5, 7}, {0x11, 13}, {0x27, 8},
    {0x10, 13}, {0x23, 8}, {0x1a, 16}, {0x22, 8}, {0x19, 16}, {0x20, 8}, {0x18, 16}, {0xe, 10}, {0x17, 16},
    {0xd, 10}, {0x16, 16}, {0x8, 10}, {0x15, 16}, {0x1f, 12}, {0x1a, 12}, {0x19, 12}, {0x17, 12}, {0x16, 12},
    {0x1f, 13}, {0x1e, 13}, {0x1d, 13}, {0x1c, 13}, {0x1b, 13}, {0x1f, 16}, {0x1e, 16}, {0x1d, 16}, {0x1c, 16},
    {0x1b, 16}, {0x1, 6}, {0x2, 2}};
static const uint8_t k_zigzag[64] = {
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14,
    21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60,
    61, 54, 47, 55, 62, 63};
static const uint8_t k_intra[64] = {
    8, 16, 19, 22, 26, 27, 29, 34, 16, 16, 22, 24, 27, 29, 34, 37, 19, 22, 26, 27, 29, 34, 34, 38, 22, 22, 26, 27,
    29, 34, 37, 40, 22, 26, 27, 29, 32, 35, 40, 48, 26, 27, 29, 32, 35, 40, 48, 58, 26, 27, 29, 34, 38, 46, 56, 69,
    27, 29, 35, 38, 46, 56, 69, 83};
static const uint16_t k_aan[64] = {
    4096, 2953, 3135, 3483, 4096, 5213, 7568, 14846, 2953, 2129, 2260, 2511, 2953, 3759, 5457, 10703,
    3135, 2260, 2399, 2666, 3135, 3990, 5793, 11363, 3483, 2511, 2666, 2962, 3483, 4433, 6436, 12625,
    4096, 2953, 3135, 3483, 4096, 5213, 7568, 14846, 5213, 3759, 3990, 4433, 5213, 6635, 9633, 18895,
    7568, 5457, 5793, 6436, 7568, 9633, 13985, 27432, 14846, 10703, 11363, 12625, 14846, 18895, 27432, 53809};

typedef struct { uint8_t len, run; int8_t level; } VlcE;   /* level 0: escape, 127: end of block, len 0: invalid */
static VlcE s_t1[256];    /* codes whose first 6 bits are not all zero (at most 8 bits long) */
static VlcE s_t2[1024];   /* codes starting with 000000 (10..16 bits): bits 6..15 */
static int s_tables;

static void tables_init(void) {
    if (s_tables) return;
    s_tables = 1;
    static const int8_t lev_run[5][2] = {{5, 2}, {4, 3}, {3, 4}, {3, 5}, {3, 6}};   /* levels per run 2..6 */
    int8_t level[111], run[111];
    int k = 0;
    for (int l = 1; l <= 40; l++) { level[k] = l; run[k++] = 0; }
    for (int l = 1; l <= 18; l++) { level[k] = l; run[k++] = 1; }
    for (int r = 0; r < 5; r++) for (int l = 1; l <= lev_run[r][0]; l++) { level[k] = l; run[k++] = lev_run[r][1]; }
    for (int r = 7; r <= 16; r++) for (int l = 1; l <= 2; l++) { level[k] = l; run[k++] = r; }
    for (int r = 17; r <= 31; r++) { level[k] = 1; run[k++] = r; }
    for (int s = 0; s < 113; s++) {
        int code = k_vlc[s][0], len = k_vlc[s][1];
        VlcE e = {(uint8_t)len, s < 111 ? (uint8_t)(run[s] + 1) : 0, s < 111 ? level[s] : (s == 111 ? 0 : 127)};
        if (len <= 8 && (code >> (len > 6 ? len - 6 : 0)) != 0) {
            int sh = 8 - len;
            for (int i = 0; i < (1 << sh); i++) s_t1[(code << sh) | i] = e;
        } else {
            int sh = 16 - len;   /* 16-bit window; the top 6 bits are zero */
            for (int i = 0; i < (1 << sh); i++) s_t2[((code << sh) | i) & 1023] = e;
        }
    }
}

/* ---- bit reader over the byte-swapped 16-bit words ---- */
static uint8_t *s_bs;
static int s_bs_cap;
static uint32_t s_pos;

static inline uint32_t peek32(void) {
    const uint8_t *p = s_bs + (s_pos >> 3);
    uint32_t v = (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3];
    int r = s_pos & 7;
    if (r) v = v << r | p[4] >> (8 - r);
    return v;
}
static inline uint32_t getb(int n) { uint32_t v = peek32() >> (32 - n); s_pos += n; return v; }
static inline int sgetb(int n) { int v = (int32_t)peek32() >> (32 - n); s_pos += n; return v; }

/* ---- picture ---- */
static int s_w, s_h, s_cw, s_ch;
static uint8_t *s_plane[2][3];   /* Y, U, V of the current and the previous frame */
static int s_cur;
static uint16_t s_qm[64];
static uint32_t *s_rgb[2];
static int s_rgb_cur = -1;
static FeImg s_img;

static inline uint8_t clip8(int v) { return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v; }

#define ASQRT 181
#define A4 669
#define A2 277
#define A5 196
static inline void idct8(const int *s, int st, int *d, int dt, int last, uint8_t *out) {
    int a1 = s[st] + s[7 * st], a7 = s[st] - s[7 * st];
    int a5 = s[5 * st] + s[3 * st], a3 = s[5 * st] - s[3 * st];
    int a2 = s[2 * st] + s[6 * st], a6 = (ASQRT * (s[2 * st] - s[6 * st])) >> 8;
    int a0 = s[0] + s[4 * st], a4 = s[0] - s[4 * st];
    int t = ((A4 - A5) * a7 - A5 * a3) >> 9, u = ((A2 + A5) * a3 + A5 * a7) >> 9, r = (ASQRT * (a1 - a5)) >> 8;
    int b0 = t + a1 + a5, b1 = t + r, b2 = u + r, b3 = u;
    int o[8] = {a0 + a2 + a6 + b0, a4 + a6 + b1, a4 - a6 + b2, a0 - a2 - a6 + b3,
                a0 - a2 - a6 - b3, a4 - a6 - b2, a4 + a6 - b1, a0 + a2 + a6 - b0};
    if (last) for (int i = 0; i < 8; i++) out[i] = clip8(o[i] >> 4);
    else for (int i = 0; i < 8; i++) d[i * dt] = o[i];
}

static void idct_put(int *blk, uint8_t *dst, int stride) {
    int tmp[64];
    blk[0] += 4;
    for (int i = 0; i < 8; i++) {
        const int *c = blk + i;
        if (!(c[8] | c[16] | c[24] | c[32] | c[40] | c[48] | c[56]))
            for (int k = 0; k < 8; k++) tmp[k * 8 + i] = c[0];
        else
            idct8(c, 8, tmp + i, 8, 0, NULL);
    }
    for (int k = 0; k < 8; k++) idct8(tmp + k * 8, 1, NULL, 0, 1, dst + k * stride);
}

static int intra_block(int *blk) {
    memset(blk, 0, 64 * sizeof(int));
    blk[0] = (128 + sgetb(8)) * s_qm[0];
    int i = 0;
    for (;;) {
        uint32_t v = peek32();
        VlcE e = (v >> 26) ? s_t1[v >> 24] : s_t2[(v >> 16) & 1023];
        if (!e.len) return -1;
        s_pos += e.len;
        if (e.level == 127) break;
        int level, j;
        if (e.level == 0) {   /* escape: s10 level, u6 run - 1 */
            level = sgetb(10);
            i += getb(6) + 1;
            if (i > 63) return -1;
            j = k_zigzag[i];
            int m = (((level < 0 ? -level : level) * s_qm[j]) >> 4) - 1 | 1;
            level = level < 0 ? -m : m;
        } else {
            i += e.run;
            if (i > 63) return -1;
            j = k_zigzag[i];
            level = ((e.level * s_qm[j]) >> 4) - 1 | 1;
            if (getb(1)) level = -level;
        }
        blk[j] = level;
    }
    return 0;
}

static int motion(void) {
    int v = 0;
    if (getb(1)) {
        if (getb(1)) v = -17;
        v += getb(4) + 1;
    }
    return v;
}

static void copy_block(uint8_t *dst, const uint8_t *src, int stride, int pw, int ph, int x, int y, int add) {
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > pw - 8) x = pw - 8;
    if (y > ph - 8) y = ph - 8;
    const uint8_t *s = src + y * stride + x;
    for (int r = 0; r < 8; r++, s += stride, dst += stride)
        for (int c = 0; c < 8; c++) dst[c] = clip8(s[c] + add);
}

/* one MAD chunk (from its tag); returns 0 on success */
static int decode_frame(const uint8_t *c, int size) {
    int inter = c[3] == 'm' || c[3] == 'e';
    int w = c[16] | c[17] << 8, h = c[18] | c[19] << 8;
    if (w != s_w || h != s_h || size < 26) return -1;
    int q = c[21];
    s_qm[0] = (k_aan[0] * k_intra[0]) >> 11;
    for (int i = 1; i < 64; i++) s_qm[i] = (uint16_t)((k_aan[i] * k_intra[i] * q + 32) >> 10);
    int n = (size - 24) & ~1;
    if (n + 16 > s_bs_cap) return -1;
    for (int i = 0; i < n; i += 2) { s_bs[i] = c[24 + i + 1]; s_bs[i + 1] = c[24 + i]; }
    memset(s_bs + n, 0, 16);
    s_pos = 0;
    int dst = c[3] == 'e' ? s_cur : s_cur ^ 1;   /* MADe is not kept as a reference: reuse the current buffer */
    uint8_t **D = s_plane[dst], **P = s_plane[s_cur];
    int blk[64];
    for (int my = 0; my < (s_h + 15) / 16; my++)
        for (int mx = 0; mx < (s_w + 15) / 16; mx++) {
            int mask = 0, mvx = 0, mvy = 0;
            if (inter) {
                int v = getb(1) ? 0 : 2 - (int)getb(1);
                if (v < 2) {
                    mask = v ? (int)getb(6) : 63;
                    mvx = motion();
                    mvy = motion();
                }
            }
            for (int j = 0; j < 6; j++) {
                int pl = j < 4 ? 0 : j - 3, stride = pl ? s_cw : s_w;
                int x = pl ? mx * 8 : mx * 16 + (j & 1) * 8, y = pl ? my * 8 : my * 16 + (j & 2) * 4;
                uint8_t *d = D[pl] + y * stride + x;
                if (mask >> j & 1) {
                    int add = 2 * motion();
                    int dx = pl ? mvx / 2 : mvx, dy = pl ? mvy / 2 : mvy;
                    copy_block(d, P[pl], stride, pl ? s_cw : s_w, pl ? s_ch : s_h, x + dx, y + dy, add);
                } else {
                    if (intra_block(blk)) return -2;
                    idct_put(blk, d, stride);
                }
            }
        }
    s_cur = dst;
    return 0;
}

static void to_rgb(uint32_t *out) {
    const uint8_t *Y = s_plane[s_cur][0], *U = s_plane[s_cur][1], *V = s_plane[s_cur][2];
    for (int y = 0; y < s_h; y++) {
        const uint8_t *yr = Y + y * s_w, *ur = U + (y >> 1) * s_cw, *vr = V + (y >> 1) * s_cw;
        uint32_t *o = out + y * s_w;
        for (int x = 0; x < s_w; x += 2) {
            int u = ur[x >> 1] - 128, v = vr[x >> 1] - 128;
            int rr = (359 * v) >> 8, gg = (88 * u + 183 * v) >> 8, bb = (454 * u) >> 8;
            for (int k = 0; k < 2; k++) {
                int l = yr[x + k];
                o[x + k] = 0xFF000000u | (uint32_t)clip8(l + bb) << 16 | (uint32_t)clip8(l - gg) << 8 | clip8(l + rr);
            }
        }
    }
}

/* ---- reader thread, queues ---- */
#define AR 32768                 /* audio ring, stereo frames (1.5 s at 22050 Hz) */
#define NQ 16                    /* queued video chunks */
#define QMAX 24576
#define BUF 65536
static int16_t s_aring[AR * 2];
static volatile uint32_t s_aw, s_ar;
static uint32_t s_afrac;
static volatile int s_arate = 22050;
static uint8_t *s_q[NQ];
static volatile int s_qsize[NQ];
static volatile uint32_t s_qframe[NQ];   /* frame number (due at frame x frame time) */
static volatile uint32_t s_qw, s_qr;
static volatile int s_frame_ms = 66;
static volatile int s_run, s_eof, s_thread = -1, s_audio, s_loop, s_open, s_has_snd;
static char s_name[32], s_path[320], s_base[256];

void movie_init(const char *base) { snprintf(s_base, sizeof(s_base), "%s", base); }
static uint32_t s_t0;            /* wall clock start (us), films without sound */
static uint32_t s_tail_t0, s_tail_base;   /* wall clock after the sound ended */
static uint32_t s_shown;         /* frames decoded */
static int s_late, s_dec_us, s_err, s_last_e;

static const int s_xa[20] = {0, 240, 460, 392, 0, 0, -208, -220, 0, 1, 3, 4, 7, 8, 10, 11, 0, -1, -3, -4};
static void xa_decode(const uint8_t *p, const uint8_t *end, int ns, int16_t *dst, int step) {
    int h1 = (int16_t)(p[0] | p[1] << 8), h2 = (int16_t)(p[2] | p[3] << 8);
    p += 4;
    for (int i = 0; i < ns && p < end;) {
        int info = p[0];
        if (info == 0xEE) {
            h1 = (int16_t)(p[1] << 8 | p[2]);
            h2 = (int16_t)(p[3] << 8 | p[4]);
            for (int j = 0; j < 28 && i < ns; j++, i++) dst[i * step] = (int16_t)(p[5 + 2 * j] << 8 | p[6 + 2 * j]);
            p += 61;
            continue;
        }
        int c1 = s_xa[info >> 4], c2 = s_xa[(info >> 4) + 4], sh = (info & 15) + 8;
        for (int j = 0; j < 28 && i < ns; j++, i++) {
            int b = p[1 + (j >> 1)];
            int nib = (j & 1) ? (b & 15) : (b >> 4);
            int s = ((int32_t)((uint32_t)nib << 28) >> sh);
            s = (s + c1 * h1 + c2 * h2 + 128) >> 8;
            if (s > 32767) s = 32767;
            if (s < -32768) s = -32768;
            dst[i * step] = (int16_t)s;
            h2 = h1;
            h1 = s;
        }
        p += 15;
    }
}

static int movie_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    pspFpuSetEnable(0);
    static uint8_t buf[BUF];
    static int16_t tmp[2][4096];
    uint32_t frame = 0;
    while (s_run) {
        SceUID fd = sceIoOpen(s_path, PSP_O_RDONLY, 0);
        if (fd < 0) break;
        int len = 0, pos = 0;
        while (s_run) {
            if (len - pos < 8 || (uint32_t)(len - pos) < (buf[pos + 4] | buf[pos + 5] << 8 | buf[pos + 6] << 16 |
                                                          (uint32_t)buf[pos + 7] << 24)) {
                memmove(buf, buf + pos, len - pos);
                len -= pos;
                pos = 0;
                int n = sceIoRead(fd, buf + len, BUF - len);
                if (n <= 0 && len < 8) break;
                if (n > 0) len += n;
                if (len < 8) break;
            }
            uint8_t *b = buf + pos;
            uint32_t size = b[4] | b[5] << 8 | b[6] << 16 | (uint32_t)b[7] << 24;
            if (size < 8 || size > BUF || (uint32_t)(len - pos) < size) break;
            if (b[0] == 'M' && b[1] == 'A' && b[2] == 'D') {
                if (size <= QMAX) {
                    while (s_run && s_qw - s_qr >= NQ) sceKernelDelayThread(4000);
                    if (!s_run) break;
                    int k = s_qw % NQ;
                    memcpy(s_q[k], b, size);
                    s_qsize[k] = (int)size;
                    s_qframe[k] = frame;
                    s_frame_ms = (b[14] | b[15] << 8) ? (b[14] | b[15] << 8) : 66;
                    s_qw++;
                }
                frame++;
            } else if (!memcmp(b, "SCHl", 4)) {
                s_has_snd = 1;
                const uint8_t *p = b + 12, *e = b + size;
                while (p < e && *p != 0xFF) {
                    int tag = *p++;
                    if (tag == 0xFC || tag == 0xFD || tag == 0xFE) continue;
                    int n = *p++, v = 0;
                    for (int i = 0; i < n; i++) v = v << 8 | p[i];
                    if (tag == 0x84 && v > 4000 && v < 50000) s_arate = v;
                    p += n;
                }
            } else if (!memcmp(b, "SCDl", 4) && s_audio) {
                int ns = b[8] | b[9] << 8 | b[10] << 16 | b[11] << 24;
                uint32_t o0 = b[12] | b[13] << 8 | b[14] << 16 | (uint32_t)b[15] << 24;
                uint32_t o1 = b[16] | b[17] << 8 | b[18] << 16 | (uint32_t)b[19] << 24;
                if (ns > 0 && ns <= 4096 && 20 + o0 < size && 20 + o1 < size) {
                    while (s_run && AR - (s_aw - s_ar) < (uint32_t)ns) sceKernelDelayThread(4000);
                    xa_decode(b + 20 + o0, b + size, ns, tmp[0], 1);
                    xa_decode(b + 20 + o1, b + size, ns, tmp[1], 1);
                    uint32_t w = s_aw;
                    for (int i = 0; i < ns; i++, w++) {
                        int k = (w & (AR - 1)) * 2;
                        s_aring[k] = tmp[0][i];
                        s_aring[k + 1] = tmp[1][i];
                    }
                    s_aw = w;
                }
            }
            pos += size;
        }
        sceIoClose(fd);
        if (!s_loop) break;
    }
    s_eof = 1;
    return 0;
}

static void free_all(void) {
    for (int k = 0; k < NQ; k++) { free(s_q[k]); s_q[k] = NULL; }
    for (int i = 0; i < 2; i++) {
        for (int p = 0; p < 3; p++) { free(s_plane[i][p]); s_plane[i][p] = NULL; }
        free(s_rgb[i]);
        s_rgb[i] = NULL;
    }
    free(s_bs);
    s_bs = NULL;
    s_bs_cap = 0;
    memset(&s_img, 0, sizeof(s_img));
}

void movie_close(void) {
    if (!s_open) return;
    s_run = 0;
    if (s_thread >= 0) {
        sceKernelWaitThreadEnd(s_thread, NULL);
        sceKernelDeleteThread(s_thread);
        s_thread = -1;
    }
    s_open = 0;
    s_audio = 0;
    s_name[0] = 0;
    free_all();
}

int movie_open(const char *name, int audio, int loop) {
    movie_close();
    tables_init();
    snprintf(s_path, sizeof(s_path), "%sdata/movies/%s.mad", s_base, name);
    /* the first chunk gives the size */
    SceUID fd = sceIoOpen(s_path, PSP_O_RDONLY, 0);
    if (fd < 0) return -1;
    uint8_t h[24];
    int n = sceIoRead(fd, h, 24);
    sceIoClose(fd);
    if (n != 24 || memcmp(h, "MAD", 3)) return -2;
    s_w = h[16] | h[17] << 8;
    s_h = h[18] | h[19] << 8;
    if (s_w < 16 || s_h < 16 || s_w > 640 || s_h > 480 || (s_w & 15) || (s_h & 15)) return -3;
    s_cw = s_w / 2;
    s_ch = s_h / 2;
    for (int i = 0; i < 2; i++) {
        s_plane[i][0] = malloc(s_w * s_h);
        s_plane[i][1] = malloc(s_cw * s_ch);
        s_plane[i][2] = malloc(s_cw * s_ch);
        s_rgb[i] = memalign(64, s_w * s_h * 4);
    }
    s_bs_cap = QMAX + 32;
    s_bs = malloc(s_bs_cap);
    int ok = s_bs != NULL;
    for (int k = 0; k < NQ; k++) ok &= (s_q[k] = malloc(QMAX)) != NULL;
    for (int i = 0; i < 2; i++) ok &= s_plane[i][0] && s_plane[i][1] && s_plane[i][2] && s_rgb[i];
    if (!ok) { free_all(); return -4; }
    for (int i = 0; i < 2; i++) {
        memset(s_plane[i][0], 0, s_w * s_h);
        memset(s_plane[i][1], 128, s_cw * s_ch);
        memset(s_plane[i][2], 128, s_cw * s_ch);
    }
    s_cur = 0;
    s_rgb_cur = -1;
    s_qw = s_qr = 0;
    s_aw = s_ar = 0;
    s_afrac = 0;
    s_arate = 22050;
    s_eof = 0;
    s_has_snd = 0;
    s_tail_t0 = 0;
    s_shown = 0;
    s_late = 0;
    s_err = 0;
    s_dec_us = 0;
    s_audio = audio;
    s_loop = loop;
    s_t0 = 0;
    snprintf(s_name, sizeof(s_name), "%s", name);
    s_run = 1;
    s_open = 1;
    s_thread = sceKernelCreateThread("movie", movie_thread, 0x18, 0x4000, PSP_THREAD_ATTR_USER, NULL);
    if (s_thread < 0) { s_open = 0; s_run = 0; free_all(); return -5; }
    sceKernelStartThread(s_thread, 0, NULL);
    return 0;
}

const char *movie_name(void) { return s_open ? s_name : ""; }

/* playback time in ms */
static uint32_t clock_ms(void) {
    uint32_t now = sceKernelGetSystemTimeLow();
    if (s_audio && s_has_snd) {
        uint32_t a = (uint32_t)((uint64_t)s_ar * 1000 / (uint32_t)s_arate);
        if (!(s_eof && s_aw - s_ar < 4096)) return a;
        /* the sound has ended (it can be a few frames shorter than the picture): wall clock from there on */
        if (!s_tail_t0) { s_tail_t0 = now ? now : 1; s_tail_base = a; }
        return s_tail_base + (now - s_tail_t0) / 1000;
    }
    if (!s_t0) s_t0 = now ? now : 1;
    return (now - s_t0) / 1000;
}

int movie_update(void) {
    if (!s_open) return 0;
    uint32_t now = clock_ms();
    int decoded = 0;
    while (s_qr != s_qw && decoded < 4) {
        int k = s_qr % NQ;
        uint32_t due = s_qframe[k] * (uint32_t)s_frame_ms;
        if (due > now) break;
        uint32_t t0 = sceKernelGetSystemTimeLow();
        int de = decode_frame(s_q[k], s_qsize[k]);
        if (de) { s_err++; s_last_e = de; }
        s_dec_us = (int)(sceKernelGetSystemTimeLow() - t0);
        if (now - due > 2u * (uint32_t)s_frame_ms) s_late++;
        s_qr++;
        decoded++;
        s_shown++;
    }
    if (decoded) {
        s_rgb_cur = s_rgb_cur < 0 ? 0 : s_rgb_cur ^ 1;
        to_rgb(s_rgb[s_rgb_cur]);
        sceKernelDcacheWritebackRange(s_rgb[s_rgb_cur], s_w * s_h * 4);
        s_img.w = s_w; s_img.h = s_h; s_img.bw = s_w; s_img.flags = 0;
        s_img.px = (uint8_t *)s_rgb[s_rgb_cur];
        s_img.pal = NULL;
        s_img.blob = NULL;
    }
    /* finished: the reader is done, every frame shown and (with sound) the ring played out */
    if (s_eof && s_qr == s_qw && (!s_audio || !s_has_snd || s_aw - s_ar < 4096)) return 0;   /* the mixer takes whole blocks */
    return 1;
}

void movie_draw_wide(void) {   /* full screen: the film's own letterbox bars cut off (picture rows 32..207) */
    const FeImg *im = movie_frame();
    if (!im) return;
    int rows = s_h * 11 / 15;   /* 176 of 240 */
    FeImg mid = *im;
    mid.h = (uint16_t)rows;
    mid.px = im->px + (size_t)((s_h - rows) / 2) * s_w * 4;
    int dh = 480 * rows / s_w;
    fe_img_draw(&mid, 0, (272 - dh) / 2, 480, dh, 0xFFFFFFFF);
}

void movie_draw_oval(int x, int y, int w, int h, uint32_t col) {   /* MOVIECIRCLE: the picture (without its bars) in an ellipse,
   tinted with the layout colour (GameSetup 0x80FFFFFF: half transparent over the oval glass) */
    const FeImg *im = movie_frame();
    if (!im) return;
    float rows = s_h * 11.0f / 15.0f, r0 = (s_h - rows) * 0.5f;
    /* cover the rectangle: crop the picture's longer side */
    float pw = (float)s_w, ph = rows, u0 = 0, v0 = r0;
    if (pw / ph > (float)w / h) { float nw = ph * w / h; u0 = (pw - nw) * 0.5f; pw = nw; }
    else { float nh = pw * h / w; v0 += (ph - nh) * 0.5f; ph = nh; }
    enum { SEG = 32 };
    static float v[SEG * 3 * 4];
    float cx = x + w * 0.5f, cy = y + h * 0.5f;
    for (int i = 0; i < SEG; i++) {
        float a0 = i * 6.2831853f / SEG, a1 = (i + 1) * 6.2831853f / SEG;
        float p[3][2] = {{0, 0}, {__builtin_cosf(a0), __builtin_sinf(a0)}, {__builtin_cosf(a1), __builtin_sinf(a1)}};
        for (int k = 0; k < 3; k++) {
            float *o = v + (i * 3 + k) * 4;
            o[0] = cx + p[k][0] * w * 0.5f;
            o[1] = cy + p[k][1] * h * 0.5f;
            o[2] = u0 + (p[k][0] * 0.5f + 0.5f) * pw;
            o[3] = v0 + (p[k][1] * 0.5f + 0.5f) * ph;
        }
    }
    fe_img_tris(im, v, SEG * 3, col);
}

const FeImg *movie_frame(void) { return s_open && s_rgb_cur >= 0 ? &s_img : NULL; }

void movie_draw(int x, int y, int w, int h) {
    const FeImg *im = movie_frame();
    if (!im) return;
    if (w > 2 * h) {   /* a strip (chronicle screen): the middle rows of the picture across the full width */
        int rows = h * s_w / w;
        if (rows < 1) rows = 1;
        FeImg strip = *im;
        strip.h = (uint16_t)rows;
        strip.px = im->px + (size_t)((s_h - rows) / 2) * s_w * 4;
        fe_img_draw(&strip, x, y, w, h, 0xFFFFFFFF);
        return;
    }
    /* 4:3 picture fitted into the rectangle */
    int dw = w, dh = w * s_h / s_w;
    if (dh > h) { dh = h; dw = h * s_w / s_h; }
    fe_img_draw(im, x + (w - dw) / 2, y + (h - dh) / 2, dw, dh, 0xFFFFFFFF);
}

void movie_mix(int32_t *acc, int n, int out_rate) {
    if (!s_open || !s_audio) return;
    uint32_t step = (uint32_t)(((uint64_t)s_arate << 16) / out_rate);
    uint32_t need = (uint32_t)(((uint64_t)step * n + s_afrac) >> 16) + 2;
    uint32_t r = s_ar;
    if (s_aw - r < need) return;
    uint32_t fr = s_afrac;
    for (int i = 0; i < n; i++) {
        int k0 = (r & (AR - 1)) * 2, k1 = ((r + 1) & (AR - 1)) * 2;
        int f = fr >> 4;
        acc[2 * i] += s_aring[k0] + (((s_aring[k1] - s_aring[k0]) * f) >> 12);
        acc[2 * i + 1] += s_aring[k0 + 1] + (((s_aring[k1 + 1] - s_aring[k0 + 1]) * f) >> 12);
        fr += step;
        r += fr >> 16;
        fr &= 0xFFFF;
    }
    s_afrac = fr;
    s_ar = r;
}

void movie_debug(char *o, int n) {
    int ymean = 0;
    if (s_plane[s_cur][0]) { for (int i = 0; i < s_w * s_h; i += 97) ymean += s_plane[s_cur][0][i]; ymean /= (s_w * s_h / 97 + 1); }
    snprintf(o, n, "%dx%d err=%d/%d y=%d open=%d eof=%d snd=%d qw=%u qr=%u aw=%u ar=%u clock=%u ms=%d shown=%u", s_w, s_h, s_err, s_last_e, ymean,
             s_open, s_eof, s_has_snd, (unsigned)s_qw, (unsigned)s_qr, (unsigned)s_aw, (unsigned)s_ar,
             (unsigned)clock_ms(), s_frame_ms, (unsigned)s_shown);
}

void movie_stats(int *frames, int *late, int *decode_us) {
    *frames = (int)s_shown;
    *late = s_late;
    *decode_us = s_dec_us;
}
