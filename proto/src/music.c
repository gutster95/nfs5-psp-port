/* Music: the game's own music streams, decoded on the PSP.
 *
 * data/music/<id>.sch are the files of GameData/Music/zzzymus.viv, unchanged (tools/convert.py). Format (EA SCx):
 *   'SCHl' u32 size: 'PT\0\0' header (0x82 channels, 0x84 sample rate, 0x85 samples)
 *   'SCCl' u32 size: u32 block count
 *   'SCDl' u32 size: u32 samples, u32 offset per channel (relative to the end of this list), then per channel:
 *          i16 le history1, i16 le history2, EA-XA frames (15 bytes = 28 samples: info byte coefficient << 4 |
 *          shift, 14 bytes of nibbles high first; info 0xEE = raw frame of 61 bytes)
 *   'SCEl' end
 * A streaming thread (priority between the audio thread and the main thread) reads 32 KB chunks from the memory
 * stick, decodes blocks into a stereo PCM ring at the stream rate (32 kHz) and moves on to the next track of the
 * same kind at the end. The audio thread resamples the ring to 44.1 kHz in music_mix.
 *
 * Kind "list" plays the CD player's playlist (the original's race music: Music_SetPlaylist 0x4ae470 with the
 * config key 0x3c NUMPLAYLISTSONGS list 0x657cb8 at the race start 0x4155f4, then Music_Play 0x4ae4d0): in order,
 * or in random order when the playlist option says so (g_RandomPlaylist 0x657a5c); the front end's patterns
 * ("menu") are always shuffled in the original, here they run in order.
 */
#include <pspkernel.h>
#include <pspiofilemgr.h>
#include <pspfpu.h>
#include <stdio.h>
#include <string.h>
#include "game.h"

#define RING 16384               /* stereo frames (0.5 s at 32 kHz), power of two */
#define CHUNK (32 * 1024)
#define MAX_TRACKS 40
#define MAX_BLOCK_SAMPLES 4096

static const int s_xa[20] = {0, 240, 460, 392, 0, 0, -208, -220, 0, 1, 3, 4, 7, 8, 10, 11, 0, -1, -3, -4};

static char s_base[256];
static char s_ids[MAX_TRACKS][16];
static char s_titles[MAX_TRACKS][48];
static short s_secs[MAX_TRACKS];            /* track length in seconds, read on demand (-1 = not yet, 0 = unknown) */
static int s_ntracks;
static int s_pl[MAX_TRACKS], s_npl, s_pl_random;   /* playlist: track indices */
static volatile int s_pl_pos = -1, s_skip;
static volatile uint32_t s_track_w;                /* ring position where the current track's frames start */
static uint32_t s_rng = 12345;

static int16_t s_ring[RING * 2];
static volatile uint32_t s_w, s_r;          /* frame counters: producer (stream thread) / consumer (mixer) */
static volatile int s_flush;
static uint32_t s_frac;                     /* consumer position fraction, 16.16 */
static volatile int s_rate = 32000, s_vol = 96;   /* volume Q8 */

static volatile int s_run, s_req_gen, s_thread = -1;
static char s_req[16];                      /* requested kind ("game", "menu", "" = stop) */
static volatile int s_cur_track = -1;

static uint8_t s_buf[CHUNK + 8192];
static int s_len, s_pos;
static int16_t s_tmp[MAX_BLOCK_SAMPLES];

/* statistics */
static volatile uint32_t s_dec_us, s_io_us, s_frames, s_underruns, s_reads;

static void xa_decode(const uint8_t *p, const uint8_t *end, int ns, int16_t *dst) {
    int h1 = (int16_t)(p[0] | p[1] << 8), h2 = (int16_t)(p[2] | p[3] << 8);
    p += 4;
    for (int i = 0; i < ns && p < end;) {
        int info = p[0];
        if (info == 0xEE) {
            h1 = (int16_t)(p[1] << 8 | p[2]);
            h2 = (int16_t)(p[3] << 8 | p[4]);
            for (int j = 0; j < 28 && i < ns; j++, i++) dst[i] = (int16_t)(p[5 + 2 * j] << 8 | p[6 + 2 * j]);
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
            dst[i] = (int16_t)s;
            h2 = h1;
            h1 = s;
        }
        p += 15;
    }
}

static int fill(SceUID fd) {
    if (s_pos > 0) {
        memmove(s_buf, s_buf + s_pos, s_len - s_pos);
        s_len -= s_pos;
        s_pos = 0;
    }
    uint32_t t0 = sceKernelGetSystemTimeLow();
    int n = sceIoRead(fd, s_buf + s_len, CHUNK);
    s_io_us += sceKernelGetSystemTimeLow() - t0;
    s_reads++;
    if (n > 0) s_len += n;
    return n;
}

/* next track of kind after `after` (dir +1) or before it (dir -1) */
static int pick_track(const char *kind, int after, int dir) {
    if (!strcmp(kind, "list")) {
        int n = s_npl;
        if (n <= 0) return -1;
        int pos = s_pl_pos;
        if (s_pl_random && n > 1 && dir > 0) {
            s_rng = s_rng * 1103515245u + 12345u;
            pos = pos < 0 ? (int)((s_rng >> 8) % n) : (pos + 1 + (int)((s_rng >> 8) % (n - 1))) % n;
        } else
            pos = pos < 0 ? (dir > 0 ? 0 : n - 1) : (pos + dir + n) % n;
        s_pl_pos = pos;
        return s_pl[pos];
    }
    int k = strlen(kind);
    if (!k) return -1;
    for (int t = 1; t <= s_ntracks; t++) {
        int i = ((after < 0 && dir < 0 ? 0 : after) + dir * t + s_ntracks * 2) % s_ntracks;
        if (!strncmp(s_ids[i], kind, k)) return i;
    }
    return -1;
}

static void put_frames(const int16_t *l, const int16_t *r, int ns) {
    uint32_t w = s_w;
    for (int i = 0; i < ns; i++, w++) {
        int k = (w & (RING - 1)) * 2;
        s_ring[k] = l[i];
        s_ring[k + 1] = r[i];
    }
    s_w = w;
}

static int music_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    pspFpuSetEnable(0);
    static int16_t right[MAX_BLOCK_SAMPLES];
    SceUID fd = -1;
    int gen = 0, track = -1;
    char kind[16] = "";
    while (s_run) {
        if (gen != s_req_gen || (fd < 0 && kind[0] && track >= 0)) {
            int newreq = gen != s_req_gen;
            gen = s_req_gen;
            if (newreq) {
                int skip = s_skip;
                s_skip = 0;
                /* a new kind starts at its beginning, except the race playlist: the original's Music_Play picks a
                   random first song (rand + timeGetTime, 0x4ae65a) in random mode; in order every race continues with
                   the next song (until 2026-12-12 every race started with the first one) */
                if (!skip && strcmp(kind, s_req)) {
                    if (strcmp(s_req, "list")) s_pl_pos = -1;
                    else if (s_pl_random) s_pl_pos = -1;
                }
                strcpy(kind, s_req);
                s_flush = 1;   /* the mixer drops what is left of the old track */
                for (int i = 0; i < 50 && s_flush && s_run; i++) sceKernelDelayThread(2000);
                track = pick_track(kind, track, skip < 0 ? -1 : 1);
            }
            if (fd >= 0) sceIoClose(fd);
            fd = -1;
            s_len = s_pos = 0;
            s_cur_track = track;
            s_track_w = s_w;
            if (track >= 0) {
                char p[320];
                snprintf(p, sizeof(p), "%sdata/music/%s.sch", s_base, s_ids[track]);
                fd = sceIoOpen(p, PSP_O_RDONLY, 0);
                if (fd < 0) track = -1;
            }
            continue;
        }
        if (fd < 0) { sceKernelDelayThread(20000); continue; }
        if (RING - (s_w - s_r) < MAX_BLOCK_SAMPLES) { sceKernelDelayThread(8000); continue; }
        if (s_len - s_pos < 8 && fill(fd) <= 0 && s_len - s_pos < 8) goto next_track;
        uint8_t *b = s_buf + s_pos;
        uint32_t size = b[4] | b[5] << 8 | b[6] << 16 | (uint32_t)b[7] << 24;
        if (size < 8 || size > 8192) goto next_track;
        if ((uint32_t)(s_len - s_pos) < size) {
            fill(fd);
            if ((uint32_t)(s_len - s_pos) < size) goto next_track;
            b = s_buf + s_pos;
        }
        if (!memcmp(b, "SCHl", 4)) {
            /* PT header: read the sample rate */
            const uint8_t *p = b + 12, *e = b + size;
            while (p < e && *p != 0xFF) {
                int tag = *p++;
                if (tag == 0xFC || tag == 0xFD || tag == 0xFE) continue;
                int n = *p++, v = 0;
                for (int i = 0; i < n; i++) v = v << 8 | p[i];
                if (tag == 0x84 && v > 4000 && v < 50000) s_rate = v;
                p += n;
            }
        } else if (!memcmp(b, "SCDl", 4)) {
            uint32_t t0 = sceKernelGetSystemTimeLow();
            int ns = b[8] | b[9] << 8 | b[10] << 16 | b[11] << 24;
            uint32_t o0 = b[12] | b[13] << 8 | b[14] << 16 | (uint32_t)b[15] << 24;
            uint32_t o1 = b[16] | b[17] << 8 | b[18] << 16 | (uint32_t)b[19] << 24;
            if (ns > 0 && ns <= MAX_BLOCK_SAMPLES && 20 + o0 < size && 20 + o1 < size) {
                xa_decode(b + 20 + o0, b + size, ns, s_tmp);
                xa_decode(b + 20 + o1, b + size, ns, right);
                put_frames(s_tmp, right, ns);
                s_frames += ns;
            }
            s_dec_us += sceKernelGetSystemTimeLow() - t0;
        } else if (!memcmp(b, "SCEl", 4)) {
            goto next_track;
        }
        s_pos += size;
        continue;
    next_track:
        if (fd >= 0) sceIoClose(fd);
        fd = -1;
        track = pick_track(kind, track, 1);
    }
    if (fd >= 0) sceIoClose(fd);
    return 0;
}

int music_init(const char *base) {
    s_rng ^= sceKernelGetSystemTimeLow();   /* a different song order every start */
    strncpy(s_base, base, sizeof(s_base) - 1);
    char p[320], line[128];
    snprintf(p, sizeof(p), "%sdata/music/list.txt", s_base);
    FILE *f = fopen(p, "r");
    if (!f) return -1;
    s_ntracks = 0;
    while (s_ntracks < MAX_TRACKS && fgets(line, sizeof(line), f)) {
        int k = 0;
        if (sscanf(line, "%15s %n", s_ids[s_ntracks], &k) != 1) continue;
        snprintf(s_titles[s_ntracks], sizeof(s_titles[0]), "%s", line + k);
        char *e = s_titles[s_ntracks] + strlen(s_titles[s_ntracks]);
        while (e > s_titles[s_ntracks] && (e[-1] == '\n' || e[-1] == '\r' || e[-1] == ' ')) *--e = 0;
        s_secs[s_ntracks] = -1;
        s_ntracks++;
    }
    fclose(f);
    s_run = 1;
    s_thread = sceKernelCreateThread("music", music_thread, 0x18, 0x4000, PSP_THREAD_ATTR_USER, NULL);
    if (s_thread < 0) { s_run = 0; return s_thread; }
    sceKernelStartThread(s_thread, 0, NULL);
    return s_ntracks;
}

void music_play(const char *kind) {
    strncpy(s_req, kind, sizeof(s_req) - 1);
    s_req_gen++;
}

void music_set_volume(float v) { s_vol = (int)(v * 256.0f); }

const char *music_track(void) { int t = s_cur_track; return t >= 0 ? s_ids[t] : "-"; }
int music_current(void) { return s_cur_track; }
int music_count(void) { return s_ntracks; }
const char *music_id(int i) { return i >= 0 && i < s_ntracks ? s_ids[i] : ""; }
const char *music_title(int i) { return i >= 0 && i < s_ntracks ? s_titles[i] : ""; }

/* length in seconds from the stream header (PT tags 0x84 rate, 0x85 samples); read once per track */
int music_seconds(int i) {
    if (i < 0 || i >= s_ntracks) return 0;
    if (s_secs[i] < 0) {
        char p[320];
        uint8_t h[128];
        int rate = 0, ns = 0;
        snprintf(p, sizeof(p), "%sdata/music/%s.sch", s_base, s_ids[i]);
        SceUID fd = sceIoOpen(p, PSP_O_RDONLY, 0);
        int n = fd >= 0 ? sceIoRead(fd, h, sizeof(h)) : 0;
        if (fd >= 0) sceIoClose(fd);
        if (n > 16 && !memcmp(h, "SCHl", 4)) {
            const uint8_t *q = h + 12, *e = h + n;
            while (q + 2 <= e && *q != 0xFF) {
                int tag = *q++;
                if (tag == 0xFC || tag == 0xFD || tag == 0xFE) continue;
                int l = *q++, v = 0;
                for (int j = 0; j < l && q + j < e; j++) v = v << 8 | q[j];
                if (tag == 0x84) rate = v;
                if (tag == 0x85) ns = v;
                q += l;
            }
        }
        if (!rate) rate = 22050;   /* PT default */
        s_secs[i] = ns > 0 ? (short)(ns / rate) : 0;
    }
    return s_secs[i];
}

/* seconds of the current track played so far */
int music_elapsed(void) {
    if (s_cur_track < 0) return 0;
    int d = (int)(s_r - s_track_w);
    return d > 0 ? d / (s_rate ? s_rate : 32000) : 0;
}

void music_set_playlist(const int *ids, int n, int random) {
    int k = 0;
    for (int i = 0; i < n && k < MAX_TRACKS; i++) if (ids[i] >= 0 && ids[i] < s_ntracks) s_pl[k++] = ids[i];
    s_npl = k;
    s_pl_random = random;
    if (s_pl_pos >= k) s_pl_pos = -1;
}

/* next (d > 0) or previous (d < 0) track of the current kind */
void music_skip(int d) {
    s_skip = d < 0 ? -1 : 1;
    s_req_gen++;
}

/* audio thread: add n output frames (44.1 kHz) to the stereo accumulator */
void music_mix(int32_t *acc, int n, int out_rate) {
    if (s_flush) {
        s_r = s_w;
        s_frac = 0;
        s_flush = 0;
        return;
    }
    uint32_t step = (uint32_t)(((uint64_t)s_rate << 16) / out_rate);
    uint32_t need = (uint32_t)(((uint64_t)step * n + s_frac) >> 16) + 2;
    uint32_t r = s_r;
    if (s_w - r < need) {
        if (s_cur_track >= 0) s_underruns++;
        return;
    }
    uint32_t fr = s_frac;
    /* music master of the mix table: the race's game.spl [0] = 52, else the static default 80 (of 127; 0x5d14b0,
       0x4ab20e), on top of the option level in s_vol */
    int vol = s_req[0] == 'm' ? (s_vol * 80) / 127 : (s_vol * 52) / 127;
    for (int i = 0; i < n; i++) {
        int k0 = (r & (RING - 1)) * 2, k1 = ((r + 1) & (RING - 1)) * 2;
        int f = fr >> 4;   /* 12-bit fraction */
        int l = s_ring[k0] + (((s_ring[k1] - s_ring[k0]) * f) >> 12);
        int rr = s_ring[k0 + 1] + (((s_ring[k1 + 1] - s_ring[k0 + 1]) * f) >> 12);
        acc[2 * i] += (l * vol) >> 8;
        acc[2 * i + 1] += (rr * vol) >> 8;
        fr += step;
        r += fr >> 16;
        fr &= 0xFFFF;
    }
    s_frac = fr;
    s_r = r;
}

void music_stats(MusicStats *st, int reset) {
    uint32_t fr = s_frames;
    /* per 11.6 ms of output = 512 frames at 44.1 kHz = 512 * rate / 44100 stream frames */
    float blocks = fr ? fr * 44100.0f / (512.0f * s_rate) : 0;
    st->dec_ms = blocks > 0 ? s_dec_us * 1e-3f / blocks : 0;
    st->io_ms = blocks > 0 ? s_io_us * 1e-3f / blocks : 0;
    st->underruns = s_underruns;
    st->reads = s_reads;
    if (reset) s_dec_us = s_io_us = s_frames = s_underruns = s_reads = 0;
}
