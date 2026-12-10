/* Engine audio: a mixer thread on the main CPU, 44.1 kHz stereo, 512-frame blocks.
 *
 * Each car plays the game's own engine recordings (tools/convert.py -> data/sound/<bank>.snd): looped samples
 * recorded at known rpm, crossfaded over the rpm axis with the game's volume curves (ELT/ECT = exterior on/off
 * throttle, CLT/CCT = cockpit on/off throttle) and pitched by rpm / recording rpm. The on/off throttle sets are
 * blended by the throttle. The player's car uses all eight exterior slots (two recording sets) or the cockpit
 * tables in the bumper view; opponents use the first four exterior slots.
 * Effects (data/sound/sfx.snd, from SND_coll.bnk): per car a tyre skid loop and a wall scrape loop, plus a pool
 * of one-shot impact sounds. Without the file the skid falls back to filtered noise.
 */
#include <pspkernel.h>
#include <pspaudio.h>
#include <pspfpu.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include "game.h"
#include "movie.h"

#define RATE 44100
#define BLOCK 512
#define NV MAX_CARS
#define MAX_BANKS 10
#define FRAC 12
#define AXIS_PER_REDLINE 447.0f   /* volume curve index at the redline (calibrated on the 993) */

typedef struct { uint32_t off, len, ls, le, rate; float rpm; } SndRec;
typedef struct {
    int32_t idx[8];
    uint8_t vol[8][512];
} SndTable;

typedef struct {
    uint8_t *blob;
    int nsamp;
    const SndTable *tab;  /* 4 tables: ELT, ECT, CLT, CCT */
    const SndRec *rec;
    int shift, horn;      /* extra samples (.snd version 2): gear shift one-shot, horn loop; -1 none */
    char name[16];
} Bank;

typedef struct { uint32_t off, len, ls, le, rate; } FxRec;
/* squeal: slots 0x28..0x2f (index = slot - 0x28), rumble: 0x11..0x20 (index = surface class); empty records have len 0;
   FxRec.rate carries the pitch range (PT tag 0x0a, semitones) in its top byte */
enum { FX_SKID, FX_SCRAPE, FX_IMPACT, FX_SQUEAL, FX_RUMBLE, FX_N };
#define FX_RATE(r) ((r)->rate & 0xFFFFFFu)
static uint8_t *s_fx_blob;
static const FxRec *s_fx_rec;
static uint32_t s_fx_first[FX_N], s_fx_count[FX_N];

#define NSHOT 8
typedef struct { volatile int rec; const int16_t *pcm; uint32_t end, pos, step; int gl, gr; } Shot;   /* rec < 0: free */
static Shot s_shot[NSHOT];
static uint32_t s_shot_rng = 1;

typedef struct {
    volatile int bank, mode;
    volatile float rpm, redline, load, vol, pan, squeal, scrape, squeal_pitch, rumble, rumble_pitch;
    volatile int squeal_idx, rumble_idx, horn;   /* sample in FX_SQUEAL / FX_RUMBLE, -1: the plain skid loop / none */
    uint32_t fx_pos[4];
    int32_t fx_gain[4];
    int fx_rec[4];   /* [3]: horn */                          /* record playing (a change restarts the loop) */
    uint32_t pos[4][8];
    int32_t gain[4][8];   /* Q15 of the previous block (ramped to the new value) */
    float cur_vol, cur_pan;
} Voice;

static int s_streams;
static Bank s_banks[MAX_BANKS];
static int s_nbanks;
static Voice s_v[NV];
static int16_t __attribute__((aligned(64))) s_buf[2][BLOCK * 2];
static int32_t s_mono[BLOCK], s_acc[BLOCK * 2];
static volatile int s_nvoices, s_run;
static int s_ch = -1, s_thread = -1;
static volatile float s_cpu_ms;
static uint32_t s_rng = 0x12345678u;

static inline int noise(void) {
    s_rng = s_rng * 1664525u + 1013904223u;
    return (int)(s_rng >> 16) - 32768;
}

/* ---- banks (main thread; voices are stopped while banks change) ---- */
int audio_bank_load(const char *path, const char *name) {
    for (int i = 0; i < s_nbanks; i++)
        if (!strcmp(s_banks[i].name, name)) return i;
    if (s_nbanks >= MAX_BANKS) return -1;
    FILE *f = fopen(path, "rb");
    if (!f) return -2;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *p = memalign(64, n);
    if (!p || (int)fread(p, 1, n, f) != n) { fclose(f); free(p); return -3; }
    fclose(f);
    if (memcmp(p, "NF5S", 4)) { free(p); return -4; }
    Bank *b = &s_banks[s_nbanks];
    b->blob = p;
    b->nsamp = (int)((uint32_t *)p)[2];
    b->tab = (const SndTable *)(p + 16);
    b->rec = (const SndRec *)(p + 16 + 4 * sizeof(SndTable));
    uint32_t ver = ((uint32_t *)p)[1], ex = ((uint32_t *)p)[3];
    b->shift = b->horn = -1;
    if (ver >= 2 && ex > 0 && (int)ex + 2 <= b->nsamp) {
        if (b->rec[ex].len > 1) b->shift = (int)ex;
        if (b->rec[ex + 1].len > 1) b->horn = (int)ex + 1;
    }
    strncpy(b->name, name, 15);
    b->name[15] = 0;
    return s_nbanks++;
}

int audio_banks_bytes(void) {
    int n = 0;
    for (int i = 0; i < s_nbanks; i++) {
        const SndRec *r = &s_banks[i].rec[s_banks[i].nsamp - 1];
        n += r->off + r->len * 2;
    }
    return n;
}

void audio_banks_free(void) {
    audio_set_voices(0);
    sceKernelDelayThread(40000);   /* the mixer finishes its current block */
    for (int i = 0; i < s_nbanks; i++) free(s_banks[i].blob);
    memset(s_banks, 0, sizeof(s_banks));
    s_nbanks = 0;
}

/* ---- effects ---- */
int audio_sfx_load(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *p = memalign(64, n);
    if (!p || (int)fread(p, 1, n, f) != n) { fclose(f); free(p); return -2; }
    fclose(f);
    uint32_t *h = (uint32_t *)p;
    if (memcmp(p, "NF5X", 4) || h[2] < 3 || h[2] > FX_N) { free(p); return -3; }
    int ne = (int)h[2];   /* older files: skid, scrape, impact only */
    for (int e = 0; e < FX_N; e++) {
        s_fx_first[e] = e < ne ? h[4 + 2 * e] : 0;
        s_fx_count[e] = e < ne ? h[5 + 2 * e] : 0;
    }
    s_fx_rec = (const FxRec *)(p + 16 + 8 * ne);
    s_fx_blob = p;
    for (int i = 0; i < NSHOT; i++) s_shot[i].rec = -1;
    return (int)h[3];
}

/* one-shot impact: strength 0..1 picks a harder sample and the pitch, vol/pan from the listener */
/* option levels (Audio.EngineLevel / SfxLevel, 0..127 -> 0..1), read by the mixer */
volatile float g_audio_engine = 1.0f, g_audio_sfx = 1.0f, g_audio_speech = 1.0f;

/* announcer clip (speech.c): mono 16-bit, centred; a new clip replaces the current one */
static const int16_t *volatile s_sp;
static volatile uint32_t s_sp_len, s_sp_step;
static uint32_t s_sp_pos;

void audio_speech_play(const int16_t *pcm, uint32_t n, uint32_t rate) {
    s_sp = NULL;
    s_sp_pos = 0;
    s_sp_len = n;
    s_sp_step = (uint32_t)((float)rate / RATE * (1 << FRAC));
    if (pcm && n > 2) s_sp = pcm;
}

static void mix_speech(void) {
    const int16_t *pcm = s_sp;
    if (!pcm) return;
    uint32_t end = (s_sp_len - 1) << FRAC, pos = s_sp_pos, step = s_sp_step;
    int g = (int)(g_audio_speech * 256.0f);
    for (int j = 0; j < BLOCK; j++) {
        if (pos >= end) { s_sp = NULL; break; }
        uint32_t ip = pos >> FRAC, fr = pos & ((1 << FRAC) - 1);
        int v = pcm[ip] + (((pcm[ip + 1] - pcm[ip]) * (int)fr) >> FRAC);
        v = (v * g) >> 8;
        s_acc[2 * j] += v;
        s_acc[2 * j + 1] += v;
        pos += step;
    }
    s_sp_pos = pos;
    s_streams++;
}

void audio_sfx_impact(float strength, float vol, float pan) {
    if (!s_fx_blob || !s_fx_count[FX_IMPACT] || vol < 0.02f) return;
    int slot = -1;
    for (int i = 0; i < NSHOT; i++) if (s_shot[i].rec < 0) { slot = i; break; }
    if (slot < 0) return;
    s_shot_rng = s_shot_rng * 1103515245u + 12345u;
    uint32_t c = s_fx_count[FX_IMPACT];
    int k = (int)((s_shot_rng >> 16) % c);
    const FxRec *r = &s_fx_rec[s_fx_first[FX_IMPACT] + k];
    float pitch = 0.9f + 0.2f * ((s_shot_rng >> 8) & 255) / 255.0f;
    if (vol > 1) vol = 1;
    if (pan < -1) pan = -1;
    if (pan > 1) pan = 1;
    float g = vol * g_audio_sfx * (0.35f + 0.65f * (strength > 1 ? 1 : strength));
    Shot *s = &s_shot[slot];
    s->pos = 0;
    s->pcm = (const int16_t *)(s_fx_blob + r->off);
    s->end = (r->len - 1) << FRAC;
    s->step = (uint32_t)((float)FX_RATE(r) / RATE * pitch * (1 << FRAC));
    s->gl = (int)(g * (1.0f - pan * 0.6f) * 256);
    s->gr = (int)(g * (1.0f + pan * 0.6f) * 256);
    s->rec = s_fx_first[FX_IMPACT] + k;
}

/* gear shift of a car (engine bank sample, e.g. P993Shft): one-shot at the car's volume/pan */
void audio_shift(int bank, float vol, float pan) {
    if (bank < 0 || bank >= s_nbanks || vol < 0.03f) return;
    const Bank *b = &s_banks[bank];
    if (b->shift < 0) return;
    int slot = -1;
    for (int i = 0; i < NSHOT; i++) if (s_shot[i].rec < 0) { slot = i; break; }
    if (slot < 0) return;
    const SndRec *r = &b->rec[b->shift];
    if (vol > 1) vol = 1;
    if (pan < -1) pan = -1;
    if (pan > 1) pan = 1;
    float g = vol * g_audio_engine * 0.5f;
    Shot *s = &s_shot[slot];
    s->pos = 0;
    s->pcm = (const int16_t *)(b->blob + r->off);
    s->end = (r->len - 1) << FRAC;
    s->step = (uint32_t)((float)r->rate / RATE * (1 << FRAC));
    s->gl = (int)(g * (1.0f - pan * 0.6f) * 256);
    s->gr = (int)(g * (1.0f + pan * 0.6f) * 256);
    s->rec = 0x10000 + b->shift;
}

static void mix_shots(void) {
    for (int i = 0; i < NSHOT; i++) {
        Shot *s = &s_shot[i];
        int ri = s->rec;
        if (ri < 0) continue;
        const int16_t *pcm = s->pcm;
        uint32_t end = s->end, pos = s->pos;
        for (int j = 0; j < BLOCK; j++) {
            if (pos >= end) { s->rec = -1; break; }
            uint32_t ip = pos >> FRAC, fr = pos & ((1 << FRAC) - 1);
            int v = pcm[ip] + (((pcm[ip + 1] - pcm[ip]) * (int)fr) >> FRAC);
            s_acc[2 * j] += (v * s->gl) >> 8;
            s_acc[2 * j + 1] += (v * s->gr) >> 8;
            pos += s->step;
        }
        s->pos = pos;
        s_streams++;
    }
}

/* looped effect (skid/scrape) of a voice into s_mono; returns 1 if it played */
/* looped sample in loop slot k of a voice into s_mono; key identifies the sample (a change restarts it) */
static int mix_loop(Voice *vo, int k, int key, const int16_t *pcm, uint32_t ls0, uint32_t le0, uint32_t rate, int g1,
                    float pitch) {
    if (key != vo->fx_rec[k]) { vo->fx_rec[k] = key; vo->fx_pos[k] = 0; vo->fx_gain[k] = 0; }   /* new sample: fade in */
    int g0 = vo->fx_gain[k];
    vo->fx_gain[k] = g1;
    if (g0 < 64 && g1 < 64) { vo->fx_pos[k] = 0; return 0; }
    uint32_t step = (uint32_t)((float)rate / RATE * pitch * (1 << FRAC));
    uint32_t le = le0 << FRAC, span = (le0 - ls0) << FRAC, pos = vo->fx_pos[k];
    if (pos >= le) pos = ls0 << FRAC;
    int dg = (g1 - g0) / BLOCK, g = g0;
    for (int i = 0; i < BLOCK; i++) {
        uint32_t ip = pos >> FRAC, fr = pos & ((1 << FRAC) - 1);
        int v = pcm[ip] + (((pcm[ip + 1] - pcm[ip]) * (int)fr) >> FRAC);
        s_mono[i] += (v * g) >> 15;
        g += dg;
        pos += step;
        if (pos >= le) pos -= span;
    }
    vo->fx_pos[k] = pos;
    s_streams++;
    return 1;
}

/* looped effect of sfx.snd (skid/squeal/scrape/rumble) */
static int mix_fx_loop(Voice *vo, int k, int ev, int idx, float amount, float pitch) {
    if (idx < 0 || (uint32_t)idx >= s_fx_count[ev]) idx = 0;
    int ri = (int)s_fx_first[ev] + idx;
    const FxRec *r = &s_fx_rec[ri];
    int g1 = s_fx_count[ev] && r->len > 1 ? (int)((amount > 1 ? 1 : amount) * 0.5f * g_audio_sfx * 32767.0f) : 0;
    if (r->len <= 1 || r->le <= r->ls) { vo->fx_gain[k] = 0; return 0; }
    return mix_loop(vo, k, ri, (const int16_t *)(s_fx_blob + r->off), r->ls, r->le, FX_RATE(r), g1, pitch);
}

/* ---- mixer ---- */
static void mix_stream(const Bank *b, int si, uint32_t *ppos, float ratio, int g0, int g1) {
    const SndRec *r = &b->rec[si];
    const int16_t *s = (const int16_t *)(b->blob + r->off);
    uint32_t step = (uint32_t)((float)r->rate * (1.0f / RATE) * ratio * (1 << FRAC));
    uint32_t le = r->le << FRAC, span = (r->le - r->ls) << FRAC;
    uint32_t pos = *ppos;
    if (pos >= le) pos = r->ls << FRAC;     /* new stream: start at the loop start */
    int dg = (g1 - g0) / BLOCK, g = g0;
    for (int i = 0; i < BLOCK; i++) {
        uint32_t ip = pos >> FRAC, fr = pos & ((1 << FRAC) - 1);
        int a = s[ip], c = s[ip + 1];
        int v = a + (((c - a) * (int)fr) >> FRAC);
        s_mono[i] += (v * g) >> 15;
        g += dg;
        pos += step;
        if (pos >= le) pos -= span;
    }
    *ppos = pos;
}

/* maxslot: samples per set allowed for this voice (the strongest ones); 0 = silent (fades out) */
static void mix_voice(Voice *vo, int maxslot) {
    int bi = vo->bank;
    memset(s_mono, 0, sizeof(s_mono));
    int any = 0;
    if (bi >= 0 && bi < s_nbanks && vo->redline > 0) {
        const Bank *b = &s_banks[bi];
        float rpm = vo->rpm, load = vo->load;
        if (load < 0) load = 0;
        if (load > 1) load = 1;
        float fi = rpm / vo->redline * AXIS_PER_REDLINE;
        if (fi < 0) fi = 0;
        if (fi > 509) fi = 509;
        int i0 = (int)fi, i1 = i0 < 509 ? i0 + 1 : i0;
        float fr = fi - i0;
        int mode = vo->mode;                 /* 0 player exterior, 1 opponent, 2 cockpit */
        int t0 = mode == 2 ? 2 : 0, nslot = mode == 0 ? 8 : 4;
        float scale = mode == 0 ? 0.40f : 0.55f;
        float audible = vo->vol > vo->cur_vol ? vo->vol : vo->cur_vol;
        for (int set = 0; set < 2; set++) {
            int t = t0 + set;
            const SndTable *tab = &b->tab[t];
            float w = set == 0 ? load : 1.0f - load;
            int gs[8];
            for (int k = 0; k < 8; k++) {
                int si = tab->idx[k];
                gs[k] = 0;
                if (k < nslot && si >= 0 && si < b->nsamp) {
                    float v = (tab->vol[k][i0] + (tab->vol[k][i1] - tab->vol[k][i0]) * fr) * (1.0f / 127.0f);
                    gs[k] = (int)(v * w * scale * g_audio_engine * 32767.0f);
                }
            }
            if (maxslot < nslot) {
                /* keep only the maxslot strongest samples of this set */
                int drop[8];
                for (int k = 0; k < 8; k++) {
                    int stronger = 0;
                    for (int j = 0; j < 8; j++) stronger += gs[j] > gs[k] || (gs[j] == gs[k] && j < k);
                    drop[k] = stronger >= maxslot;
                }
                for (int k = 0; k < 8; k++) if (drop[k]) gs[k] = 0;
            }
            for (int k = 0; k < 8; k++) {
                int si = tab->idx[k], g1 = gs[k];
                int g0 = vo->gain[t][k];
                vo->gain[t][k] = g1;
                /* inaudible at this distance (gain x voice volume below -54 dB): skip */
                if (g0 * audible < 64 && g1 * audible < 64) { vo->pos[t][k] = 0xFFFFFFFFu; continue; }
                float ratio = rpm / b->rec[si < 0 ? 0 : si].rpm;
                if (ratio < 0.25f) ratio = 0.25f;
                if (ratio > 3.0f) ratio = 3.0f;
                mix_stream(b, si < 0 ? 0 : si, &vo->pos[t][k], ratio, g0, g1);
                s_streams++;
                any = 1;
            }
        }
    }
    if (s_fx_blob) {
        int sqi = vo->squeal_idx;
        if (sqi >= 0 && (uint32_t)sqi < s_fx_count[FX_SQUEAL])
            any |= mix_fx_loop(vo, 0, FX_SQUEAL, sqi, vo->squeal, vo->squeal_pitch > 0 ? vo->squeal_pitch : 1.0f);
        else any |= mix_fx_loop(vo, 0, FX_SKID, 0, vo->squeal, vo->squeal_pitch > 0 ? vo->squeal_pitch : 1.0f);
        any |= mix_fx_loop(vo, 1, FX_SCRAPE, 0, vo->scrape, 0.8f + 0.2f * vo->scrape);
        if (s_fx_count[FX_RUMBLE] && vo->rumble_idx >= 0)
            any |= mix_fx_loop(vo, 2, FX_RUMBLE, vo->rumble_idx, vo->rumble, vo->rumble_pitch > 0 ? vo->rumble_pitch : 1.0f);
    }
    {   /* horn (engine bank sample, looped while held) */
        int bk = vo->bank;
        if (bk >= 0 && bk < s_nbanks && s_banks[bk].horn >= 0 && (vo->horn || vo->fx_gain[3])) {
            const Bank *hb = &s_banks[bk];
            const SndRec *r = &hb->rec[hb->horn];
            int g1 = vo->horn ? (int)(0.5f * g_audio_engine * 32767.0f) : 0;
            any |= mix_loop(vo, 3, 0x10000 + bk, (const int16_t *)(hb->blob + r->off), r->ls, r->le, r->rate, g1, 1.0f);
        }
    }
    int sq = s_fx_blob ? 0 : (int)(vo->squeal * 2500.0f);
    if (sq > 0) {
        int32_t lp = 0;
        for (int i = 0; i < BLOCK; i++) { lp += ((noise() >> 2) - lp) >> 2; s_mono[i] += (lp * sq) >> 12; }
        any = 1;
    }
    float v0 = vo->cur_vol, v1 = vo->vol, p0 = vo->cur_pan, p1 = vo->pan;
    vo->cur_vol = v1;
    vo->cur_pan = p1;
    if (!any) return;
    int gl0 = (int)(v0 * (1.0f - p0 * 0.6f) * 256), gr0 = (int)(v0 * (1.0f + p0 * 0.6f) * 256);
    int gl1 = (int)(v1 * (1.0f - p1 * 0.6f) * 256), gr1 = (int)(v1 * (1.0f + p1 * 0.6f) * 256);
    for (int i = 0; i < BLOCK; i++) {
        int gl = gl0 + (((gl1 - gl0) * i) >> 9), gr = gr0 + (((gr1 - gr0) * i) >> 9);
        s_acc[i * 2] += (s_mono[i] * gl) >> 8;
        s_acc[i * 2 + 1] += (s_mono[i] * gr) >> 8;
    }
}

static volatile float s_streams_avg;
#define FULL_VOICES 3
#define QUIET 0.04f

static void mix_block(int16_t *out) {
    memset(s_acc, 0, sizeof(s_acc));
    int nv = s_nvoices;
    s_streams = 0;
    /* stream budget: the player gets all samples, the FULL_VOICES loudest others 4, the rest 2 per set,
       voices quieter than QUIET none (they fade out over one block) */
    for (int v = 0; v < nv; v++) {
        int maxslot = 8;
        if (v > 0) {
            float a = s_v[v].vol;
            int louder = 0;
            for (int j = 1; j < nv; j++) louder += s_v[j].vol > a || (s_v[j].vol == a && j < v);
            maxslot = a < QUIET ? 0 : louder < FULL_VOICES ? 4 : 2;
        }
        mix_voice(&s_v[v], maxslot);
    }
    if (s_fx_blob) mix_shots();
    mix_speech();
    music_mix(s_acc, BLOCK, RATE);
    movie_mix(s_acc, BLOCK, RATE);
    s_streams_avg = s_streams_avg * 0.95f + s_streams * 0.05f;
    for (int i = 0; i < BLOCK * 2; i++) {
        int s = s_acc[i];
        out[i] = s > 32767 ? 32767 : s < -32768 ? -32768 : s;
    }
}

static int audio_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    pspFpuSetEnable(0);
    int k = 0;
    float avg = 0;
    while (s_run) {
        uint32_t t0 = sceKernelGetSystemTimeLow();
        mix_block(s_buf[k]);
        float ms = (sceKernelGetSystemTimeLow() - t0) * 1e-3f;
        avg = avg * 0.95f + ms * 0.05f;
        s_cpu_ms = avg;
        sceAudioOutputBlocking(s_ch, PSP_AUDIO_VOLUME_MAX, s_buf[k]);
        k ^= 1;
    }
    return 0;
}

int audio_start(void) {
    if (s_run) return 1;
    memset(s_v, 0, sizeof(s_v));
    for (int i = 0; i < NV; i++) {
        s_v[i].bank = -1;
        s_v[i].squeal_idx = s_v[i].rumble_idx = -1;
        s_v[i].fx_rec[0] = s_v[i].fx_rec[1] = s_v[i].fx_rec[2] = s_v[i].fx_rec[3] = -1;
        memset(s_v[i].pos, 0xFF, sizeof(s_v[i].pos));
    }
    s_ch = sceAudioChReserve(PSP_AUDIO_NEXT_CHANNEL, BLOCK, PSP_AUDIO_FORMAT_STEREO);
    if (s_ch < 0) return s_ch;
    s_run = 1;
    s_thread = sceKernelCreateThread("audio", audio_thread, 0x12, 0x4000, PSP_THREAD_ATTR_USER, NULL);
    if (s_thread < 0) { s_run = 0; sceAudioChRelease(s_ch); return s_thread; }
    sceKernelStartThread(s_thread, 0, NULL);
    return 1;
}

void audio_stop(void) {
    if (!s_run) return;
    s_run = 0;
    sceKernelWaitThreadEnd(s_thread, NULL);
    sceKernelDeleteThread(s_thread);
    sceAudioChRelease(s_ch);
}

void audio_set_voices(int n) { s_nvoices = n > NV ? NV : n; }

void audio_set_voice(int i, int bank, int mode, float rpm, float redline, float load, float vol, float pan,
                     float squeal) {
    if (i < 0 || i >= NV) return;
    Voice *v = &s_v[i];
    v->bank = bank;
    v->mode = mode;
    v->rpm = rpm;
    v->redline = redline;
    v->load = load;
    v->vol = vol;
    v->pan = pan < -1 ? -1 : pan > 1 ? 1 : pan;
    v->squeal = squeal > 1 ? 1 : squeal;
}

void audio_set_squeal_pitch(int i, float pitch) {
    if (i < 0 || i >= NV) return;
    s_v[i].squeal_pitch = pitch;
}

void audio_set_horn(int i, int on) {
    if (i < 0 || i >= NV) return;
    s_v[i].horn = on;
}

void audio_set_squeal_sample(int i, int idx) {
    if (i < 0 || i >= NV) return;
    s_v[i].squeal_idx = idx;
}

void audio_set_rumble(int i, int idx, float amount, float pitch) {
    if (i < 0 || i >= NV) return;
    s_v[i].rumble_idx = idx;
    s_v[i].rumble = amount < 0 ? 0 : amount > 1 ? 1 : amount;
    s_v[i].rumble_pitch = pitch;
}

int audio_fx_range(int rumble, int idx) {
    int ev = rumble ? FX_RUMBLE : FX_SQUEAL;
    if (!s_fx_blob || idx < 0 || (uint32_t)idx >= s_fx_count[ev]) return 0;
    return (int)(s_fx_rec[s_fx_first[ev] + idx].rate >> 24);
}

void audio_set_scrape(int i, float scrape) {
    if (i < 0 || i >= NV) return;
    s_v[i].scrape = scrape < 0 ? 0 : scrape > 1 ? 1 : scrape;
}

float audio_cpu_ms(void) { return s_cpu_ms; }
float audio_streams(void) { return s_streams_avg; }
