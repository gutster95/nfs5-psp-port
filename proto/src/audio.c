/* Engine audio: a mixer thread on the main CPU, 44.1 kHz stereo, 512-frame blocks.
 *
 * Engine sounds follow the original's mixer (EngineAudio_PushState 0x4ac780 + EngineAudio_Mix 0x4ac290, as
 * recovered by prsche-disasm engine_mixer.rs): every bank has 32 looped voices (.ect/.elt exterior off-load/load
 * 0..15, .cct/.clt cockpit 16..31) with a volume curve over 512 rpm bins. Per update the rpm bin
 * (spl[9] x rpm/redline), the load crossfade (smoothed throttle) and the group crossfade (slots < 0x40 = exhaust
 * recordings, >= 0x40 = engine bay; spl per view mode, front/back of the listener) give each voice a target volume
 * 0..127 through the equal-power table 0x5d1764; volumes slew by at most 8 per update. All voices play at one pitch,
 * spl[8] x (rpm/redline + 0.2) on top of each sample's detune (root note / fine tune, applied by the converter).
 * The .spl record (13 ints per sim variant) carries the per-car levels. The start sample fades the loops in.
 * Effects (data/sound/sfx.snd, from SND_coll.bnk): per car a tyre skid loop and a wall scrape loop, plus a pool
 * of one-shot impact sounds. Without the file the skid falls back to filtered noise.
 */
#include <pspkernel.h>
#include <pspaudio.h>
#include <pspfpu.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include "game.h"
#include "movie.h"

#define RATE 44100
#define BLOCK 512
#define NV MAX_CARS
#define MAX_BANKS 16
#define FRAC 12
#define EV 32               /* engine voices per bank */
#define ENGINE_UPDATE_HZ 33.3f   /* the original consumes one pushed state every third ~100 Hz audio tick */
/* Mix scale: the original plays every source on one scale (engine voices, effects, music and speech at volume
   127 = full level, 0x589df0 / DirectSound), so they share MIX_LEVEL here (-6 dB headroom; the output limiter
   catches the rest). Until 2026-12-14 the engine voices were at 0.18 against music 0.55 and effects 1.0: the engine
   was 15 dB too quiet against the rest and the music drowned it (user, PSP). */
#define MIX_LEVEL 0.6f
#define ENGINE_LEVEL MIX_LEVEL  /* output scale of one voice at volume 127 and patch gain 1 */
/* The race mix table GameData/Sounds/game.spl (15 i32, loaded to 0x5d14b0; replay.spl in replays) scales each
   source against its option level (0..127): music [0] 52 x level >> 7 (0x4ab20e), speech [1]/[4] 127 x level x 85
   >> 14 (0x4a8300), engine [6] 16 x level x 85 >> 7 x listener >> 14 (0x4aa91a, EngineAudio_PushState), effects
   [9] 107 / rumble [7] 110 / horns [8] 96 x level x event volume x 85 >> 21 (Sfx_PlayEvent 0x4a9940..). As a share
   of full level with every option at 127: */
#define MIX_MUSIC  (52.0f / 127.0f)
#define MIX_SPEECH (127.0f * 127.0f * 85.0f / 16384.0f / 127.0f)
#define MIX_SFX    (107.0f * 127.0f * 85.0f / 2097152.0f)
#define MIX_RUMBLE (110.0f * 127.0f * 85.0f / 2097152.0f)
#define MIX_HORN   (96.0f * 127.0f * 85.0f / 2097152.0f)
#define SPL_ENGINE 16   /* game.spl [6] (replay.spl 10); the port had the static default 20 */

/* .snd v3 (tools/convert.py build_sound) */
typedef struct { int32_t sample; int16_t start, end; uint8_t slot, pad[3]; uint8_t vol[512]; } SndVoice;
typedef struct { uint32_t off, len, ls, le; float rate, gain; } SndRec;   /* rate at pitch 1.0, patch gain */
enum { EX_SHIFT, EX_HORN, EX_START, EX_STOP = EX_START + 3, EX_N = EX_STOP + 3 };

typedef struct {
    uint8_t *blob;
    int nsamp;
    const SndVoice *voice;   /* EV voices */
    const SndRec *rec;
    int ex[EX_N];            /* extra samples (shift, horn, start 0..2, stop 0..2); -1 none */
    int nuse, size, lite;    /* samples loaded (lite: exterior voices + shift only), bytes */
    char name[16];
} Bank;

/* g_EngineXfadeTable 0x5d1764 */
static const uint8_t s_xfade[129] = {
    0, 3, 7, 10, 13, 16, 19, 22, 24, 27, 29, 31, 33, 35, 37, 39, 41, 43, 45, 46, 48, 50, 51, 53,
    54, 55, 57, 58, 60, 61, 62, 63, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 80,
    81, 82, 83, 84, 84, 85, 86, 87, 88, 88, 89, 90, 91, 91, 92, 93, 94, 94, 95, 96, 96, 97, 98, 98,
    99, 100, 100, 101, 101, 102, 103, 103, 104, 104, 105, 106, 106, 107, 107, 108, 108, 109, 109,
    110, 110, 111, 111, 112, 112, 113, 113, 114, 114, 115, 115, 116, 116, 117, 117, 118, 118, 119,
    119, 119, 120, 120, 121, 121, 122, 122, 122, 123, 123, 124, 124, 125, 125, 125, 126, 127, 127,
};
static inline int xfade(int i) { return s_xfade[i < 0 ? 0 : i > 128 ? 128 : i]; }
/* EngineAudio_Load defaults (used without a .spl) */
static const int32_t s_spl_default[13] = {0x32, 0, 0x46, 0x14, 0x40, 0x80, 0x80, 0xaa, 0x50, 0x68, 0x19, 0xdc, 0x1e};

typedef struct { uint32_t off, len, ls, le, rate; } FxRec;
/* squeal: slots 0x28..0x2f (index = slot - 0x28), rumble: 0x11..0x20 (index = surface class); empty records have len 0;
   FxRec.rate carries the pitch range (PT tag 0x0a, semitones) in its top byte */
/* ONESHOT: contact sounds, SND_coll slots 0x30..0x7f (index = slot - 0x30), chosen by orig_contact_slot */
enum { FX_SKID, FX_SCRAPE, FX_IMPACT, FX_SQUEAL, FX_RUMBLE, FX_ONESHOT, FX_THUNDER, FX_N };   /* IMPACT: empty since the original contact sounds */
#define FX_RATE(r) ((r)->rate & 0xFFFFFFu)
static uint8_t *s_fx_blob;
static const FxRec *s_fx_rec;
static uint32_t s_fx_first[FX_N], s_fx_count[FX_N];

#define NSHOT 8
#define NCONTACT 2   /* shots 0..1: contact sounds (the original plays them on one channel, 0x33: a new one replaces it) */
typedef struct { volatile int rec; const int16_t *pcm; uint32_t end, pos, step; int gl, gr; } Shot;   /* rec < 0: free */
static Shot s_shot[NSHOT];

typedef struct {
    volatile int bank, mode;   /* mode = original view mode: 0 cockpit, 1 bumper, 2 tail cameras, 3 other */
    volatile float rpm, redline, load, vol, pan, squeal, scrape, squeal_pitch, rumble, rumble_pitch, front_back;
    volatile int squeal_idx, rumble_idx, horn;   /* sample in FX_SQUEAL / FX_RUMBLE, -1: the plain skid loop / none */
    volatile int shift_req, start_req;           /* upshift (throttle cut), engine start (start sample) */
    int32_t spl[13];
    float level[4];        /* loudness match per view mode (data/sound/levels.txt; port addition) */
    uint32_t fx_pos[4];
    int32_t fx_gain[4];
    int fx_rec[4];   /* [3]: horn */                          /* record playing (a change restarts the loop) */
    /* engine mixer state */
    float acc;               /* time to the next mixer update */
    int thr, gear_phase;     /* smoothed throttle 0..255 (CarSound_Update 0x4aa050), upshift phase 5..1 */
    int ev[EV];              /* voice volumes 0..127 (+0x44) */
    int gain0[EV];           /* Q15 gain of the previous block (ramped) */
    uint32_t pos[EV];
    int start;               /* 0 running, 1 start sample playing */
    uint32_t st_pos;
    int st_gain;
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
/* lite: only the file's first part (exterior voices + gear shift, header word 3), for cars other than the player;
   a bank loaded lite is reloaded whole when the player's car needs it */
int audio_bank_load(const char *path, const char *name, int lite) {
    int slot = s_nbanks;
    for (int i = 0; i < s_nbanks; i++)
        if (!strcmp(s_banks[i].name, name)) {
            if (lite || !s_banks[i].lite) return i;
            slot = i;   /* reload whole */
        }
    if (slot >= MAX_BANKS) return -1;
    FILE *f = fopen(path, "rb");
    if (!f) return -2;
    uint32_t h[4];
    if (fread(h, 4, 4, f) != 4 || memcmp(h, "NF5S", 4)) { fclose(f); return -4; }
    if (h[1] != 3) { fclose(f); return -5; }
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    if (lite && (int)h[3] < n) n = (int)h[3];
    fseek(f, 0, SEEK_SET);
    uint8_t *p = memalign(64, n);
    if (!p || (int)fread(p, 1, n, f) != n) { fclose(f); free(p); return -3; }
    fclose(f);
    Bank *b = &s_banks[slot];
    if (slot < s_nbanks) free(b->blob);
    b->blob = p;
    b->size = n;
    b->lite = lite;
    b->nsamp = (int)h[2];
    const int32_t *ex = (const int32_t *)(p + 16);
    b->voice = (const SndVoice *)(p + 48);
    b->rec = (const SndRec *)(p + 48 + EV * sizeof(SndVoice));
    b->nuse = 0;   /* samples whose data is loaded (the data follows the record order) */
    while (b->nuse < b->nsamp && b->rec[b->nuse].off + b->rec[b->nuse].len * 2 <= (uint32_t)n) b->nuse++;
    for (int k = 0; k < EX_N; k++)
        b->ex[k] = ex[k] >= 0 && ex[k] < b->nuse && b->rec[ex[k]].len > 1 ? ex[k] : -1;
    strncpy(b->name, name, 15);
    b->name[15] = 0;
    if (slot == s_nbanks) s_nbanks++;
    return slot;
}

const char *audio_bank_name(int bank) { return bank >= 0 && bank < s_nbanks ? s_banks[bank].name : "-"; }

/* spl[8] (pitch scale) of a car's mix parameters, to check in logs that the variant's .spl was loaded */
int audio_engine_spl(int i, int k) { return i >= 0 && i < NV && k >= 0 && k < 13 ? s_v[i].spl[k] : 0; }

int audio_banks_bytes(void) {
    int n = 0;
    for (int i = 0; i < s_nbanks; i++) n += s_banks[i].size;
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
    int g = (int)(g_audio_speech * MIX_LEVEL * MIX_SPEECH * 256.0f);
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

/* thunder k (0..8, track.viv thunder_991..999) at full level (0x4a8380 plays it at 0x7f) */
void audio_sfx_thunder(int k, float pan) {
    if (!s_fx_blob || k < 0 || (uint32_t)k >= s_fx_count[FX_THUNDER]) return;
    int slot = -1;
    for (int i = NCONTACT; i < NSHOT; i++) if (s_shot[i].rec < 0) { slot = i; break; }
    if (slot < 0) slot = NSHOT - 1;
    const FxRec *r = &s_fx_rec[s_fx_first[FX_THUNDER] + k];
    if (r->len < 2) return;
    float g = g_audio_sfx * MIX_LEVEL * MIX_SFX;
    Shot *s = &s_shot[slot];
    s->rec = -1;
    s->pos = 0;
    s->pcm = (const int16_t *)(s_fx_blob + r->off);
    s->end = (r->len - 1) << FRAC;
    s->step = (uint32_t)((float)FX_RATE(r) / RATE * (1 << FRAC));
    s->gl = (int)(g * (1.0f - pan * 0.6f) * 256);
    s->gr = (int)(g * (1.0f + pan * 0.6f) * 256);
    s->rec = s_fx_first[FX_THUNDER] + k;
}

/* contact sound (Sfx_PlayEvent 0x4a93c0 -> Sfx_Play channel 0x33): SND_coll slot at volume vol (level / 127 x the
   listener's distance factor), replacing the contact sound that is playing */
void audio_sfx_contact(int slot, float vol, float pan) {
    static int last;
    if (!s_fx_blob || vol < 0.01f) return;
    int k;
    if (slot >= 0x30 && slot < 0x80 && (uint32_t)(slot - 0x30) < s_fx_count[FX_ONESHOT]) k = (int)s_fx_first[FX_ONESHOT] + slot - 0x30;
    else if (slot >= 0x11 && slot <= 0x20 && (uint32_t)(slot - 0x11) < s_fx_count[FX_RUMBLE]) k = (int)s_fx_first[FX_RUMBLE] + slot - 0x11;
    else return;
    const FxRec *r = &s_fx_rec[k];
    if (r->len < 2) return;
    if (vol > 1) vol = 1;
    if (pan < -1) pan = -1;
    if (pan > 1) pan = 1;
    float g = vol * g_audio_sfx * MIX_LEVEL * (slot < 0x30 ? MIX_RUMBLE : MIX_SFX);
    s_shot[last].rec = -1;
    last ^= 1;
    Shot *s = &s_shot[last];
    s->rec = -1;
    s->pos = 0;
    s->pcm = (const int16_t *)(s_fx_blob + r->off);
    s->end = (r->len - 1) << FRAC;
    s->step = (uint32_t)((float)FX_RATE(r) / RATE * (1 << FRAC));
    s->gl = (int)(g * (1.0f - pan * 0.6f) * 256);
    s->gr = (int)(g * (1.0f + pan * 0.6f) * 256);
    s->rec = k;
}

/* gear shift of a car (engine bank sample, e.g. P993Shft): one-shot at the car's volume/pan */
void audio_shift(int bank, float vol, float pan) {
    if (bank < 0 || bank >= s_nbanks || vol < 0.03f) return;
    const Bank *b = &s_banks[bank];
    if (b->ex[EX_SHIFT] < 0) return;
    int slot = -1;
    for (int i = NCONTACT; i < NSHOT; i++) if (s_shot[i].rec < 0) { slot = i; break; }
    if (slot < 0) return;
    const SndRec *r = &b->rec[b->ex[EX_SHIFT]];
    if (vol > 1) vol = 1;
    if (pan < -1) pan = -1;
    if (pan > 1) pan = 1;
    float g = vol * g_audio_engine * r->gain * MIX_LEVEL;
    Shot *s = &s_shot[slot];
    s->pos = 0;
    s->pcm = (const int16_t *)(b->blob + r->off);
    s->end = (r->len - 1) << FRAC;
    s->step = (uint32_t)((float)r->rate / RATE * (1 << FRAC));
    s->gl = (int)(g * (1.0f - pan * 0.6f) * 256);
    s->gr = (int)(g * (1.0f + pan * 0.6f) * 256);
    s->rec = 0x10000 + b->ex[EX_SHIFT];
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
    int g1 = s_fx_count[ev] && r->len > 1 ? (int)((amount > 1 ? 1 : amount) * MIX_LEVEL * (ev == FX_RUMBLE ? MIX_RUMBLE : MIX_SFX) * g_audio_sfx * 32767.0f) : 0;
    if (r->len <= 1 || r->le <= r->ls) { vo->fx_gain[k] = 0; return 0; }
    return mix_loop(vo, k, ri, (const int16_t *)(s_fx_blob + r->off), r->ls, r->le, FX_RATE(r), g1, pitch);
}

/* ---- mixer ---- */
/* one engine sample into s_mono at its rate x pitch, gain ramped g0 -> g1 (Q15); looped from ls to le (inclusive),
   one-shots (le == 0) stop at their end. Returns 0 once a one-shot has ended. */
static int mix_stream(const Bank *b, int si, uint32_t *ppos, float pitch, int g0, int g1) {
    const SndRec *r = &b->rec[si];
    const int16_t *s = (const int16_t *)(b->blob + r->off);
    uint32_t step = (uint32_t)(r->rate * (1.0f / RATE) * pitch * (1 << FRAC));
    int looped = r->le > r->ls;
    uint32_t end = looped ? (r->le + 1) << FRAC : (r->len - 1) << FRAC;
    uint32_t span = looped ? (r->le + 1 - r->ls) << FRAC : 0;
    uint32_t pos = *ppos;
    if (pos == 0xFFFFFFFFu) pos = 0;     /* new stream: from the start (as Audio_PlayPatch) */
    int dg = (g1 - g0) / BLOCK, g = g0;
    for (int i = 0; i < BLOCK; i++) {
        if (pos >= end) {
            if (!looped) { *ppos = end; return 0; }
            pos -= span;
        }
        uint32_t ip = pos >> FRAC, fr = pos & ((1 << FRAC) - 1);
        int a = s[ip], c = s[ip + 1];
        int v = a + (((c - a) * (int)fr) >> FRAC);
        s_mono[i] += (v * g) >> 15;
        g += dg;
        pos += step;
    }
    *ppos = pos;
    s_streams++;
    return 1;
}

/* EngineAudio_PushState 0x4ac780 + EngineAudio_Mix 0x4ac290 (volume targets and slew) for one car, with the
   throttle smoothing and upshift cut of CarSound_Update 0x4aa050. Leaves the voice volumes in vo->ev and returns
   the common pitch (x1.0 = 0x1000). */
static float engine_update(Voice *vo, const Bank *b) {
    const int32_t *spl = vo->spl;
    int mode = vo->mode < 0 ? 0 : vo->mode > 3 ? 3 : vo->mode;
    int target = (int)(vo->load * 255.0f + 0.5f);
    target = target < 0 ? 0 : target > 255 ? 255 : target;
    if (vo->shift_req) { vo->shift_req = 0; vo->gear_phase = 5; }
    int t = vo->thr;
    if (t < target) { int d = (target - t) / 2; t += d > 1 ? d : 1; }
    else if (target < t) { int d = (target - t) / 8; t += d < -1 ? d : -1; }
    if (t > 255) t = 255;
    int volume = 1016;   /* listener at the car (prsche-disasm LISTENER_VOLUME) */
    if (vo->gear_phase && t) {
        int ph = vo->gear_phase;
        volume = ((ph * volume) / 5 + volume) >> 1;
        t = ph == 5 ? t - (t >> 2) : ph == 4 ? t >> 1 : ph == 3 ? t >> 2 : ph < 3 ? 0 : t;
    }
    if (vo->gear_phase > 0) vo->gear_phase--;
    vo->thr = t;
    int volarg = (((127 * SPL_ENGINE * 0x55) >> 7) * volume) >> 14;
    float rf = vo->redline > 0 ? vo->rpm / vo->redline : 0;
    int rpm16 = (int)((rf < 0 ? 0 : rf > 4 ? 4 : rf) * 65536.0f);
    int prod = spl[9] * rpm16;
    int bin = prod < 0 ? 0 : (prod & 0xffffc000) < 0x7fc000 ? prod >> 14 : 0x1ff;
    int load = t >> 1;
    load = load + (load >> 6) + (load >> 5);
    load = load < 0 ? 0 : load > 128 ? 128 : load;
    int group, field;
    if (mode < 2) {
        group = mode == 0 ? spl[3] : spl[1];
        field = mode == 0 ? spl[2] : spl[0];
    } else {
        int base = spl[4], fb = (int)(vo->front_back * 65536.0f);
        int w = fb < 0 ? spl[5] * base : (0x80 - base) * spl[6];
        group = base + (int)(((long long)w * fb) / (128 * 65536));
        field = spl[7];
    }
    int master = (field * volarg) >> 6;
    if (master > 0x7fe) master = 0x7ff;
    /* start sample: the loops fade in over its last 5.12 s (0x4ac780: gain 0x200 - remaining 1/100 s) */
    int gain = 512;
    if (vo->start) {
        int si = b->ex[EX_START + (mode < 2 ? mode : 2)];
        if (si < 0) vo->start = 0;
        else {
            const SndRec *r = &b->rec[si];
            float left = (float)r->len - (vo->st_pos == 0xFFFFFFFFu ? 0.0f : (float)(vo->st_pos >> FRAC));
            int cs = (int)(left / r->rate * 100.0f);
            gain = cs < 0 ? 512 : 512 - cs < 0 ? 0 : 512 - cs;
            vo->st_gain = (int)((master > 127 ? 127 : master) / 127.0f * r->gain * ENGINE_LEVEL * g_audio_engine * 32767.0f);
        }
    }
    master = (master * gain) >> 9;
    for (int i = 0; i < EV; i++) {
        const SndVoice *v = &b->voice[i];
        int tv = 0;
        if (v->sample >= 0 && v->sample < b->nuse && ((mode != 0 && i < 16) || (mode == 0 && i > 15)) &&
            bin >= v->start && bin < v->end) {
            int c = v->vol[bin];
            if (c) {
                int lw = (i & 15) < 8 ? xfade(128 - load) : xfade(load);
                int gw = v->slot < 0x40 ? xfade(group) : xfade(128 - group);
                tv = (int)(((uint32_t)((gw * lw * c) >> 3) * (uint32_t)master) >> 18);
                if (tv > 127) tv = 127;
            }
        }
        int cur = vo->ev[i];
        vo->ev[i] = cur + 8 < tv ? cur + 8 : tv < cur - 8 ? cur - 8 : tv;
    }
    int pitch = (spl[8] * (rpm16 + 0x3333)) >> 10;
    return pitch / 4096.0f;
}

static volatile int s_eng_peak[NV];
int audio_engine_peak(int i, int reset) {
    if (i < 0 || i >= NV) return 0;
    int p = s_eng_peak[i];
    if (reset) s_eng_peak[i] = 0;
    return p;
}

/* maxv: engine voices allowed for this car (the loudest ones); 0 = silent (fades out) */
static float s_meter[4];
static float sum_sq(const int32_t *a, int n);
static int s_meter_n, s_lim_min = 4096;

static void mix_voice(Voice *vo, int maxv) {
    int bi = vo->bank;
    memset(s_mono, 0, sizeof(s_mono));
    int any = 0;
    if (bi >= 0 && bi < s_nbanks && vo->redline > 0) {
        const Bank *b = &s_banks[bi];
        static float s_pitch[NV];
        int vi = (int)(vo - s_v);
        vo->acc -= (float)BLOCK / RATE;
        if (vo->acc <= 0) {
            vo->acc += 1.0f / ENGINE_UPDATE_HZ;
            if (vo->acc <= 0) vo->acc = 1.0f / ENGINE_UPDATE_HZ;
            s_pitch[vi] = engine_update(vo, b);
        }
        float pitch = s_pitch[vi];
        if (vo->start) {   /* start sample (one-shot, default pitch) */
            int si = b->ex[EX_START + (vo->mode < 2 ? (vo->mode < 0 ? 0 : vo->mode) : 2)];
            if (si < 0 || !mix_stream(b, si, &vo->st_pos, 1.0f, vo->st_gain, vo->st_gain)) vo->start = 0;
            any = 1;
        }
        int g1[EV], act[EV], na = 0;
        int md = vo->mode < 0 ? 0 : vo->mode > 3 ? 3 : vo->mode;
        float lm = vo->level[md] > 0 ? vo->level[md] : 1.0f;   /* 0 = not set (cars without levels.txt entry) */
        float lv = ENGINE_LEVEL * g_audio_engine * 32767.0f / 127.0f * lm;
        for (int i = 0; i < EV; i++) {
            const SndVoice *v = &b->voice[i];
            g1[i] = v->sample >= 0 && v->sample < b->nuse && vo->ev[i] > 0 ? (int)(vo->ev[i] * lv * b->rec[v->sample].gain) : 0;
            if (g1[i] || vo->gain0[i]) act[na++] = i;   /* sounding now or fading out */
        }
        if (maxv < na) {   /* keep the maxv strongest voices */
            int keep[EV];
            for (int a = 0; a < na; a++) {
                int i = act[a], stronger = 0;
                for (int c = 0; c < na; c++) { int j = act[c]; stronger += g1[j] > g1[i] || (g1[j] == g1[i] && j < i); }
                keep[a] = stronger < maxv;
            }
            for (int a = 0; a < na; a++) if (!keep[a]) g1[act[a]] = 0;
        }
        float audible = vo->vol > vo->cur_vol ? vo->vol : vo->cur_vol;
        for (int a = 0; a < na; a++) {
            int i = act[a];
            int g0 = vo->gain0[i];
            vo->gain0[i] = g1[i];
            /* silent, or inaudible at this distance (gain x car volume below -54 dB): stop the voice */
            if (g0 * audible < 64 && g1[i] * audible < 64) { vo->pos[i] = 0xFFFFFFFFu; vo->gain0[i] = 0; continue; }
            mix_stream(b, b->voice[i].sample, &vo->pos[i], pitch, g0, g1[i]);
            any = 1;
        }
        if (vi == 0) {   /* mix meter: the player's engine as it reaches the output */
            s_meter[0] += sum_sq(s_mono, BLOCK) * vo->cur_vol * vo->cur_vol;
        }
        int pk = 0;   /* engine level meter (before the car's distance volume), for the logs */
        for (int i = 0; i < BLOCK; i++) { int a = s_mono[i] < 0 ? -s_mono[i] : s_mono[i]; if (a > pk) pk = a; }
        if (pk > s_eng_peak[vi]) s_eng_peak[vi] = pk;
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
        if (bk >= 0 && bk < s_nbanks && s_banks[bk].ex[EX_HORN] >= 0 && (vo->horn || vo->fx_gain[3])) {
            const Bank *hb = &s_banks[bk];
            const SndRec *r = &hb->rec[hb->ex[EX_HORN]];
            int g1 = vo->horn ? (int)(MIX_LEVEL * MIX_HORN * r->gain * g_audio_engine * 32767.0f) : 0;
            any |= mix_loop(vo, 3, 0x10000 + bk, (const int16_t *)(hb->blob + r->off), r->ls, r->le, (uint32_t)r->rate, g1, 1.0f);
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

static int32_t s_mtmp[BLOCK * 2];
/* integer sums: doubles are emulated on the PSP's single-precision FPU */
static float sum_sq(const int32_t *a, int n) {
    int64_t e = 0;
    for (int i = 0; i < n; i++) { int32_t s = a[i] >> 2; e += (int64_t)s * s; }
    return (float)e * 16.0f;
}

/* mix meter (bench/race logs): RMS in dBFS since the last reset of the player's engine, all cars (engines + tyre
   loops), the music and the output, and the lowest limiter gain in dB */
void audio_mix_stats(float *o, int reset) {
    float n = s_meter_n > 0 ? (float)s_meter_n * BLOCK : 1;
    for (int k = 0; k < 4; k++) {
        float r = s_meter[k] / (k ? 2 * n : n) / (32767.0f * 32767.0f);
        o[k] = r > 0 ? 10.0f * log10f(r) : -99.0f;
    }
    o[4] = 20.0f * log10f(s_lim_min / 4096.0f);
    if (reset) { for (int k = 0; k < 4; k++) s_meter[k] = 0; s_meter_n = 0; s_lim_min = 4096; }
}

static void mix_block(int16_t *out) {
    memset(s_acc, 0, sizeof(s_acc));
    int nv = s_nvoices;
    s_streams = 0;
    /* stream budget: the player gets all engine voices, the FULL_VOICES loudest others 6, the rest 3,
       cars quieter than QUIET none (they fade out over one block) */
    for (int v = 0; v < nv; v++) {
        int maxv = EV;
        if (v > 0) {
            float a = s_v[v].vol;
            int louder = 0;
            for (int j = 1; j < nv; j++) louder += s_v[j].vol > a || (s_v[j].vol == a && j < v);
            maxv = a < QUIET ? 0 : louder < FULL_VOICES ? 6 : 3;
        }
        mix_voice(&s_v[v], maxv);
    }
    s_meter[1] += sum_sq(s_acc, BLOCK * 2);
    if (s_fx_blob) mix_shots();
    mix_speech();
    memset(s_mtmp, 0, sizeof(s_mtmp));
    music_mix(s_mtmp, BLOCK, RATE);
    s_meter[2] += sum_sq(s_mtmp, BLOCK * 2);
    for (int i = 0; i < BLOCK * 2; i++) s_acc[i] += s_mtmp[i];
    movie_mix(s_acc, BLOCK, RATE);
    s_streams_avg = s_streams_avg * 0.95f + s_streams * 0.05f;
    /* output limiter: a block whose peak exceeds LIMIT is turned down at once (ramped over its first 64 frames),
       the gain recovers by about 6 dB per second (several cars on full throttle next to the camera at a start) */
    #define LIMIT 30000
    static int s_lim = 4096;   /* Q12 */
    int peak = 0;
    for (int i = 0; i < BLOCK * 2; i++) { int a = s_acc[i] < 0 ? -s_acc[i] : s_acc[i]; if (a > peak) peak = a; }
    int want = peak > LIMIT ? (int)((int64_t)LIMIT * 4096 / peak) : 4096;
    int g0 = s_lim, g1 = want < g0 ? want : g0 + 23 < want ? g0 + 23 : want;
    s_lim = g1;
    if (g1 < s_lim_min) s_lim_min = g1;
    s_meter_n++;
    for (int i = 0; i < BLOCK; i++) {
        int g = i < 64 ? g0 + (g1 - g0) * i / 64 : g1;
        for (int c = 0; c < 2; c++) {
            int s = (int)(((int64_t)s_acc[i * 2 + c] * g) >> 12);
            out[i * 2 + c] = s > 32767 ? 32767 : s < -32768 ? -32768 : s;
        }
    }
    int64_t eo = 0;
    for (int i = 0; i < BLOCK * 2; i++) eo += (int32_t)out[i] * out[i];
    s_meter[3] += (float)eo;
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
        memcpy(s_v[i].spl, s_spl_default, sizeof(s_spl_default));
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
    if (bank != v->bank) {   /* new car: voices restart */
        memset(v->ev, 0, sizeof(v->ev));
        memset(v->gain0, 0, sizeof(v->gain0));
        memset(v->pos, 0xFF, sizeof(v->pos));
        v->thr = v->gear_phase = v->start = 0;
    }
    v->bank = bank;
    v->mode = mode;
    v->rpm = rpm;
    v->redline = redline;
    v->load = load;
    v->vol = vol;
    v->pan = pan < -1 ? -1 : pan > 1 ? 1 : pan;
    v->squeal = squeal > 1 ? 1 : squeal;
}

void audio_set_engine_spl(int i, const int32_t *spl) {
    if (i < 0 || i >= NV) return;
    memcpy(s_v[i].spl, spl ? spl : s_spl_default, sizeof(s_v[i].spl));
}

void audio_set_engine_level(int i, const float *g) {
    if (i < 0 || i >= NV) return;
    for (int k = 0; k < 4; k++) s_v[i].level[k] = g ? g[k] : 1.0f;
}

void audio_set_front_back(int i, float fb) {
    if (i < 0 || i >= NV) return;
    s_v[i].front_back = fb < -1 ? -1 : fb > 1 ? 1 : fb;
}

void audio_engine_upshift(int i) {
    if (i >= 0 && i < NV) s_v[i].shift_req = 1;
}

void audio_engine_start(int i) {
    if (i < 0 || i >= NV) return;
    Voice *v = &s_v[i];
    v->st_pos = 0xFFFFFFFFu;
    v->st_gain = 0;
    memset(v->ev, 0, sizeof(v->ev));
    v->start = 1;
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
