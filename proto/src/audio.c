/* Engine audio: a mixer thread on the main CPU, 44.1 kHz stereo, 512-frame blocks.
 *
 * Each car is one voice with two looped layers (on-load and off-load, crossfaded by the throttle) played at a
 * pitch that follows the engine rpm, plus a tyre squeal noise layer; volume and pan come from the distance
 * and direction to the camera. The layers are synthesised placeholders for now: the mixing work (resampling
 * two looped samples per car with interpolation, panning, 8 cars) is what the game's own engine samples will
 * cost, so the measured CPU time is representative. Decoding the game's sample banks is still open.
 */
#include <pspkernel.h>
#include <pspaudio.h>
#include <pspfpu.h>
#include <string.h>
#include <math.h>
#include "game.h"

#define RATE 44100
#define BLOCK 512
#define TAB_BITS 12
#define TAB (1 << TAB_BITS)
#define PULSES 8                 /* firing pulses stored in one table */
#define NV MAX_CARS

static int16_t s_on[TAB + 1], s_off[TAB + 1];
static int16_t __attribute__((aligned(64))) s_buf[2][BLOCK * 2];

typedef struct {
    volatile float rpm01, load, vol, pan, squeal;
    uint32_t ph_on, ph_off;
    float cur_vol;
} Voice;
static Voice s_v[NV];
static volatile int s_nvoices, s_run;
static int s_ch = -1, s_thread = -1;
static volatile float s_cpu_ms;
static uint32_t s_rng = 0x12345678u;

static inline int noise(void) {
    s_rng = s_rng * 1664525u + 1013904223u;
    return (int)(s_rng >> 16) - 32768;
}

static void make_tables(void) {
    /* rough engine waveform: decaying pulses with harmonics, amplitude jitter per pulse */
    uint32_t r = 0xBEEF1234u;
    for (int p = 0; p < PULSES; p++) {
        r = r * 1664525u + 1013904223u;
        float amp = 0.75f + 0.25f * (float)(r >> 24) / 255.0f;
        for (int i = 0; i < TAB / PULSES; i++) {
            float t = (float)i / (TAB / PULSES);
            float env = expf(-t * 5.0f);
            float on = amp * env * (sinf(6.2831853f * t * 1.0f) + 0.6f * sinf(6.2831853f * t * 2.0f) +
                                    0.45f * sinf(6.2831853f * t * 3.0f) + 0.3f * sinf(6.2831853f * t * 5.0f));
            float off = amp * (0.7f * sinf(6.2831853f * t) + 0.2f * sinf(6.2831853f * t * 2.0f)) * (0.4f + 0.6f * env);
            s_on[p * (TAB / PULSES) + i] = (int16_t)(on * 9000.0f);
            s_off[p * (TAB / PULSES) + i] = (int16_t)(off * 9000.0f);
        }
    }
    s_on[TAB] = s_on[0];
    s_off[TAB] = s_off[0];
}

static void mix_block(int16_t *out) {
    static int32_t acc[BLOCK * 2];
    memset(acc, 0, sizeof(acc));
    int nv = s_nvoices;
    for (int v = 0; v < nv; v++) {
        Voice *vo = &s_v[v];
        float target = vo->vol;
        if (target < 0.003f && vo->cur_vol < 0.003f) continue;
        /* firing frequency of a six: rpm / 20 Hz; idle 900 rpm .. redline */
        float rpm = 900.0f + vo->rpm01 * 6800.0f;
        float f_table = rpm / 20.0f / PULSES;
        uint32_t step = (uint32_t)(f_table * TAB / RATE * 65536.0f);
        int load = (int)(vo->load * 256.0f);
        if (load > 256) load = 256;
        int sq = (int)(vo->squeal * 3000.0f);
        float pan = vo->pan;
        /* volume ramps over the block to avoid clicks */
        float v0 = vo->cur_vol, v1 = target;
        int gl0 = (int)(v0 * (1.0f - pan * 0.6f) * 256), gr0 = (int)(v0 * (1.0f + pan * 0.6f) * 256);
        int gl1 = (int)(v1 * (1.0f - pan * 0.6f) * 256), gr1 = (int)(v1 * (1.0f + pan * 0.6f) * 256);
        uint32_t pon = vo->ph_on, poff = vo->ph_off;
        uint32_t step_off = step - step / 64;   /* layers slightly detuned */
        int32_t lp = 0;
        for (int i = 0; i < BLOCK; i++) {
            uint32_t io = pon >> 16, fo = (pon >> 4) & 0xFFF;
            uint32_t jo = poff >> 16, fj = (poff >> 4) & 0xFFF;
            int a = s_on[io & (TAB - 1)], b = s_on[(io & (TAB - 1)) + 1];
            int c = s_off[jo & (TAB - 1)], d = s_off[(jo & (TAB - 1)) + 1];
            int son = a + (((b - a) * (int)fo) >> 12);
            int soff = c + (((d - c) * (int)fj) >> 12);
            int s = (son * load + soff * (256 - load)) >> 8;
            if (sq) { lp += ((noise() >> 2) - lp) >> 2; s += (lp * sq) >> 12; }
            pon += step;
            poff += step_off;
            int gl = gl0 + (((gl1 - gl0) * i) >> 9), gr = gr0 + (((gr1 - gr0) * i) >> 9);
            acc[i * 2] += (s * gl) >> 8;
            acc[i * 2 + 1] += (s * gr) >> 8;
        }
        vo->ph_on = pon;
        vo->ph_off = poff;
        vo->cur_vol = v1;
    }
    for (int i = 0; i < BLOCK * 2; i++) {
        int s = acc[i];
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
    make_tables();
    memset(s_v, 0, sizeof(s_v));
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

void audio_set_voice(int i, float rpm01, float load, float vol, float pan, float squeal) {
    if (i < 0 || i >= NV) return;
    Voice *v = &s_v[i];
    v->rpm01 = rpm01 < 0 ? 0 : rpm01 > 1.1f ? 1.1f : rpm01;
    v->load = load;
    v->vol = vol;
    v->pan = pan < -1 ? -1 : pan > 1 ? 1 : pan;
    v->squeal = squeal > 1 ? 1 : squeal;
}

float audio_cpu_ms(void) { return s_cpu_ms; }
