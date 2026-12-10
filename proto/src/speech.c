/* Race announcer: the game's speech clips (GameData/Speech/zzzxeng.viv -> data/sound/speech.snd, tools/convert.py
 * build_speech) grouped into the original's phrase classes (oneshots.txt -> data/sound/speech.txt:
 * "#phrase_kcountdown" followed by its clip names in order).
 *
 * The clips are 5.5 MB in all, so only the index stays in memory: a loader thread reads a requested clip from the
 * memory stick into one of two buffers and hands it to the mixer (audio_speech_play), so the race loop never
 * waits on the file. A newer request replaces one that is still waiting.
 */
#include <pspkernel.h>
#include <pspfpu.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include "game.h"

typedef struct { char name[32]; uint32_t off, len, rate; } Clip;   /* 44 bytes, as in the file */

#define MAX_PHRASES 32
#define MAX_PCLIPS 32
typedef struct { char name[32]; int n; int16_t clip[MAX_PCLIPS]; } Phrase;

static Clip *s_clip;
static int s_nclip;
static Phrase s_ph[MAX_PHRASES];
static int s_nph;
static char s_path[320];
static int16_t *s_buf[2];
static uint32_t s_buf_cap;   /* samples */
static int s_which;
static SceUID s_sema = -1, s_thread = -1;
static volatile int s_req = -1, s_run;

static int find_clip(const char *name) {
    for (int i = 0; i < s_nclip; i++) if (!strcmp(s_clip[i].name, name)) return i;
    return -1;
}

static void load_phrases(const char *txt_path) {
    FILE *f = fopen(txt_path, "r");
    if (!f) return;
    char line[128];
    Phrase *cur = NULL;
    while (fgets(line, sizeof(line), f)) {
        char *s = line;
        while (*s == ' ' || *s == '\t') s++;
        char *e = s + strlen(s);
        while (e > s && (e[-1] == '\n' || e[-1] == '\r' || e[-1] == ' ')) *--e = 0;
        if (!*s) continue;
        if (*s == '#') {
            cur = NULL;
            if (s_nph < MAX_PHRASES && !strncmp(s, "#phrase_k", 9)) {
                cur = &s_ph[s_nph++];
                snprintf(cur->name, sizeof(cur->name), "%s", s + 9);
                cur->n = 0;
            }
            continue;
        }
        if (!cur || cur->n >= MAX_PCLIPS) continue;
        int l = (int)strlen(s);
        if (l > 4 && !strcmp(s + l - 4, ".bnk")) s[l - 4] = 0;
        cur->clip[cur->n++] = (int16_t)find_clip(s);   /* -1: clip missing (static1..4 are not banks) */
    }
    fclose(f);
}

static int speech_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    pspFpuSetEnable(0);
    while (s_run) {
        sceKernelWaitSema(s_sema, 1, NULL);
        int c = s_req;
        s_req = -1;
        if (!s_run) break;
        if (c < 0 || c >= s_nclip) continue;
        const Clip *k = &s_clip[c];
        uint32_t n = k->len < s_buf_cap ? k->len : s_buf_cap;
        int16_t *b = s_buf[s_which];
        FILE *f = fopen(s_path, "rb");
        if (!f) continue;
        fseek(f, (long)k->off, SEEK_SET);
        uint32_t got = (uint32_t)fread(b, 2, n, f);
        fclose(f);
        if (s_req >= 0) continue;   /* superseded while reading */
        audio_speech_play(b, got, k->rate);
        s_which ^= 1;
    }
    return 0;
}

int speech_load(const char *snd_path, const char *txt_path) {
    FILE *f = fopen(snd_path, "rb");
    if (!f) return -1;
    uint32_t h[2];
    if (fread(h, 4, 2, f) != 2 || memcmp(h, "NF5V", 4) || h[1] > 1024) { fclose(f); return -2; }
    s_clip = malloc(sizeof(Clip) * h[1]);
    if (!s_clip || fread(s_clip, sizeof(Clip), h[1], f) != h[1]) { fclose(f); free(s_clip); s_clip = NULL; return -3; }
    fclose(f);
    s_nclip = (int)h[1];
    for (int i = 0; i < s_nclip; i++) {
        s_clip[i].name[31] = 0;
        if (s_clip[i].len > s_buf_cap) s_buf_cap = s_clip[i].len;
    }
    snprintf(s_path, sizeof(s_path), "%s", snd_path);
    for (int i = 0; i < 2; i++) s_buf[i] = memalign(64, s_buf_cap * 2 + 64);
    if (!s_buf[0] || !s_buf[1]) return -4;
    load_phrases(txt_path);
    s_sema = sceKernelCreateSema("speech", 0, 0, 1, NULL);
    s_run = 1;
    s_thread = sceKernelCreateThread("speech", speech_thread, 0x19, 0x2000, PSP_THREAD_ATTR_USER, NULL);
    if (s_thread >= 0) sceKernelStartThread(s_thread, 0, NULL);
    return s_nclip;
}

int speech_phrase_count(const char *phrase) {
    for (int i = 0; i < s_nph; i++) if (!strcmp(s_ph[i].name, phrase)) return s_ph[i].n;
    return 0;
}

/* plays clip idx of a phrase class (name without "phrase_k", lower case: "countdown", "raceplacing" ...) */
void speech_say(const char *phrase, int idx) {
    if (s_sema < 0) return;
    for (int i = 0; i < s_nph; i++)
        if (!strcmp(s_ph[i].name, phrase)) {
            if (idx < 0 || idx >= s_ph[i].n || s_ph[i].clip[idx] < 0) return;
            s_req = s_ph[i].clip[idx];
            sceKernelSignalSema(s_sema, 1);
            return;
        }
}

void speech_stop(void) {
    s_req = -1;
    audio_speech_play(NULL, 0, 0);
}
