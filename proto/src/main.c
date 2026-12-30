/*
 * NFS5 PSP engine skeleton (render framework for the port).
 *
 * - Data: tools/convert.py output in <app dir>/data (tracks/<name>.trk, cars/<name>.car, index.txt)
 * - Video: three 16-bit framebuffers (565, dithered) + 16-bit depth in VRAM. Frame k is built on the CPU
 *   while the GE draws frame k-1; the finished frame is shown only at a vertical blank (no tearing),
 *   locked to 60 Hz or 30 Hz (auto: 60 while the frames fit, else 30 with hysteresis), or unlocked (bench).
 * - Scene: scene.c builds a GE call list (culling, texture sort, software clipping, cars, sky); it does not
 *   use syscalls so it can move to the Media Engine.
 *
 * - Game: physics.c (vehicles on the road mesh, .sim parameters), ai.c (opponents), audio.c (engine mixer
 *   thread), hud.c (GE HUD). Physics runs at a fixed 120 Hz on the main CPU while the ME builds the scene.
 *
 * Menu: up/down field, left/right value, X start. Race: analog = steer, X / analog up = throttle,
 * SQUARE / analog down = brake and reverse, CIRCLE autopilot, TRIANGLE camera, d-pad up/down view distance,
 * d-pad left clipping, d-pad right reset car, L frame-rate mode, R ME/CPU, SELECT HUD, START menu.
 * autotest.txt next to the program: automatic screenshots / benchmark, results.txt, then exit.
 */
#include <pspkernel.h>
#include <pspdisplay.h>
#include <pspgu.h>
#include <pspge.h>
#include <pspctrl.h>
#include <psppower.h>
#include <pspdebug.h>
#include <psprtc.h>
#include <pspfpu.h>
#include <pspiofilemgr.h>
#include <psputility.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include "engine.h"
#include "load.h"
#include "me.h"
#include "game.h"
#include "fe.h"
#include "fe_game.h"
#include "race.h"
#include "mission.h"
#include "replay.h"
#include "car3d.h"
#include "cockpit.h"
#include "weather.h"
#include "movie.h"
#include "factory.h"
static void skid_clear(void);
static int g_mip_bias = -8;    /* track mip bias in 1/16 levels (autotest `mipbias N`) */
static int g_fx_off;   /* autotest `fxoff N`: 1 shadows, 2 glares, 4 skid marks off, 64 rain/snow (cost check) */
static int g_at_node = -1;
static int g_objects_matched;   /* track groups following an object (log) */
static int g_list_max;          /* most bytes of a main list (log) */
static float g_at_offroad;   /* autotest `offroad N` */
static float g_at_smack;     /* autotest `smacktest N`: drive the player into the nearest smackable */
static int g_at_nosmk;       /* autotest `nosmk 1`: no smackables (test) */
int g_at_mission = -1;       /* autotest `mission N`: Factory Driver plays nfs5.fac record N (test) */
static int g_at_scene;       /* autotest `scene N`: load <track>_stN.scn in any race */
static int g_at_smackbox;    /* autotest `smackbox 1`: smacktest aims at the nearest smashing box instead */
static int g_at_gridfirst;   /* autotest `gridfirst 1`: the player starts first instead of last */
static int g_at_memhog;      /* autotest `memhog N`: MB taken away from the heap */
static int g_smack_hold;     /* smacktest running: no autopilot (its node reset would put the car back) */
static int g_at_cops;        /* autotest `cops 1`: police on patrol in any race */   /* autotest `wxnode N`: weather taken at this track node (test) */
/* race intro (AnimCam, camera id 14): one of the track's five camera moves (tracks/<t>.cam, tools/convert.py
   build_intro_cams) around the player's car before the countdown; poses in the car's model space */
static uint8_t *g_intro_blob;
static const float *g_intro_fr;   /* per frame eye, forward, up */
static int g_intro_n;
static float g_intro_t = -1.0f;   /* seconds into the move, < 0: no intro */
#define INTRO_SECONDS 4.0f        /* the move's 121 frames at 0.1 s would take 12 s: played faster (approximation) */
static void load_progress(int tenth);   /* loading screen bar 0..10 */
static int g_speech_n;   /* clips loaded (autotest log) */
static int g_skid_blk, g_skid_seg;
static float g_skid_max;

PSP_MODULE_INFO("NFS5PSP", 0, 1, 0);
PSP_MAIN_THREAD_ATTR(PSP_THREAD_ATTR_USER | PSP_THREAD_ATTR_VFPU);
PSP_HEAP_SIZE_KB(-1024);

#define BUF_W 512
#define FB_BYTES (BUF_W * SCR_H * 2)
#define NFB 3
#define LIST_WORDS (192 * 1024)
#define VBUF_VERTS (40 * 1024)   /* near track groups are copied rebased (scene.c REBASE_DIST) */
#define NEAR_Z 0.5f
#define PHYS_HZ 64   /* Sched_Step: the original's fixed step */

static uint32_t __attribute__((aligned(64))) g_main_list[2][16 * 1024];
static uint32_t *g_scene_list[2];
static Vert *g_vbuf[2];
/* rear view mirror (Display.RearView): a second, small scene looking backward from the player's car, built on the
   main CPU after the Media Engine's job (the scene builder's work arrays are shared) */
#define MIR_WORDS (48 * 1024)
#define MIR_VERTS (8 * 1024)
/* the original's HRearview (0x42c510; XXhud1XX.hud config 0: position pair 10 = (0.289, 0), size +0xfc/+0x100 =
   240 x 84 of 640 x 480): at the top edge, just left of the time box, with a 4 px frame (0x435a20). Scaled by
   272 / 480 about the same relative centre (0.477). The frame colour (0x60cb34) and the camera angle are not traced:
   black, and about 70 degrees horizontally */
#define MIR_X 166
#define MIR_Y 0
#define MIR_W 126   /* 136 x 48 to scale; 10 px narrower on the user's wish */
#define MIR_H 44
#define MIR_FRAME 2
#define MIR_FOVY 28.0f
static uint32_t *g_mir_list[2];
static Vert *g_mir_vbuf[2];
static float g_mir_view[2][16];
static int g_mir_cur = -1;   /* mirror buffer of the latest complete build (-1: none); rebuilt every second frame */
static char g_base[256];

/* ------------------------------------------------------------ helpers ------ */
static uint64_t now_us(void) {
    u64 t;
    sceRtcGetCurrentTick(&t);
    return t;   /* tick resolution is 1 MHz */
}

static void make_path(char *dst, int n, const char *rel) { snprintf(dst, n, "%s%s", g_base, rel); }

/* ------------------------------------------------------------ index -------- */
#define MAXN 64
static char g_tracks[MAXN][32], g_cars[MAXN][32];
static int g_ntracks, g_ncars;

static int read_index(void) {
    char p[320];
    make_path(p, sizeof(p), "data/index.txt");
    FILE *f = fopen(p, "r");
    if (!f) return -1;
    char line[64];
    int sect = 0;
    while (fgets(line, sizeof(line), f)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!line[0]) continue;
        if (!strcmp(line, "tracks")) { sect = 1; continue; }
        if (!strcmp(line, "cars")) { sect = 2; continue; }
        if (sect == 1 && g_ntracks < MAXN) strncpy(g_tracks[g_ntracks++], line, 31);
        if (sect == 2 && g_ncars < MAXN) strncpy(g_cars[g_ncars++], line, 31);
    }
    fclose(f);
    return 0;
}

static int is_porsche(const char *n) {
    return strncmp(n, "eas", 3) && strncmp(n, "eden", 4) && strncmp(n, "cop", 3) && strcmp(n, "postship");
}

/* index of a converted model by name, case-insensitive (catalogue names: "Boxster", "Cop930") */
static int model_index(const char *model) {
    for (int i = 0; i < g_ncars; i++)
        if (!strcasecmp(g_cars[i], model)) return i;
    return -1;
}
int fg_model_available(const char *model) { return model_index(model) >= 0; }

static int find_name(char list[][32], int n, const char *name) {
    for (int i = 0; i < n; i++)
        if (!strcmp(list[i], name)) return i;
    return 0;
}

/* ------------------------------------------------------------ video -------- */
static int g_vsync_mode = 0;   /* 0 auto, 1 60 Hz, 2 30 Hz, 3 off */
static const char *g_vsync_names[] = {"auto", "60", "30", "off"};
static int g_interval = 1;     /* current lock in vblanks (auto mode switches 1 <-> 2) */
static unsigned int g_last_vc;
static int g_missed;           /* presents later than the lock interval */

static void *vram_abs(int off) { return (void *)(0x44000000 + off); }   /* uncached VRAM for the CPU */

static void video_init(void) {
    sceGuInit();
    sceGuStart(GU_DIRECT, g_main_list[0]);
    sceGuDrawBuffer(GU_PSM_5650, (void *)0, BUF_W);
    sceGuDispBuffer(SCR_W, SCR_H, (void *)FB_BYTES, BUF_W);
    sceGuDepthBuffer((void *)(FB_BYTES * NFB), BUF_W);
    sceGuOffset(2048 - SCR_W / 2, 2048 - SCR_H / 2);
    sceGuViewport(2048, 2048, SCR_W, SCR_H);
    sceGuDepthRange(65535, 0);
    sceGuScissor(0, 0, SCR_W, SCR_H);
    sceGuEnable(GU_SCISSOR_TEST);
    sceGuDepthFunc(GU_GEQUAL);
    sceGuEnable(GU_DEPTH_TEST);
    sceGuFrontFace(GU_CW);
    sceGuShadeModel(GU_SMOOTH);
    sceGuEnable(GU_CLIP_PLANES);
    sceGuEnable(GU_FOG);
    sceGuEnable(GU_ALPHA_TEST);
    sceGuAlphaFunc(GU_GREATER, 0x80, 0xff);
    sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_ONE_MINUS_SRC_ALPHA, 0, 0);
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
    sceGuTexFilter(GU_LINEAR, GU_LINEAR);
    sceGuTexWrap(GU_REPEAT, GU_REPEAT);
    sceGuTexScale(1.0f, 1.0f);
    sceGuTexOffset(0.0f, 0.0f);
    static ScePspIMatrix4 dith = {{-4, 0, -3, 1}, {2, -2, 3, -1}, {-3, 1, -4, 0}, {3, -1, 2, -2}};
    sceGuSetDither(&dith);
    sceGuEnable(GU_DITHER);
    sceGuDisable(GU_CULL_FACE);
    sceGuFinish();
    sceGuSync(0, 0);
    sceDisplayWaitVblankStart();
    sceGuDisplay(GU_TRUE);
    for (int i = 0; i < NFB; i++) memset(vram_abs(i * FB_BYTES), 0, FB_BYTES);
    sceDisplaySetFrameBuf(vram_abs(0), BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
    g_last_vc = sceDisplayGetVcount();
}

/* ---- PSP on-screen keyboard (sceUtilityOsk), e.g. for a new profile's name (port feature, user wish 2026-12-14).
   Runs its own loop over the last menu frame (g_fe_fb): each frame the snapshot is copied into a framebuffer, the
   keyboard draws itself over it (sceUtilityOskUpdate after the GE list), then that buffer is shown. Returns 1 with
   buf = the entered text (ASCII; other characters become '_'), 0 when cancelled or unavailable. g_osk_off: autotests
   with key scripts (the keyboard would wait for input). */
static int g_fe_fb, g_osk_off;
int osk_input(const char *title, char *buf, int maxlen) {
    if (g_osk_off || maxlen < 1) return 0;
    static unsigned short in[40], out[40], desc[48];
    if (maxlen > 39) maxlen = 39;
    int i;
    for (i = 0; buf[i] && i < maxlen; i++) in[i] = (unsigned char)buf[i];
    in[i] = 0;
    for (i = 0; title[i] && i < 47; i++) desc[i] = (unsigned char)title[i];
    desc[i] = 0;
    memset(out, 0, sizeof(out));
    SceUtilityOskData d;
    memset(&d, 0, sizeof(d));
    d.language = PSP_UTILITY_OSK_LANGUAGE_DEFAULT;
    d.lines = 1;
    d.unk_24 = 1;
    d.inputtype = PSP_UTILITY_OSK_INPUTTYPE_ALL;
    d.desc = desc;
    d.intext = in;
    d.outtextlength = maxlen + 1;
    d.outtextlimit = maxlen;
    d.outtext = out;
    SceUtilityOskParams p;
    memset(&p, 0, sizeof(p));
    p.base.size = sizeof(p);
    sceUtilityGetSystemParamInt(PSP_SYSTEMPARAM_ID_INT_LANGUAGE, &p.base.language);
    sceUtilityGetSystemParamInt(PSP_SYSTEMPARAM_ID_INT_UNKNOWN, &p.base.buttonSwap);   /* X or O confirms */
    p.base.graphicsThread = 17;
    p.base.accessThread = 19;
    p.base.fontThread = 18;
    p.base.soundThread = 16;
    p.datacount = 1;
    p.data = &d;
    if (sceUtilityOskInitStart(&p) < 0) return 0;
    void *snap = malloc(FB_BYTES);
    if (snap) memcpy(snap, vram_abs(g_fe_fb * FB_BYTES), FB_BYTES);
    int fb = g_fe_fb, done = 0;
    while (!done) {
        fb = (fb + 1) % NFB;
        if (snap) memcpy(vram_abs(fb * FB_BYTES), snap, FB_BYTES);
        else memset(vram_abs(fb * FB_BYTES), 0, FB_BYTES);
        sceGuStart(GU_DIRECT, g_main_list[0]);
        sceGuDrawBufferList(GU_PSM_5650, (void *)(fb * FB_BYTES), BUF_W);
        sceGuFinish();
        sceGuSync(0, 0);
        switch (sceUtilityOskGetStatus()) {
        case PSP_UTILITY_DIALOG_VISIBLE: sceUtilityOskUpdate(1); break;
        case PSP_UTILITY_DIALOG_QUIT: sceUtilityOskShutdownStart(); break;
        case PSP_UTILITY_DIALOG_NONE: done = 1; break;
        default: break;
        }
        sceDisplayWaitVblankStart();
        sceDisplaySetFrameBuf(vram_abs(fb * FB_BYTES), BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
    }
    /* back to the menu's buffer, and no key of the keyboard reaches the menu */
    if (snap) { memcpy(vram_abs(g_fe_fb * FB_BYTES), snap, FB_BYTES); free(snap); }
    sceDisplaySetFrameBuf(vram_abs(g_fe_fb * FB_BYTES), BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
    for (int k = 0; k < 60; k++) {
        SceCtrlData pad;
        sceCtrlReadBufferPositive(&pad, 1);
        if (!(pad.Buttons & 0xFFFF)) break;
    }
    g_last_vc = sceDisplayGetVcount();
    if (d.result != PSP_UTILITY_OSK_RESULT_CHANGED) return 0;
    for (i = 0; out[i] && i < maxlen; i++) buf[i] = out[i] >= 32 && out[i] < 127 ? (char)out[i] : '_';
    buf[i] = 0;
    return 1;
}

/* show a finished frame at a vertical blank, at most every g_interval vblanks */
static void present(int fb) {
    void *addr = vram_abs(fb * FB_BYTES);
    if (g_vsync_mode == 3) {
        sceDisplaySetFrameBuf(addr, BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
        g_last_vc = sceDisplayGetVcount();
        return;
    }
    if ((int)(sceDisplayGetVcount() - g_last_vc) > g_interval) g_missed++;
    do {
        sceDisplayWaitVblankStart();
    } while ((int)(sceDisplayGetVcount() - g_last_vc) < g_interval);
    sceDisplaySetFrameBuf(addr, BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
    g_last_vc = sceDisplayGetVcount();
}

static void text_on(int fb) {
    pspDebugScreenSetBase((u32 *)vram_abs(fb * FB_BYTES));
}

static void save_bmp(const char *name, int fb) {
    char path[320];
    make_path(path, sizeof(path), name);
    FILE *f = fopen(path, "wb");
    if (!f) return;
    unsigned char hdr[54] = {'B', 'M'};
    int sz = 54 + SCR_W * SCR_H * 3;
    memcpy(hdr + 2, &sz, 4);
    hdr[10] = 54; hdr[14] = 40;
    int w = SCR_W, h = SCR_H;
    memcpy(hdr + 18, &w, 4); memcpy(hdr + 22, &h, 4);
    hdr[26] = 1; hdr[28] = 24;
    fwrite(hdr, 1, 54, f);
    static unsigned char row[SCR_W * 3];
    const uint16_t *px = vram_abs(fb * FB_BYTES);
    for (int y = SCR_H - 1; y >= 0; y--) {
        for (int x = 0; x < SCR_W; x++) {
            unsigned p = px[y * BUF_W + x];
            int r = (p & 31) << 3, g = ((p >> 5) & 63) << 2, b = ((p >> 11) & 31) << 3;
            row[x * 3] = b; row[x * 3 + 1] = g; row[x * 3 + 2] = r;
        }
        fwrite(row, 1, sizeof(row), f);
    }
    fclose(f);
}

/* screenshot on demand (d-pad up in a race, SELECT in the menus): shot_user_NNN.bmp next to the program, numbered
   after the last one present */
static void __attribute__((unused)) user_shot(int fb) {
    static int next = -1;
    char nm[32], path[320];
    if (next < 0) {
        for (next = 0; next < 1000; next++) {
            snprintf(nm, sizeof(nm), "shot_user_%03d.bmp", next);
            make_path(path, sizeof(path), nm);
            FILE *f = fopen(path, "rb");
            if (!f) break;
            fclose(f);
        }
    }
    if (fb < 0 || next >= 1000) return;
    snprintf(nm, sizeof(nm), "shot_user_%03d.bmp", next++);
    save_bmp(nm, fb);
}

/* ------------------------------------------------------------ race --------- */
static Track g_track;
static CarModel g_models[MAX_CARS];          /* the race's distinct models */
static int g_nmodels;
static const CarModel *g_model[MAX_CARS];   /* per car; cars of the same model and body style share one (read-only:
                                               livery, dents and race number are per car) */
static uint32_t __attribute__((aligned(64))) g_cluts[MAX_CARS][256];

typedef struct {
    int track, car, opponents, view, me, traffic, manual, difficulty;
    int cat[MAX_CARS];        /* front end: nfs5.car index per racer (-1: g_cars model of `car`) */
    uint32_t paint[MAX_CARS]; /* body colour per racer (R | G << 8 | B << 16) */
    uint32_t stripe[MAX_CARS][2];   /* stripe colours 1/2 when has_stripe & 1 (else from the catalogue colour entry) */
    uint32_t intc[MAX_CARS];        /* interior colour when has_stripe & 2 */
    uint8_t has_stripe[MAX_CARS];
    int laps, direction;
    float tune[17];           /* car setup (tune.c order, TUNE_N) */
    int has_tune;
    int abs, traction;        /* Car.ABS / Car.Traction for the player (only when the car has them) */
    int damage;               /* Game.Damage: zone damage on handling + visible dents (default 1) */
    int driver[MAX_CARS];     /* AI racer: nfs5.per record (-1: random) */
    int part[MAX_CARS];       /* knockout: participant of each racer */
    int ko_laps;              /* quick knockout: last car out on every lap */
    int title_sid;            /* race summary title (hud.loc) */
    int fe_track;             /* nfs5.trk index (records) */
    int carry;                /* Evolution: the player's car starts with the damage zones in `zone` */
    const uint8_t *parts[MAX_CARS][20];   /* Evolution: installed parts (nfs5.prt records) per racer */
    int nparts[MAX_CARS];
    float part_dmg[20];                   /* Evolution: the player's part damage (0..100) */
    float zone[10];
    int scene;                /* Factory Driver: scenario <track>_st<scene>.scn, 0 = none */
    int mission;              /* Factory Driver: nfs5.fac record + 1, 0 = not a mission */
    int testdrive;            /* Evolution test drive: no career effects, no record */
    int night;                /* Factory Driver: nfs5.fac +0x28 (2 night, 1 dusk), 0 day */
    int cops;                 /* Factory Driver: police on patrol (nfs5.fac +0x26) */
    int ntcat, tcat[8];       /* traffic models (catalogue indices) from the event, 0 = the eas/eden mix */
} Setup;
static const float g_vd_list[] = {300, 500, 800, 1200};

static CarParams g_params[MAX_CARS];
static int g_bank[MAX_CARS];   /* engine sound bank per car */
static int g_engine_start;     /* play the engine start sample on the next race frame */

/* engine mix parameters of a sim variant: data/sound/spl/<variant>.spl (13 ints, EngineAudio_Load 0x4acc10);
   the mixer's defaults when missing */
static void load_car_spl(int i, const char *variant) {
    char p[320], v[64];
    int32_t spl[13];
    snprintf(v, sizeof(v), "%s", variant);
    for (char *c = v; *c; c++) if (*c >= 'A' && *c <= 'Z') *c += 32;
    snprintf(p, sizeof(p), "%sdata/sound/spl/%s.spl", g_base, v);
    FILE *f = fopen(p, "rb");
    int ok = f && fread(spl, 4, 13, f) == 13;
    if (f) fclose(f);
    audio_set_engine_spl(i, ok ? spl : NULL);
    /* loudness match (tools/engine_levels.py): "<variant> g0 g1 g2 g3" per view mode */
    float g[4] = {1, 1, 1, 1};
    snprintf(p, sizeof(p), "%sdata/sound/levels.txt", g_base);
    f = fopen(p, "r");
    if (f) {
        char line[128], name[64];
        float a[4];
        while (fgets(line, sizeof(line), f))
            if (sscanf(line, "%63s %f %f %f %f", name, &a[0], &a[1], &a[2], &a[3]) == 5 && !strcmp(name, v)) {
                memcpy(g, a, sizeof(g));
                break;
            }
        fclose(f);
    }
    audio_set_engine_level(i, g);
}

/* data/sound/cars.txt: "<car> <bank> <spl variant>" -> load the bank of a car and set its mix parameters */
static int load_car_sound(int i, const char *car) {
    char p[320], line[128], bank[32] = "", spl[64] = "";
    snprintf(p, sizeof(p), "%sdata/sound/cars.txt", g_base);
    FILE *f = fopen(p, "r");
    if (!f) return -10;
    while (fgets(line, sizeof(line), f)) {
        char c[48], b[32], s[64] = "";
        if (sscanf(line, "%47s %31s %63s", c, b, s) >= 2 && !strcmp(c, car)) { strcpy(bank, b); strcpy(spl, s); break; }
    }
    fclose(f);
    if (!bank[0]) return -11;
    load_car_spl(i, spl);
    snprintf(p, sizeof(p), "%sdata/sound/%s.snd", g_base, bank);
    return audio_bank_load(p, bank, i != 0);
}
static float g_anim_eye[3], g_anim_back[3];   /* last frame's camera, for the distance limit of track animations */
static int g_anim_eye_ok;
static float g_prof[6];   /* bench: game logic parts, ms summed over frames */
static int g_prof_n, g_prof_reset = 1;
static Vehicle g_veh[MAX_CARS];
static Race g_rs;              /* race session of a front-end race */
static AiDriver g_ai[MAX_CARS];
static CarDamage g_dmg[MAX_CARS];
#define DMG_VERTS_PER_FRAME 2500   /* deformed vertices rebuilt per frame (a car has ~9k in LOD 0/1) */
static RoadGrid g_road;
static int g_nrc;          /* racers: vehicles 0 .. g_nrc-1 */
static char g_me_msg[64];  /* set when the ME watchdog fired */
static int g_ntr;          /* traffic: vehicles g_nrc .. g_nrc+g_ntr-1 */

static int g_ncop;               /* police on patrol: the last g_ncop traffic vehicles (Factory Driver, nfs5.fac +0x26) */
static int32_t g_cop_pt[8][2];   /* their start points from tracks/<t>.cop: track node, direction (1 along the track) */

/* nearest centre-line slice to an original-coordinate point */
static int slice_near(const float *p) {
    int best = 0;
    float bd = 1e30f;
    for (int i = 0; i < g_track.npath; i++) {
        float dx = g_track.path[i].x + p[0], dz = g_track.path[i].z - p[2];
        float d = dx * dx + dz * dz;
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

/* lightning: the whole frame brightened (weather_flash), added white */
/* world fog of the weather keys (D3D exponential fog, density k per metre) as the GE's linear fog: the linear ramp
   0..1.6/k crosses exp at about 1/k (63 %). Used when it ends before the track's own fade (fxoff 256: off). */
/* opponent list: time gaps in seconds. Every racer's passing time is kept per 6 m slice of progress (ring of 1024
   slices = 6 km back); a car ahead is (now - its time at the player's slice) seconds ahead, a car behind the
   player's time at its slice minus now. The list showed metres before (user: looked like milliseconds). */
#define GAP_RING 1024
static float g_gap_t[MAX_CARS][GAP_RING];
static int g_gap_k[MAX_CARS][GAP_RING], g_gap_last[MAX_CARS];
static float g_gap_clock = -1;
static void gap_times(HudInfo *hi, int nrace, float t) {
    if (t < g_gap_clock || g_gap_clock < 0) {   /* a new race (or restart) */
        for (int i = 0; i < MAX_CARS; i++) {
            g_gap_last[i] = INT32_MIN;
            for (int k = 0; k < GAP_RING; k++) g_gap_k[i][k] = INT32_MIN;
        }
    }
    g_gap_clock = t;
    for (int i = 0; i < nrace && i < MAX_CARS; i++) {
        float pr = g_veh[i].progress;
        if (!(pr > -1e6f && pr < 1e6f)) continue;
        int k = (int)floorf(pr);
        if (g_gap_last[i] == INT32_MIN || k < g_gap_last[i] - GAP_RING) g_gap_last[i] = k - 1;
        for (int j = g_gap_last[i] + 1; j <= k && j - g_gap_last[i] <= GAP_RING; j++) {
            g_gap_t[i][j & (GAP_RING - 1)] = t; g_gap_k[i][j & (GAP_RING - 1)] = j;
        }
        if (k > g_gap_last[i]) g_gap_last[i] = k;
    }
    int kp = (int)floorf(g_veh[0].progress);
    for (int i = 1; i < nrace && i < MAX_CARS; i++) {
        int ki = (int)floorf(g_veh[i].progress);
        float gap = 0;
        if (ki == kp) gap = 0;   /* same slice (also the grid: nobody has passed it yet) */
        else if (ki > kp) { if (g_gap_k[i][kp & (GAP_RING - 1)] == kp) gap = t - g_gap_t[i][kp & (GAP_RING - 1)]; }
        else if (g_gap_k[0][ki & (GAP_RING - 1)] == ki) gap = g_gap_t[0][ki & (GAP_RING - 1)] - t;
        hi->gap[i] = gap;
    }
}

static void frame_fog(float *f0, float *f1, uint32_t *col) {
    uint32_t c;
    float k = weather_fog(&c);
    if (k <= 0 || (g_fx_off & 256)) return;
    *col = c | 0xFF000000u;
    float e = 1.6f / k;
    if (e < *f1) { *f1 = e; *f0 = 0; }
}

static void draw_flash(float a) {
    if (a < 0.01f) return;
    typedef struct { uint32_t c; int16_t x, y, z, pad; } CV;
    CV *v = sceGuGetMemory(2 * sizeof(CV));
    uint32_t col = (uint32_t)(a > 1 ? 255 : a * 255) << 24 | 0xFFFFFF;
    v[0].c = col; v[0].x = 0; v[0].y = 0; v[0].z = 0;
    v[1].c = col; v[1].x = 480; v[1].y = 272; v[1].z = 0;
    sceGuDisable(GU_DEPTH_TEST);
    sceGuDisable(GU_TEXTURE_2D);
    sceGuDisable(GU_FOG);
    sceGuEnable(GU_BLEND);
    sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_FIX, 0, 0xFFFFFF);
    sceGuDrawArray(GU_SPRITES, GU_COLOR_8888 | GU_VERTEX_16BIT | GU_TRANSFORM_2D, 2, 0, v);
    sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_ONE_MINUS_SRC_ALPHA, 0, 0);
    sceGuDisable(GU_BLEND);
    sceGuEnable(GU_TEXTURE_2D);
    sceGuEnable(GU_FOG);
    sceGuEnable(GU_DEPTH_TEST);
}

/* traffic spread over the track, alternating direction (oncoming on the other side of the centre line) */
static void place_traffic(void) {
    int np = g_track.npath;
    for (int k = g_ntr - g_ncop; k < g_ntr; k++) {   /* police: at the .cop start points, cruising 72 km/h */
        Vehicle *v = &g_veh[g_nrc + k];
        const int32_t *cp = g_cop_pt[k - (g_ntr - g_ncop)];
        int slice = g_oai.nnodes && cp[0] >= 0 && cp[0] < g_oai.nnodes ? slice_near(g_oai.node[cp[0]].pos) : 45;
        if (slice < 8) slice = 8;
        if (slice > np - 9) slice = np - 9;
        int dir = cp[1] ? 1 : -1;
        v->dir = dir;
        v->laps = 0;
        vehicle_place(v, &g_track, &g_road, slice, dir > 0 ? -2.6f : 2.6f);
        AiDriver *a = &g_ai[g_nrc + k];
        a->cruise = 20.0f;
        a->lane_now = dir > 0 ? -2.6f : 2.6f;
    }
    for (int k = 0; k < g_ntr - g_ncop; k++) {
        Vehicle *v = &g_veh[g_nrc + k];
        int dir = (k & 1) ? -1 : 1;
        int slice = 45 + (int)((float)(k + 1) / (g_ntr - g_ncop + 1) * (np - 70));
        v->dir = dir;
        v->laps = 0;
        vehicle_place(v, &g_track, &g_road, slice, dir > 0 ? -2.6f : 2.6f);
        AiDriver *a = &g_ai[g_nrc + k];
        a->cruise = 16.0f + 2.5f * (k % 4);   /* 58 .. 85 km/h */
        a->lane_now = dir > 0 ? -2.6f : 2.6f;
    }
}
static int g_at_night = -1;   /* autotest `night N`: force night (2) / dusk (1) / day (0) */
static int g_at_decal = -1;   /* autotest `decal N`: race number N on the player's car */
static TexRec *g_decals[MAX_CARS];   /* race number textures (player: OwnedCar.DecalNum) */
static int g_at_view = -1;    /* autotest `view N`: view distance index for shots */
static int g_at_slice = -1;   /* autotest `slice N`: shots at this centre-line slice */
static int g_at_sweep;        /* autotest `sweep N`: shots mode takes one shot every N slices along the whole track */
static int g_at_sweepn;       /* autotest `sweepn N`: at most N sweep shots */
static int g_at_holes;        /* autotest `holes 1`: clear colour magenta, sky and skirt off (gaps in the geometry show) */
static int g_at_clip = 1;   /* autotest `clip 0`: bench segments without software clipping (cost check) */
/* NFS5_RELEASE (make RELEASE=1, the build in the release package): no debug overlay, no debug keys (autopilot, car
   reset, HUD toggle, frame rate mode, ME toggle) and no screenshot keys; the development build keeps them all */
#ifdef NFS5_RELEASE
static int g_clip = 1, g_hud = 1, g_autopilot = 1, g_view = 1;
#else
static int g_clip = 1, g_hud = 2, g_autopilot = 1, g_view = 1;
#endif
static int g_cam_valid;   /* 0: the next camera() call starts settled (reset, view change, replay jump) */
/* the player's camera: TRIANGLE steps through the four slots of the options' camera page (Camera.1..4, config
   key 0x148 -> 0x658294, cycled by 0x465a60); a slot holds camera view 0..3 */
static int g_cam_slot;
static int g_at_cam = -1;   /* autotest: the view of camera slot 1 */
static uint32_t g_car_rgb[MAX_CARS];   /* paint of each car (HUD list colours) */
static float g_dcam[MAX_CARS][6];   /* per car: drivercampos (right, up, forward from the centre) + drivercamrot */

/* camera mode table: offset (right, up, forward from the car centre) at 0x5cf610 + 16 * mode, a word at +0xc.
   Names from 0x5d6470: 0 BumperCam, 1 BumperCam2 (the driver's eye: its offset is replaced by the player car's
   drivercampos, its orientation by drivercamrot, 0x4642xx), 2..4 TailCam0..2, 5..7 HeliCam0..2, 8 ShotgunCam2,
   9 ShotgunCam3. The options' camera pictures (optart.fsh) show views 0..3: bumper, cockpit, near and far chase. */
#define CAM_NMODES 10
static const float CAM_OFS[CAM_NMODES][3] = {{0, 0.4f, 0.9f},   {0, 0.4f, 0.9f},  {0, 1.15f, -3.3f}, {0, 1.35f, -4.5f},
                                             {0, 1.15f, -4.8f}, {0, 2.0f, -6.0f}, {0, 2.0f, -6.0f},  {0, 4.9f, -6.7f},
                                             {-1.75f, 0.25f, -3.75f}, {0, 1.53f, 4.1f}};

/* data/cars/drivercam.txt (tools/convert.py driver_cams): the body style's line, else the model's default */
static void load_driver_cam(int i, const char *model, int style) {
    static const float def[6] = {-0.35f, 0.4f, -0.15f, 3.0f, 0, 0};
    memcpy(g_dcam[i], def, sizeof(def));
    char p[320], line[160], mn[32];
    snprintf(p, sizeof(p), "%sdata/cars/drivercam.txt", g_base);
    FILE *f = fopen(p, "r");
    if (!f) return;
    int found = 0;
    while (fgets(line, sizeof(line), f)) {
        int k;
        float v[6];
        if (sscanf(line, "%31s %d %f %f %f %f %f %f", mn, &k, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 8) continue;
        if (strcmp(mn, model)) continue;
        if (k == style || (k == -1 && !found)) { memcpy(g_dcam[i], v, sizeof(v)); found = k == style ? 2 : 1; }
        if (found == 2) break;
    }
    fclose(f);
}

/* frees everything a race loaded */
static void race_free(void) {
    audio_banks_free();
    objects_free();
    weather_free();
    physics_unload();
    road_free(&g_road);
    track_free(&g_track);
    mission_clear(&g_ms);
    free(g_intro_blob);
    g_intro_blob = NULL;
    g_intro_fr = NULL;
    g_intro_n = 0;
    for (int i = 0; i < MAX_CARS; i++) {
        damage_free(&g_dmg[i]);
        free(g_decals[i]);
        g_decals[i] = NULL;
        g_model[i] = NULL;
    }
    for (int i = 0; i < g_nmodels; i++) car_free(&g_models[i]);
    g_nmodels = 0;
}

/* the model of a .car file, loaded once per race; NULL and the error in *e on failure */
static const CarModel *race_model(const char *path, int *e) {
    static char key[MAX_CARS][48];
    const char *f = strrchr(path, '/');
    f = f ? f + 1 : path;
    for (int k = 0; k < g_nmodels; k++) if (!strcmp(key[k], f)) return &g_models[k];
    if ((*e = car_load(&g_models[g_nmodels], path)) != 0) return NULL;
    snprintf(key[g_nmodels], sizeof(key[0]), "%s", f);
    return &g_models[g_nmodels++];
}

/* message for a failed loader: what = "Track", "Car" ..., e = LOAD_* or the loader's own code */
static int load_error(char *err, int errn, const char *what, const char *name, int e) {
    if (e == LOAD_NOMEM) snprintf(err, errn, "Not enough memory to load the race (%s %s). Try fewer cars or another track.", what, name);
    else if (e == LOAD_MISSING) snprintf(err, errn, "%s %s: file missing or incomplete. Please run the converter again.", what, name);
    else snprintf(err, errn, "%s %s: error %d", what, name, e);
    return -1;
}

/* memory the game can still allocate (KB): allocate 256 KB blocks until malloc fails, touch them, free them.
   (The kernel's free-memory figure does not count what the heap already owns.) */
static int heap_free_kb(void) {
    static void *blk[320];
    int n = 0;
    while (n < 320) {
        void *p = malloc(256 * 1024);
        if (!p) break;
        ((volatile char *)p)[0] = 1;
        ((volatile char *)p)[256 * 1024 - 1] = 1;
        blk[n++] = p;
    }
    for (int i = 0; i < n; i++) free(blk[i]);
    return n * 256;
}

static int g_mirror;   /* MIRROR, see player_input */

/* starting grid: the original grid (oai_grid_slot) from the start node (s0 < 0) or from the graph node at
   centre-line slice s0 (bench spots); the player stands last, as in the original */
static void place_grid(int s0, int n) {
    int start = s0 < 0 ? g_oai.start : vehicles_node_at_slice(&g_track, s0);
    for (int i = 0; i < n; i++) {
        g_veh[i].laps = 0;
        g_veh[i].placed = 0;
        vehicle_place_grid(&g_veh[i], &g_track, start, n, g_at_gridfirst ? i + 1 : n - i);
        g_ai[i].lane_now = g_veh[i].lat;
    }
    vehicles_race_start(g_veh, n);
    skid_clear();
    g_cam_valid = 0;
}

/* Factory Driver: the player at the scenario's Start trigger; opponents (approximation) two abreast behind it */
static void place_mission(int n) {
    float pos[3], fwd[3];
    if (!mission_start_pose(&g_ms, pos, fwd)) return;
    float l = sqrtf(fwd[0] * fwd[0] + fwd[2] * fwd[2]);
    float fx = l > 1e-4f ? fwd[0] / l : 0, fz = l > 1e-4f ? fwd[2] / l : 1;
    for (int i = 0; i < n; i++) {
        float p[3] = {pos[0], pos[1], pos[2]};
        if (i) {
            float back = 7.0f * ((i + 1) / 2), side = (i & 1) ? 2.6f : -2.6f;
            p[0] += -fx * back + fz * side;
            p[2] += -fz * back - fx * side;
        }
        g_veh[i].placed = 0;
        vehicle_place_at(&g_veh[i], &g_track, p, fwd);
    }
    vehicles_race_start(g_veh, n);
    mission_reset(&g_ms, &g_track);
    g_cam_valid = 0;
}

/* zone damage at the start: Evolution carries the player's car damage over; installed parts take their share
   of it (0x493cf0) */
static void start_damage(const Setup *su) {
    for (int i = 0; i < g_nrc; i++) {
        OCar *c = &g_veh[i].oc;
        memset(c->damage, 0, sizeof(c->damage));
        if (i == 0 && su->carry) memcpy(c->damage, su->zone, sizeof(su->zone));
        opart_damage_begin(c, g_params[i].part_stored);
    }
}

static int g_roof_down;   /* the player's convertible with the top down (Car.Roof / .CABRIODOWN) */
static int g_night;       /* Setup.night of the running race */

static int load_race_data(const Setup *su, char *err, int errn) {
    car3d_free();   /* the front end's preview car */
    g_roof_down = su->cat[0] >= 0 && g_race.roof && fg_car_has(su->cat[0], "Car.Roof");
    char p[320];
    race_free();   /* all of the last race, before the new track needs the memory */
    g_night = g_at_night >= 0 ? g_at_night : su->night;
    hud_setup(su->cat[0] >= 0 ? fg_car(su->cat[0]) : NULL, 0, g_night == 2);
    snprintf(p, sizeof(p), "%sdata/tracks/%s.trk", g_base, g_tracks[su->track]);
    load_progress(1);
    int e = track_load(&g_track, p);
    if (e) return load_error(err, errn, "track", g_tracks[su->track], e);
    load_progress(3);
    int scene = su->scene > 0 ? su->scene : g_at_scene;   /* autotest `scene N`: a scenario in any race */
    g_free_roam = scene > 0;
    g_resets = 0;
    if (scene > 0) {   /* before anything keeps pointers into the track: mission_load grows it */
        snprintf(p, sizeof(p), "%sdata/tracks/%s_st%d.scn", g_base, g_tracks[su->track], scene);
        e = mission_load(&g_ms, &g_track, p);
        if (e) return load_error(err, errn, "scenario of", g_tracks[su->track], e);
    }
    snprintf(p, sizeof(p), "%sdata/tracks/%s_cameras.scn", g_base, g_tracks[su->track]);
    tvcam_load(p);   /* replay TV cameras (none: chase camera) */
    snprintf(p, sizeof(p), "%sdata/tracks/%s.wx", g_base, g_tracks[su->track]);
    weather_load(p);   /* rain and snow keys (none: dry) */
    {   /* intro camera moves: pick one at random */
        snprintf(p, sizeof(p), "%sdata/tracks/%s.cam", g_base, g_tracks[su->track]);
        FILE *f = fopen(p, "rb");
        if (f) {
            fseek(f, 0, SEEK_END);
            long n = ftell(f);
            fseek(f, 0, SEEK_SET);
            g_intro_blob = n > 8 ? malloc(n) : NULL;
            if (g_intro_blob && fread(g_intro_blob, 1, n, f) == (size_t)n && !memcmp(g_intro_blob, "NF5A", 4)) {
                uint32_t moves = ((uint32_t *)g_intro_blob)[1];
                uint32_t pick = moves ? (uint32_t)(now_us() / 1000) % moves : 0, off = 8;
                for (uint32_t k = 0; k < moves && off + 8 <= (uint32_t)n; k++) {
                    uint32_t fn = *(uint32_t *)(g_intro_blob + off);
                    if (off + 8 + fn * 36 > (uint32_t)n) break;
                    if (k == pick) { g_intro_fr = (const float *)(g_intro_blob + off + 8); g_intro_n = (int)fn; break; }
                    off += 8 + fn * 36;
                }
            }
            fclose(f);
        }
    }
    snprintf(p, sizeof(p), "%sdata/tracks/%s.col", g_base, g_tracks[su->track]);
    e = physics_load_track(p, !strcmp(g_tracks[su->track], "autobahn"));
    if (e) return load_error(err, errn, "collision data of", g_tracks[su->track], e);
    {
        if (g_at_nosmk) g_oworld.nsmk = 0;
        else mission_attach_smacks(&g_ms, &g_track, &g_oworld);   /* Factory Driver cones: original object cars */
    }
    {
        char per[320];
        g_mirror = g_hud_mirror = (su->direction & 2) != 0;
        snprintf(p, sizeof(p), "%sdata/tracks/%s%s.ai", g_base, g_tracks[su->track], (su->direction & 1) ? "_b" : "");
        snprintf(per, sizeof(per), "%sdata/ai/drivers.per", g_base);
        e = physics_load_ai(p, per);
        if (e) return load_error(err, errn, "AI data of", g_tracks[su->track], e);
    }
    /* player car + opponents (different Porsches, cycling through the list) */
    int names[MAX_CARS];
    memset(g_veh, 0, sizeof(g_veh));
    names[0] = su->car;
    int k = su->car;
    for (int i = 1; i <= su->opponents; i++) {
        do { k = (k + 7) % g_ncars; } while (!is_porsche(g_cars[k]));
        names[i] = k;
    }
    g_nrc = su->opponents + 1;
    g_ntr = su->traffic;
    if (g_nrc + g_ntr > MAX_CARS) g_ntr = MAX_CARS - g_nrc;
    {   /* traffic models: eas*, eden* in turn */
        int tk = 0;
        for (int i = 0; i < g_ntr; i++) {
            for (int tries = 0; tries < g_ncars; tries++) {
                tk = (tk + 1) % g_ncars;
                if (!strncmp(g_cars[tk], "eas", 3) || !strncmp(g_cars[tk], "eden", 4)) break;
            }
            names[g_nrc + i] = tk;
            tk = (tk + 2) % g_ncars;
            if (su->ntcat > 0) {   /* the event's own traffic models in turn */
                int mi = model_index(fg_car_model(su->tcat[i % su->ntcat]));
                if (mi >= 0) names[g_nrc + i] = mi;
            }
        }
    }
    g_ncop = 0;
    if (su->cops || g_at_cops) {   /* police on patrol: tracks/<t>.cop start points (count, then 5 x i32: 1, node, 0, dir, 1) */
        snprintf(p, sizeof(p), "%sdata/tracks/%s.cop", g_base, g_tracks[su->track]);
        FILE *f = fopen(p, "rb");
        int32_t n = 0;
        if (f && fread(&n, 4, 1, f) == 1)
            for (int k = 0; k < n && g_ncop < 6 && g_nrc + g_ntr + g_ncop < MAX_CARS; k++) {
                int32_t r[5];
                if (fread(r, 4, 5, f) != 5) break;
                g_cop_pt[g_ncop][0] = r[1];
                g_cop_pt[g_ncop][1] = r[3];
                g_ncop++;
            }
        if (f) fclose(f);
        const char *tn = g_tracks[su->track];
        int german = !strcmp(tn, "autobahn") || !strcmp(tn, "alps") || !strcmp(tn, "forest") || !strcmp(tn, "farmland");
        int cm = find_name(g_cars, g_ncars, german ? "cop993_german" : "cop993");
        if (cm < 0) g_ncop = 0;
        for (int k = 0; k < g_ncop; k++) names[g_nrc + g_ntr + k] = cm;
        g_ntr += g_ncop;
    }
    for (int i = 0; i < g_nrc; i++)
        if (su->cat[0] >= 0 && su->cat[i] >= 0) names[i] = model_index(fg_car_model(su->cat[i]));
    for (int i = 0; i < g_nrc + g_ntr; i++) {
        snprintf(p, sizeof(p), "%sdata/cars/%s.car", g_base, g_cars[names[i]]);
        {   /* the catalogue variant's body style (nfs5.car +0x1c0, .BODYSTYLE): <model>_s<k>.car */
            int ci = i < g_nrc && su->cat[0] >= 0 ? su->cat[i] : -1;
            int st = ci >= 0 ? fg_car_style(ci) : 0;
            if (st > 0) {
                char q[320];
                snprintf(q, sizeof(q), "%sdata/cars/%s_s%d.car", g_base, g_cars[names[i]], st);
                SceUID fd = sceIoOpen(q, PSP_O_RDONLY, 0);
                if (fd >= 0) { sceIoClose(fd); snprintf(p, sizeof(p), "%s", q); }
            }
        }
        const CarModel *m = g_model[i] = race_model(p, &e);
        if (!m) return load_error(err, errn, "car", g_cars[names[i]], e);
        int cat = i < g_nrc && su->cat[0] >= 0 ? su->cat[i] : -1;
        g_car_rgb[i] = cat >= 0 ? su->paint[i] : m->paints[i % (m->npaints ? m->npaints : 1)];
        {   /* livery: body, stripe 1/2, interior colour and stripe package (paint bands, assets.c car_make_clut) */
            uint32_t col[4] = {g_car_rgb[i], g_car_rgb[i], g_car_rgb[i], 0x646362};
            int pkg = 0;
            if (cat >= 0) {
                fg_livery(cat, g_car_rgb[i], i == 0 ? g_player_pcode : -1, i == 0 ? g_player_interior : 0, col, &pkg);
                if (su->has_stripe[i] & 1) { col[1] = su->stripe[i][0]; col[2] = su->stripe[i][1]; }
                if (su->has_stripe[i] & 2) col[3] = su->intc[i];
            }
            car_make_clut(m, col, pkg, g_cluts[i]);
            int dn = i == 0 && cat >= 0 ? fg_race_number(g_player_interior) : -1, fw, fh;
            if (i == 0 && g_at_decal >= 0) dn = g_at_decal;
            if (dn >= 0 && car_decal_size(m, &fw, &fh)) g_decals[i] = car_decal_make(dn, col[0], fw, fh);
        }
        if (cat >= 0) {   /* the catalogue variant's own .sim and sound bank (nfs5.car +0xb1, +0x179) */
            char phy[320], sim[64];
            snprintf(sim, sizeof(sim), "%s", fg_car_sim(cat));
            for (char *c = sim; *c; c++) if (*c >= 'A' && *c <= 'Z') *c += 32;
            snprintf(p, sizeof(p), "%sdata/sims/%s.sim", g_base, sim);
            snprintf(phy, sizeof(phy), "%sdata/cars/%s.phy", g_base, g_cars[names[i]]);
            if (i < g_nrc && su->nparts[i]) car_params_parts(su->parts[i], su->nparts[i], i == 0 ? su->part_dmg : NULL);
            car_params_load(&g_params[i], p, phy, i == 0 ? su->manual : 0, i == 0 && su->has_tune ? su->tune : NULL);
            char bank[64];
            snprintf(bank, sizeof(bank), "%sdata/sound/%s.snd", g_base, (const char *)fg_car(cat) + 0x179);
            g_bank[i] = audio_bank_load(bank, (const char *)fg_car(cat) + 0x179, i != 0);
            if (g_bank[i] < 0) g_bank[i] = load_car_sound(i, g_cars[names[i]]);
            load_car_spl(i, sim);   /* the variant's own mix parameters (GameData/Sounds/<sim variant>.spl) */
        } else {
            snprintf(p, sizeof(p), "%sdata/cars/%s.sim", g_base, g_cars[names[i]]);
            car_params_load(&g_params[i], p, NULL, i == 0 ? su->manual : 0, i == 0 && su->has_tune ? su->tune : NULL);
            g_bank[i] = load_car_sound(i, g_cars[names[i]]);
        }
        memset(&g_veh[i], 0, sizeof(g_veh[i]));
        g_veh[i].p = &g_params[i];
        car_wheels_from_model(m, g_veh[i].wg);
        load_driver_cam(i, g_cars[names[i]], cat >= 0 ? fg_car_style(cat) : 0);
        load_progress(4 + 5 * (i + 1) / (g_nrc + g_ntr));
    }
    e = road_build(&g_road, &g_track);
    if (e) return load_error(err, errn, "road grid of", g_tracks[su->track], e);
    {
        char smp[300];
        snprintf(smp, sizeof(smp), "%sdata/tracks/%s.smp", g_base, g_tracks[su->track]);
        g_objects_matched = objects_setup(&g_track, &g_oworld, smp);   /* after mission props: smackables, smashing boxes */
    }
    track_cells(&g_track);   /* after mission props were added */
    load_progress(10);
    vehicles_ai_setup(g_veh, g_nrc, su->difficulty, su->driver);
    g_odamage = su->damage;
    place_grid(-1, g_nrc);
    place_mission(g_nrc);
    place_traffic();
    start_damage(su);
    g_engine_start = 1;
    g_view = su->view;
    return 0;
}

static int load_race(const Setup *su, char *err, int errn) {
    int e = load_race_data(su, err, errn);
    if (e) race_free();   /* the menus need the memory again */
    return e;
}

/* the race again from the grid: cars, damage and race state reset */
static void race_restart(const Setup *su) {
    for (int i = 0; i < g_nrc + g_ntr; i++) {
        damage_free(&g_dmg[i]);
        g_veh[i].finished = 0;
        g_veh[i].oc.field_b50 = 0;
        memset(g_veh[i].hit, 0, sizeof(g_veh[i].hit));
    }
    for (int i = 0; i < g_nrc + g_ntr; i++) g_veh[i].out = 0;
    place_grid(-1, g_nrc);
    place_mission(g_nrc);
    place_traffic();
    start_damage(su);
    race_begin(&g_rs, g_nrc, su->laps, g_road.loop);
    g_rs.ko_laps = su->ko_laps;
    g_rs.title_sid = su->title_sid;
    g_rs.scenario = g_ms.active && g_ms.start >= 0;
    g_engine_start = 1;
}

typedef struct {
    double sum_ms, max_ms, sum_cpu, max_cpu, sum_ge, max_ge, sum_tris, max_tris, sum_main, sum_wait, max_wait;
    double sum_sim, max_sim, sum_audio, max_dmg;
    int dmg_updates;
    int frames, over16, over33, missed0;
} Bench;

static void bench_reset(Bench *b) { memset(b, 0, sizeof(*b)); b->missed0 = g_missed; g_air_max = 0; }
static int bench_impacts;   /* crash sounds started (whole session) */

/* GE completion time (finish callback, runs in interrupt context) */
static volatile uint64_t g_ge_done_us;
static void ge_finish_cb(int id) { (void)id; g_ge_done_us = now_us(); }

static int g_lights_test;   /* autotest `lights 1`: every light group lit on every car (glare check) */

typedef struct {
    int mode;           /* 0 none, 1 shots, 2 bench */
    int me;             /* use the Media Engine (default 1) */
    int all_tracks;
    char tracks[16][32];
    int ntr;
    char car[32];
    int seconds;
    int traffic;        /* traffic cars (default 0) */
    int direction;      /* 0 forward, 1 backward (2/3 mirrored) */
    int music;          /* play music during the race (default 1) */
    int difficulty;
    int roof;           /* mode fe: convertible top down (Car.Roof) */
    int rearview;       /* mode fe: rear view mirror on (Display.RearView) */
    int idle;           /* mode fe: the player stands still (no autopilot) */
    int startup;        /* mode fe: begin with the game start's player list */
    int intro;          /* play the intro films (EA logo, inPC) before the front end; autotests skip them */
    int camlog;         /* write camlog.txt: the player's pose and the camera of every frame */
    char profile[16];   /* mode fe: load this Evolution profile first */
    char fescreen[32];  /* mode fe: open this screen first (test of a screen without a key path) */
    int fescreens;      /* mode fe: open every screen named in fescreens.txt in turn, shot_s_<name>.bmp each */
    char fetrack[32];   /* mode fe: preset the quick race track (nfs5.trk name) and laps */
    int felaps, fekoopp;
    int fereplay;       /* mode fe: after a forced finish, view the replay (screenshots) and save it */
    int feforce;        /* mode fe: a race still running when its time is up is finished in the current order */
    char keys[256];     /* mode fe: key script (U D L R X O S=start, P screenshot, W wait) */
} AutoCfg;

static void read_autotest(AutoCfg *a) {
    memset(a, 0, sizeof(*a));
    char p[320];
    make_path(p, sizeof(p), "autotest.txt");
    FILE *f = fopen(p, "r");
    if (!f) return;
    a->mode = 2;
    a->me = 1;
    a->seconds = 20;
    a->music = 1;
    a->difficulty = 2;
    strcpy(a->car, "993");
    char line[256];
    while (fgets(line, sizeof(line), f)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!strncmp(line, "mode ", 5)) a->mode = !strcmp(line + 5, "shots") ? 1 : !strcmp(line + 5, "fe") ? 3 : 2;
        else if (!strncmp(line, "car ", 4)) strncpy(a->car, line + 4, 31);
        else if (!strncmp(line, "me ", 3)) a->me = atoi(line + 3);
        else if (!strncmp(line, "music ", 6)) a->music = atoi(line + 6);
        else if (!strncmp(line, "traffic ", 8)) a->traffic = atoi(line + 8);
        else if (!strncmp(line, "direction ", 10)) a->direction = atoi(line + 10);
        else if (!strncmp(line, "camera ", 7)) g_at_cam = atoi(line + 7) & 3;   /* view of camera slot 1 */
        else if (!strncmp(line, "difficulty ", 11)) a->difficulty = atoi(line + 11);
        else if (!strncmp(line, "fetrack ", 8)) strncpy(a->fetrack, line + 8, 31);
        else if (!strncmp(line, "fescreen ", 9)) strncpy(a->fescreen, line + 9, 31);
        else if (!strncmp(line, "fescreens ", 10)) a->fescreens = atoi(line + 10);
        else if (!strncmp(line, "profile ", 8)) strncpy(a->profile, line + 8, 15);
        else if (!strncmp(line, "roof ", 5)) a->roof = atoi(line + 5);
        else if (!strncmp(line, "rearview ", 9)) a->rearview = atoi(line + 9);
        else if (!strncmp(line, "idle ", 5)) a->idle = atoi(line + 5);
        else if (!strncmp(line, "startup ", 8)) a->startup = atoi(line + 8);
        else if (!strncmp(line, "intro ", 6)) a->intro = atoi(line + 6);
        else if (!strncmp(line, "movies ", 7)) g_fe_no_movies = !atoi(line + 7);
        else if (!strncmp(line, "lights ", 7)) g_lights_test = atoi(line + 7);
        else if (!strncmp(line, "fxoff ", 6)) g_fx_off = atoi(line + 6);
        else if (!strncmp(line, "mipbias ", 8)) g_mip_bias = atoi(line + 8);
        else if (!strncmp(line, "uvcentre ", 9)) { extern int g_uv_centre; g_uv_centre = atoi(line + 9); }
        else if (!strncmp(line, "ckskip ", 7)) { extern int g_cockpit_skip; g_cockpit_skip = atoi(line + 7); }
#ifndef NFS5_RELEASE
        else if (!strncmp(line, "gridfirst ", 10)) g_at_gridfirst = atoi(line + 10);
        else if (!strncmp(line, "memhog ", 7)) {   /* keep N MB allocated: low-memory test */
            int mb = atoi(line + 7), got = 0;
            static void *volatile hog;   /* volatile: gcc drops an unused malloc */
            while (got < mb && (hog = malloc(1 << 20)) != NULL) got++;
            g_at_memhog = got;
        }
#endif
        else if (!strncmp(line, "wxnode ", 7)) g_at_node = atoi(line + 7);
        else if (!strncmp(line, "offroad ", 8)) g_at_offroad = (float)atof(line + 8);
        else if (!strncmp(line, "smacktest ", 10)) g_at_smack = (float)atof(line + 10);
        else if (!strncmp(line, "smackbox ", 9)) g_at_smackbox = atoi(line + 9);
        else if (!strncmp(line, "scene ", 6)) g_at_scene = atoi(line + 6);
        else if (!strncmp(line, "nosmk ", 6)) g_at_nosmk = atoi(line + 6);
        else if (!strncmp(line, "mission ", 8)) g_at_mission = atoi(line + 8);
        else if (!strncmp(line, "cops ", 5)) g_at_cops = atoi(line + 5);
        else if (!strncmp(line, "hud ", 4)) g_hud = atoi(line + 4);
        else if (!strncmp(line, "night ", 6)) g_at_night = atoi(line + 6);
        else if (!strncmp(line, "decal ", 6)) g_at_decal = atoi(line + 6);
        else if (!strncmp(line, "view ", 5)) g_at_view = atoi(line + 5);
        else if (!strncmp(line, "slice ", 6)) g_at_slice = atoi(line + 6);
        else if (!strncmp(line, "sweep ", 6)) g_at_sweep = atoi(line + 6);
        else if (!strncmp(line, "sweepn ", 7)) g_at_sweepn = atoi(line + 7);
        else if (!strncmp(line, "holes ", 6)) g_at_holes = atoi(line + 6);
        else if (!strncmp(line, "clip ", 5)) g_at_clip = atoi(line + 5);
        else if (!strncmp(line, "camlog ", 7)) a->camlog = atoi(line + 7);
        else if (!strncmp(line, "felaps ", 7)) a->felaps = atoi(line + 7);
        else if (!strncmp(line, "fekoopp ", 8)) a->fekoopp = atoi(line + 8);
        else if (!strncmp(line, "feforce ", 8)) a->feforce = atoi(line + 8);
        else if (!strncmp(line, "fereplay ", 9)) a->fereplay = atoi(line + 9);
        else if (!strncmp(line, "keys ", 5)) strncpy(a->keys, line + 5, sizeof(a->keys) - 1);
        else if (!strncmp(line, "seconds ", 8)) a->seconds = atoi(line + 8);
        else if (!strncmp(line, "tracks ", 7)) {
            if (!strcmp(line + 7, "all")) a->all_tracks = 1;
            else {
                char *t = strtok(line + 7, ",");
                while (t && a->ntr < 16) { strncpy(a->tracks[a->ntr++], t, 31); t = strtok(NULL, ","); }
            }
        }
    }
    fclose(f);
}

/* rank of car i among the first n (1 = leading) */
static int race_position(int i, int n) {
    int pos = 1;
    for (int j = 0; j < n; j++)
        if (j != i && g_veh[j].progress > g_veh[i].progress) pos++;
    return pos;
}

/* MIRROR (config key 0x22, [0x65742c]): a presentation mirror as the original's (projection x negated 0x433440,
   steering wheel 0x438440, sound panning); the simulation runs on the unmirrored track. The player's steering is
   mirrored so that left on screen stays left. */

/* an analog axis as the original reads one (0x411b80): 0 inside the dead zone, then linear from the edge of the
   dead zone (0) to full deflection (1); before, the value jumped from 0 to the dead zone's 15 % of lock */
static float stick_axis(int raw, float dz) {
    float a = (raw - 128) / 127.0f, m = fabsf(a);
    if (m <= dz) return 0;
    m = (m - dz) / (1.0f - dz);
    if (m > 1) m = 1;
    return a < 0 ? -m : m;
}
/* steering response (port option, not in the original): sensitivity 10 = linear as the original, lower values
   blend in a cubic curve so the centre is flatter while full deflection still gives full lock
   (sensitivity 5: half deflection = 34 % lock) */
static float steer_curve(float x) {
    float c = (10 - g_steer_sens) * 0.085f, m = fabsf(x);
    float o = (1.0f - c) * m + c * m * m * m;
    return x < 0 ? -o : o;
}

/* player input -> vehicle 0 (or the AI when the autopilot drives) */
static void player_input(const SceCtrlData *pad, Vehicle *v) {
    float ax = steer_curve(stick_axis(pad->Lx, g_steer_dz * 0.01f)), ay = stick_axis(pad->Ly, g_pedal_dz * 0.01f);
    v->steer_in = g_mirror ? ax : -ax;
    float gas = (pad->Buttons & PSP_CTRL_CROSS) ? 1.0f : ay < 0 ? -ay : 0;
    float brk = (pad->Buttons & PSP_CTRL_SQUARE) ? 1.0f : ay > 0 ? ay : 0;
    /* reverse: the original's automatic box engages it when braking at a standstill and swaps the pedals */
    v->throttle = gas;
    v->brake = brk;
    v->handbrake = (pad->Buttons & PSP_CTRL_CIRCLE) ? 1.0f : 0.0f;
}

/* Camera of car i in mode `mode`, ported from the original (prsche-disasm camera/original.rs):
   Camera_UpdateBumper 0x461d50 (0: rigid), Camera_UpdateCockpit 0x461a30 (1: drivercampos, matrix turned by
   drivercamrot, eye offset smoothed 0.2/0.2/0.5 per step), Camera_UpdateTail 0x461e80 (2..4: table offset from
   the rear of the box, smoothed 0.1 horizontally / 0.05 vertically per 64 Hz step, speed-scaled lag and track slope
   for TailCam1/2, at least 4.94 m away) and Camera_UpdateHeli 0x4623d0 (5..7), aimed by Camera_LookAt 0x464bf0 at
   the car + a lift of 0.325 m (0.4 for the heli cams). The per-step factors are applied per frame as
   1 - (1 - k)^(64 dt), which is the same curve without the 64 Hz staircase. Offsets are in the original car frame
   (right, up, forward) from the box centre; render axes: model x = -right. */

/* ---- car shadows: port of R3DCar_DrawShadow 0x43b820 / 0x43b220 / 0x43b5b0 ----
   The original lays the SHAD texture of Render/common.fsh (black, alpha 136, rounded corners, a softer 1-pixel
   rim; corner UVs 0x5cd5f0 = the whole texture, vertex colour white) over the footprint of the collision box
   (half extents x and z about the car's position, along its axes). Near cars get an n x n grid whose vertices
   sit on the ground below them, n = 6 - int(d^2 / 100) with d the distance to the camera (at least 1: beyond
   ~24 m only the four corners). Ours: the same texture (data/fx/common.tex, drawn without the alpha test so the
   rim stays soft), lifted a little against the 16-bit depth buffer. */
#define SHADOW_N 6
static Vert g_shadow_v[2][MAX_CARS * SHADOW_N * SHADOW_N * 6];

/* race effect textures (tools/convert.py build_fx): 'NF5P', u32 count, 8 bytes pad, 16-aligned TexRecs */
static uint8_t *g_fx_blob;
static const TexRec *g_fx[TFX_N];
const TexRec *fx_tex(int k) { return k >= 0 && k < TFX_N ? g_fx[k] : NULL; }

static void fx_load(void) {
    char p[320];
    make_path(p, sizeof(p), "data/fx/common.tex");
    SceUID fd = sceIoOpen(p, PSP_O_RDONLY, 0);
    if (fd < 0) return;
    int size = sceIoLseek32(fd, 0, PSP_SEEK_END) - 16;
    uint32_t hdr[4];
    sceIoLseek32(fd, 0, PSP_SEEK_SET);
    if (size > 0 && sceIoRead(fd, hdr, 16) == 16 && hdr[0] == 0x5035464Eu &&
        (g_fx_blob = memalign(64, size)) != NULL && sceIoRead(fd, g_fx_blob, size) == size) {
        uint8_t *q = g_fx_blob;
        for (uint32_t k = 0; k < hdr[1] && k < TFX_N && q < g_fx_blob + size; k++) {
            const TexRec *t = (const TexRec *)q;
            g_fx[k] = t;
            q += (sizeof(TexRec) + t->w * t->h + 15) & ~15;
        }
        sceKernelDcacheWritebackRange(g_fx_blob, size);
    }
    sceIoClose(fd);
}

static int g_shd_hit, g_shd_miss, g_shd_low;   /* player shadow grid of the last frame: points on the ground / missed /
                                                  ground far below (autotest shot lines) */
static void build_shadows(SceneIn *in, int b, int ncars, int hide, const float *eye) {
    in->shadow_v = g_shadow_v[b];
    in->shadow_tex = g_fx[TFX_SHAD];
    in->nshadow = 0;
    Vert *w = g_shadow_v[b];
    for (int i = 0; i < ncars; i++) {
        const Vehicle *v = &g_veh[i];
        if (v->out || i == hide || !v->p) continue;
        const float *R = v->rax[0], *F = v->rax[2], *P = v->rpos;
        float hx = v->p->half[0], hz = v->p->half[2];
        if (!(hx > 0.3f) || !(hz > 0.5f)) { hx = 0.9f; hz = 2.2f; }
        float dx = P[0] - eye[0], dy = P[1] - eye[1], dz = P[2] - eye[2];
        float d2 = dx * dx + dy * dy + dz * dz;
        /* port (performance): none behind the camera (view z axis; the camera looks along -z) or past 200 m, and at
           most 4 x 4 cells instead of the original's 6 x 6 (0x43b5b0): ~25 us per ground query on the PSP */
        float rr = sqrtf(hx * hx + hz * hz) + 0.5f;
        if (dx * in->view[2] + dy * in->view[6] + dz * in->view[10] > rr || d2 > 200.0f * 200.0f) continue;
        int n = SHADOW_N - (int)(d2 * 0.01f);
        if (n > 4) n = 4;
        if (n < 1) n = 1;
        float lift = 0.03f + sqrtf(d2) * 0.002f;
        float gy[SHADOW_N + 1][SHADOW_N + 1][5];
        float y0s[SHADOW_N + 1][SHADOW_N + 1];
        uint8_t hit[SHADOW_N + 1][SHADOW_N + 1];
        int any = 0, nmiss = 0, nlow = 0;
        float off = 0;
        for (int r = 0; r <= n; r++)
            for (int c = 0; c <= n; c++) {
                float a = (2.0f * c / n - 1.0f) * hx, f = (2.0f * r / n - 1.0f) * hz;
                float x = P[0] + R[0] * a + F[0] * f, z = P[2] + R[2] * a + F[2] * f;
                float y0 = P[1] + R[1] * a + F[1] * f, h = 0, gn[3];
                g_ground_top = 1;   /* the drawn surface: terrain lying a few cm over the road edge hid the shadow */
                int ok = road_ground(&g_road, x, y0 + 1.0f, z, &h, gn, NULL);
                g_ground_top = 0;
                if (ok && !(h > y0 - 1.5f)) { ok = 0; nlow++; }
                if (ok) { any++; off += h - y0; } else nmiss++;
                hit[r][c] = (uint8_t)ok;
                y0s[r][c] = y0;
                gy[r][c][0] = x; gy[r][c][1] = h + lift; gy[r][c][2] = z;
                gy[r][c][3] = (float)c / n; gy[r][c][4] = (float)r / n;
            }
        if (i == 0) { g_shd_hit = any; g_shd_miss = nmiss; g_shd_low = nlow; }
        if (!any) continue;   /* airborne above nothing / off the collision world */
        /* points that miss the ground grid (gaps in the road grid, e.g. tunnels) lie on the plane of the hits parallel
           to the body: before they took the box bottom height and their cells cut the shadow under the road */
        off /= any;
        for (int r = 0; r <= n; r++)
            for (int c = 0; c <= n; c++)
                if (!hit[r][c]) gy[r][c][1] = y0s[r][c] + off + lift;
        Group *g = &in->shadow_g[in->nshadow++];
        g->first = (uint32_t)(w - g_shadow_v[b]);
        g->cx = P[0]; g->cy = P[1]; g->cz = P[2];
        g->r = sqrtf(hx * hx + hz * hz) + 0.5f;
        g->tex = -1; g->flags = 0; g->pad = 0;
        const uint32_t col = in->shadow_tex ? 0xFFFFFFFFu : 0x88000000u;
        for (int r = 0; r < n; r++)
            for (int c = 0; c < n; c++) {
                const float *q[4] = {gy[r][c], gy[r][c + 1], gy[r + 1][c + 1], gy[r + 1][c]};
                static const int ord[6] = {0, 1, 2, 0, 2, 3};
                for (int k = 0; k < 6; k++) {
                    const float *s = q[ord[k]];
                    w->u = s[3]; w->v = s[4]; w->c = col; w->x = s[0]; w->y = s[1]; w->z = s[2];
                    w++;
                }
            }
        g->count = (uint32_t)(w - g_shadow_v[b]) - g->first;
    }
}

/* ---- skid marks (SKDP of Render/common.fsh) ----
   Each wheel whose tyre skids (w+0xb8 >= 0.3) on the ground leaves a strip of 0.2 m width: one quad per 0.3 m of
   travel, dark, alpha by the skid amount, on the road surface (road_ground), lifted like the shadows. A ring of
   SKID_BLOCKS blocks of SKID_PER segments; the oldest block is overwritten. */
#define SKID_PER 32
#define SKID_BLOCKS 48
static Vert g_skid_v[SKID_BLOCKS * SKID_PER * 6];
static Group g_skid_g[SKID_BLOCKS];
/* g_skid_blk, g_skid_seg (block / segment being written), g_skid_max (largest skid, autotest log): top of file */                  /* block / segment being written */
static struct { float p[3], s[3]; int ok; float vpos; } g_skid_last[MAX_CARS][4];

static void skid_clear(void) {
    memset(g_skid_g, 0, sizeof(g_skid_g));
    memset(g_skid_last, 0, sizeof(g_skid_last));
    g_skid_blk = g_skid_seg = 0;
}

static void skid_add(const float *a, const float *sa, const float *b, const float *sb, float va, float vb, float alpha) {
    if (g_skid_seg >= SKID_PER) {
        g_skid_blk = (g_skid_blk + 1) % SKID_BLOCKS;
        g_skid_seg = 0;
        g_skid_g[g_skid_blk].count = 0;
    }
    Group *g = &g_skid_g[g_skid_blk];
    Vert *w = &g_skid_v[(g_skid_blk * SKID_PER + g_skid_seg) * 6];
    if (!g_skid_seg) {
        g->first = (uint32_t)(g_skid_blk * SKID_PER * 6);
        g->cx = a[0]; g->cy = a[1]; g->cz = a[2]; g->r = 1.0f;
        g->tex = -1; g->flags = 0; g->pad = 0;
    }
    int al = (int)(alpha * 200.0f);
    uint32_t col = (uint32_t)(al < 0 ? 0 : al > 255 ? 255 : al) << 24 | 0x202020u;
    const float q[4][5] = {{a[0] - sa[0], a[1] - sa[1], a[2] - sa[2], 0, va}, {a[0] + sa[0], a[1] + sa[1], a[2] + sa[2], 1, va},
                           {b[0] + sb[0], b[1] + sb[1], b[2] + sb[2], 1, vb}, {b[0] - sb[0], b[1] - sb[1], b[2] - sb[2], 0, vb}};
    static const int ord[6] = {0, 1, 2, 0, 2, 3};
    for (int k = 0; k < 6; k++) {
        const float *s = q[ord[k]];
        w[k].u = s[3]; w[k].v = s[4]; w[k].c = col; w[k].x = s[0]; w[k].y = s[1]; w[k].z = s[2];
    }
    /* grow the block's bounding sphere to hold b */
    float dx = b[0] - g->cx, dy = b[1] - g->cy, dz = b[2] - g->cz, d = sqrtf(dx * dx + dy * dy + dz * dz);
    if (d + 0.3f > g->r) g->r = d + 0.3f;
    g_skid_seg++;
    g->count = (uint32_t)g_skid_seg * 6;
}

static void skid_update(int ncars, const float *eye) {
    for (int i = 0; i < ncars; i++) {
        const Vehicle *v = &g_veh[i];
        const OCar *o = &v->oc;
        for (int k = 0; k < 4; k++) {
            typeof(g_skid_last[0][0]) *L = &g_skid_last[i][k];
            float sk = o->w[k].skid;
            if (sk > g_skid_max) g_skid_max = sk;
            if (g_lights_test) sk = 0.8f;   /* autotest `lights 1`: marks behind every car */
            if (v->out || o->w[k].airborne || !(sk >= 0.3f) || fabsf(v->speed) < 1.0f) { L->ok = 0; continue; }
            const float *R = v->rax[0], *F = v->rax[2], *P = v->rpos;
            const WheelGeo *wg = &v->wg[k];
            float x = P[0] + R[0] * wg->x + F[0] * wg->z, z = P[2] + R[2] * wg->x + F[2] * wg->z;
            float y0 = P[1] + R[1] * wg->x + F[1] * wg->z, h, gn[3];
            g_ground_top = 1;
            int gok = road_ground(&g_road, x, y0 + 1.0f, z, &h, gn, NULL);
            g_ground_top = 0;
            if (!gok || h < y0 - 1.5f) { L->ok = 0; continue; }
            float ex = x - eye[0], ey = h - eye[1], ez = z - eye[2];
            float p[3] = {x, h + 0.02f + sqrtf(ex * ex + ey * ey + ez * ez) * 0.0015f, z};
            float s[3] = {R[0] * 0.1f, R[1] * 0.1f, R[2] * 0.1f};
            if (!L->ok) { memcpy(L->p, p, sizeof(p)); memcpy(L->s, s, sizeof(s)); L->vpos = 0; L->ok = 1; continue; }
            float dx = p[0] - L->p[0], dz = p[2] - L->p[2], d = sqrtf(dx * dx + dz * dz);
            if (d < 0.3f) continue;
            if (d > 3.0f) { memcpy(L->p, p, sizeof(p)); memcpy(L->s, s, sizeof(s)); continue; }   /* teleport */
            float vb = L->vpos + d * 0.5f;
            skid_add(L->p, L->s, p, s, L->vpos, vb, sk > 1.0f ? 1.0f : sk);
            memcpy(L->p, p, sizeof(p)); memcpy(L->s, s, sizeof(s));
            L->vpos = vb - (float)(int)vb;
        }
    }
}

/* ---- car lights (R3DCar_UpdateLights 0x439360, R3DCar_DrawGlare 0x43cdd0) ----
   Groups: 0/1 headlights, 2/3 brake, 4..7 indicators, 8 reverse, 9 glints, 10/11 brake + indicator, 12/13 sirens.
   Race branch: brake (effective pedal car+0xd80, +0xd7f with the reversed pedals +0xd98) lights 2, 3, 10, 11;
   gear 0 (reverse) lights 8; the light switch, indicators and glints stay off (no night yet). Sirens of the police
   cars: the original keeps 12 and 13 lit; ours alternate them (2 Hz). Zone damage above 30 breaks the zone's
   lights (zones 0: 0/4, 2: 1/5, 4: 3/7/11, 6: 2/6/10, 5: 8, 8: 12/13). */
#define GLARE_MAX 40
static Vert g_glare_v[2][2][MAX_CARS * GLARE_MAX * 2];

static unsigned car_light_groups(const Vehicle *v, int cop, unsigned now_ms) {
    const OCar *o = &v->oc;
    unsigned lit = 0;
    if ((o->reverse_d98 ? o->gas_eff_d7f : o->brake_eff_d80) != 0) lit |= 1u << 2 | 1u << 3 | 1u << 10 | 1u << 11;
    if (o->gear_d82 == 0) lit |= 1u << 8;
    if (g_night) lit |= 1u << 0 | 1u << 1;   /* light switch: headlights at night and dusk */
    if (cop) lit |= (now_ms / 250) & 1 ? 1u << 12 : 1u << 13;
    static const struct { int zone; unsigned groups; } broken[6] = {
        {0, 1u << 0 | 1u << 4}, {2, 1u << 1 | 1u << 5}, {4, 1u << 3 | 1u << 7 | 1u << 11},
        {6, 1u << 2 | 1u << 6 | 1u << 10}, {5, 1u << 8}, {8, 1u << 12 | 1u << 13}};
    for (int k = 0; k < 6; k++)
        if (o->damage[broken[k].zone] > 30.0f) lit &= ~broken[k].groups;
    return lit;
}

static uint32_t argb_to_abgr(uint32_t c, int a) {
    return (uint32_t)a << 24 | (c & 0xFF) << 16 | (c & 0xFF00) | (c >> 16 & 0xFF);
}

static void build_glares(SceneIn *in, int b, int ncars, int hide, const float *eye, int replaying) {
    const float *V = in->view;
    const float R[3] = {V[0], V[4], V[8]}, U[3] = {V[1], V[5], V[9]}, F[3] = {-V[2], -V[6], -V[10]};
    unsigned now = (unsigned)(sceKernelGetSystemTimeWide() / 1000);
    in->nglare[0] = in->nglare[1] = 0;
    in->glare_tex[0] = g_fx[TFX_CARG];
    in->glare_tex[1] = g_fx[TFX_SPIK];
    for (int p = 0; p < 2; p++) in->glare_v[p] = g_glare_v[b][p];
    if (!in->glare_tex[0]) return;
    for (int i = 0; i < ncars; i++) {
        const Vehicle *v = &g_veh[i];
        const CarModel *cm = g_model[i];
        if (v->out || i == hide || !cm->nglares) continue;
        int cop = cm->name[0] == 'c' && cm->name[1] == 'o' && cm->name[2] == 'p';
        unsigned lit = replaying ? (cop ? car_light_groups(v, 1, now) & (1u << 12 | 1u << 13) : 0)
                                 : car_light_groups(v, cop, now);
        if (g_lights_test) lit = 0x3DFFu;   /* all but the glints (group 9) */
        if (!lit) continue;
        float m[16], wm[4][16];
        vehicle_matrices(v, m, wm);
        float dx = m[12] - eye[0], dy = m[13] - eye[1], dz = m[14] - eye[2];
        if (dx * dx + dy * dy + dz * dz > 250.0f * 250.0f) continue;
        for (int k = 0; k < cm->nglares && k < GLARE_MAX; k++) {
            const Glare *g = &cm->glares[k];
            if (g->group >= 32 || !(lit >> g->group & 1)) continue;
            float n[3], w[3];
            for (int j = 0; j < 3; j++) {
                n[j] = m[j] * g->nx + m[4 + j] * g->ny + m[8 + j] * g->nz;
                w[j] = m[j] * g->x + m[4 + j] * g->y + m[8 + j] * g->z + m[12 + j];
            }
            float f = -(n[0] * F[0] + n[1] * F[1] + n[2] * F[2]);
            if (f > 1.0f) f = 1.0f;
            if (g->dir) f = (f - 0.95f) * 20.0f;
            if (!(f > 0.1f)) continue;
            float e[3] = {eye[0] - w[0], eye[1] - w[1], eye[2] - w[2]};
            float dist = sqrtf(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
            if (!(dist > 1.0f)) continue;
            /* pulled toward the eye so the lamp's own body does not cut the sprite (the original biases its depth) */
            float pull = (dist * 0.5f < 0.4f ? dist * 0.5f : 0.4f) / dist;
            for (int j = 0; j < 3; j++) w[j] += e[j] * pull;
            float h = f * g->size;
            int a = (int)(f * 255.0f);
            uint32_t cols[2] = {argb_to_abgr(g->col0, a), argb_to_abgr(g->col1, a)};
            for (int p = 0; p < 2; p++) {
                Vert *q = &g_glare_v[b][p][in->nglare[p]];
                q[0].u = 0; q[0].v = 0; q[0].c = cols[p];
                q[1].u = 1; q[1].v = 1; q[1].c = cols[p];
                q[0].x = w[0] - (R[0] - U[0]) * h; q[0].y = w[1] - (R[1] - U[1]) * h; q[0].z = w[2] - (R[2] - U[2]) * h;
                q[1].x = w[0] + (R[0] - U[0]) * h; q[1].y = w[1] + (R[1] - U[1]) * h; q[1].z = w[2] + (R[2] - U[2]) * h;
                in->nglare[p] += 2;
            }
        }
    }
    for (int p = 0; p < 2; p++)
        if (in->nglare[p]) sceKernelDcacheWritebackRange(g_glare_v[b][p], in->nglare[p] * sizeof(Vert));
}

/* ---- camera (rewritten 2026-12-09) ----
   Every view hangs off the car's drawn pose (rpos/rax, attitude already low-passed in vehicles_interp).
   Bumper / driver (modes 0, 1): fixed to the body, offset from the mode table or the car's drivercampos, pitched
   by drivercamrot; nothing is smoothed here, so the cockpit (drawn with the same matrix) stands still in the
   picture. Chase / heli (2..7) and the shotgun views (8, 9): the camera rides on a heading and a pitch that follow
   the car with critically damped exponential lag (time constants per view), plus a lag on the pivot height
   against bumps. The eye is placed from these angles each frame (no smoothed world-space offset that could drift
   or pick up the body's motion), the distances are the original table's (tail views from the back of the box),
   and it looks at the car centre 1.3 m (heli 1.6 m) up, as Camera_LookAt's (car - eye) / 4 + lift. */
typedef struct {
    int valid, mode, car;
    float yaw, pitch, py;   /* followed heading, pitch (radians), pivot height */
    float clr;              /* share of the eye distance left free by walls (1 = all), see cam_clear */
} CamState;
static CamState g_cs;

/* tyre squeal level 0..1 as the original: Car_SkidSoundEvents 0x40fbc0 sums the skids w+0xb8 of the front pair
   and of the rear pair (each clamped to 10; silent with the car off the ground: height +0x424 >= 0.1 or ground
   normal +0x3a0 <= 0.5), the rear event at half volume; Sfx_PlayEvent 0x4a93c0 makes the voice volume
   min(127, 2 * 127 * sum) and Sfx_Play 0x4a9c10 scales it by 127 * 127 * 0x55 >> 21 (0.65). One squeal voice per
   car here: the louder of the two. (Before: the strongest single wheel x 2 at full level, so spinning rear wheels
   squealed out of every corner.) */
static float g_dbg_rumble, g_dbg_rumble_max;   /* autotest log: the player's rumble level */
static int squeal_sample(const Vehicle *v);
static float squeal_level(const Vehicle *v, float *pitch) {
    const OCar *c = &v->oc;
    *pitch = 1.0f;
    if (c->height_424 >= 0.1f || c->ground_up_3a0 <= 0.5f) return 0;
    float f = c->w[0].skid + c->w[1].skid, r = c->w[2].skid + c->w[3].skid;
    if (!(f > 0)) f = 0;
    if (f > 10) f = 10;
    if (!(r > 0)) r = 0;
    if (r > 10) r = 10;
    float sum = f > r * 0.5f ? f : r * 0.5f;
    /* pitch: Sfx_PlayEvent passes the voice controller min(127, sum * 65535 * 127 / 0xa0000); Voice_UpdatePitch
       0x589f40 adds (control - 64) * range * 100 / 64 cents, range = patch tag 0x0a (5 semitones for the road
       squeal 0x2a): light skids sound up to 5 semitones lower, the recorded pitch only at sum ~5 */
    int ctl = (int)(sum * 12.7f);
    if (ctl > 127) ctl = 127;
    *pitch = powf(2.0f, (float)((ctl - 64) * 5 * 100 / 64) * (1.0f / 1200.0f));
    float l = sum * 2.0f;
    return (l < 1.0f ? l : 1.0f) * 0.65f;
}

/* squeal sample (index from slot 0x28) by surface patch and tyre type, Sfx_PlayEvent 0x4a93c0; patch per surface
   class g_SurfaceSoundPatch 0x5cc4d8, tyre code from sim+0x1c0: 0 -> 0, 1 -> 2, 2 -> 1 */
static const int g_surf_patch[16] = {10, 5, 7, 12, 13, 12, 6, 9, 11, 10, 5, 8, 7, 7, 7, 10};
static int squeal_sample(const Vehicle *v) {
    const OCar *c = &v->oc;
    int t = c->s ? OS_I(c->s, 0x1c0) : 0;
    int tyre = t == 1 ? 2 : t == 2 ? 1 : 0;
    int slot;
    switch (g_surf_patch[c->surface_464 & 15]) {
    case 5: case 8: case 9: case 13: slot = tyre == 1 ? 0x2e : tyre == 2 ? 0x2f : 0x2a; break;
    case 6: slot = 0x2d; break;
    case 7: slot = 0x29; break;
    case 10: case 11: slot = 0x2b; break;
    default: slot = 0x2c; break;
    }
    return slot - 0x28;
}

/* surface rumble of the player's car (CarSound_Update 0x4aa050, effect 0x18, slot 0x11 + surface class): speed
   term |v_fwd| x (1 on the road, 3 elsewhere), halved outside the bumper/driver views; heard from 15 on;
   level = max(1024, (rpm term + 40) x 8) x excess >> 7 (at most 122), rpm term = rpm x 127 / (redline + 2000 - 500
   when airborne), 0..150; voice controller min(127, speed/2 + 64) -> pitch (control - 64) x range x 100 / 64 cents.
   Sfx_Play scales the level by 127 x 127 x 0x55 >> 21 (0.65). */
static float rumble_level(const Vehicle *v, int inside, int *idx, float *pitch) {
    const OCar *c = &v->oc;
    int cls = c->surface_464 & 15;
    *idx = cls;
    *pitch = 1.0f;
    int speed = (int)fabsf(v->speed * (cls == 1 ? 1.0f : 3.0f));
    int half = speed >> 1;
    int used = inside ? speed : half;
    float red = (c->s ? OS_F(c->s, 0x94) : 7000.0f) + 2000.0f - (c->wheels_off_418 > 5 ? 500.0f : 0.0f);
    int p = (int)(c->rpm_db4 * 127.0f / red);
    if (p < 0) p = 0;
    if (p > 150) p = 150;
    int reach = (p + 40) * 8;
    if (reach < 1024) reach = 1024;
    int excess = used - 15 > 0 ? used - 15 : 0;
    int vol = (reach * excess) >> 7;
    if (vol > 122) vol = 122;
    int ctl = half + 64 > 127 ? 127 : half + 64;
    *pitch = powf(2.0f, (float)((ctl - 64) * audio_fx_range(1, cls) * 100 / 64) * (1.0f / 1200.0f));
    return (float)vol / 127.0f * 0.65f;
}

/* the view matrix for points given relative to org (SceneIn.org): V (p - org) + V org */
static void view_rebased(float *dst, const float *v, const float *org) {
    for (int k = 0; k < 16; k++) dst[k] = v[k];
    for (int i = 0; i < 3; i++) dst[12 + i] = v[12 + i] + v[i] * org[0] + v[4 + i] * org[1] + v[8 + i] * org[2];
}

static float cam_lag(float tau, float dt) { return dt <= 0 ? 0 : tau <= 0 ? 1 : 1.0f - expf(-dt / tau); }
static float wrap_pi(float a) {
    while (a > 3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

/* keep the eye out of walls and hills: towards the pivot in front of the first wall, then above the ground.
   The pulled-in share follows the wall test with a lag (in 40 ms, out 0.5 s): rock faces that come and go along
   the road made the camera jump by metres from one frame to the next. */
static void cam_clear(const float *piv, float *eye, float dt) {
    float t = road_ray(&g_road, piv, eye), f = 1.0f;
    float len = sqrtf((eye[0] - piv[0]) * (eye[0] - piv[0]) + (eye[2] - piv[2]) * (eye[2] - piv[2]));
    if (t < 1.0f) {
        f = len > 0.5f ? t - 0.5f / len : 0;
        if (f < 0.1f) f = 0.1f;
    }
    if (!(g_cs.clr > 0) || dt <= 0) g_cs.clr = f;
    else g_cs.clr += (f - g_cs.clr) * cam_lag(f < g_cs.clr ? 0.04f : 0.5f, dt);
    if (g_cs.clr < 1.0f) for (int a = 0; a < 3; a++) eye[a] = piv[a] + (eye[a] - piv[a]) * g_cs.clr;
    float gh, gn[3];
    if (road_ground(&g_road, eye[0], eye[1] + 0.5f, eye[2], &gh, gn, NULL) && eye[1] < gh + 0.6f) eye[1] = gh + 0.6f;
}

static void camera(int i, int mode, float dt, float *eye, float *at, float *up) {
    const Vehicle *v = &g_veh[i];
    if (mode < 0 || mode >= CAM_NMODES) mode = 2;
    const float *R0 = v->rax[0], *U = v->rax[1], *F = v->rax[2];
    float R[3] = {-R0[0], -R0[1], -R0[2]};   /* model x points to the car's left */
    float hy = v->p ? v->p->half[1] : 0.6f, hz = v->p ? v->p->half[2] : 2.1f;
    float c[3];   /* box centre */
    for (int a = 0; a < 3; a++) c[a] = v->rpos[a] + hy * U[a];
    up[0] = 0; up[1] = 1; up[2] = 0;
    if (!g_cam_valid) { g_cs.valid = 0; g_cam_valid = 1; }

    if (mode <= 1) {   /* BumperCam / BumperCam2 (driver's eye): rigid */
        const float *o = mode == 1 ? g_dcam[i] : CAM_OFS[0];
        float pr = mode == 1 ? g_dcam[i][3] * 3.14159265f / 180.0f : 0, cp = cosf(pr), sp = sinf(pr);
        for (int a = 0; a < 3; a++) {
            eye[a] = c[a] + o[0] * R[a] + o[1] * U[a] + o[2] * F[a];
            float f = F[a] * cp - U[a] * sp;   /* drivercamrot x: nose down by the angle */
            at[a] = eye[a] + f * 20.0f;
            up[a] = U[a] * cp + F[a] * sp;
        }
        g_cs.valid = 0;   /* a later chase view starts settled */
        return;
    }

    /* car heading / pitch from the drawn forward axis */
    float fh = sqrtf(F[0] * F[0] + F[2] * F[2]);
    float tyaw = atan2f(F[0], F[2]), tpitch = atan2f(F[1], fh > 1e-4f ? fh : 1e-4f);
    if (!g_cs.valid || g_cs.mode != mode || g_cs.car != i) {
        g_cs.valid = 1; g_cs.mode = mode; g_cs.car = i;
        g_cs.yaw = tyaw; g_cs.pitch = tpitch; g_cs.py = c[1]; g_cs.clr = 0;
    }
    /* lags: TailCam0 tight, TailCam1/2 looser; heli slower; shotgun views tight */
    static const float tau_yaw[CAM_NMODES] = {0, 0, 0.10f, 0.16f, 0.24f, 0.16f, 0.20f, 0.28f, 0.08f, 0.08f};
    float ky = cam_lag(tau_yaw[mode], dt), kp = cam_lag(0.30f, dt);
    g_cs.yaw = wrap_pi(g_cs.yaw + wrap_pi(tyaw - g_cs.yaw) * ky);
    g_cs.pitch += (tpitch - g_cs.pitch) * kp;
    /* the eye rides on the car's position; only its offset follows with a lag, as the original's (0x461e80 lags
       the offset car -> eye). A lagged absolute height (as here until 2026-12-12) trailed by vertical speed x lag:
       0.5 m higher above the road downhill than uphill (user: camera hangs high downhill, alps camlog) */

    float sy = sinf(g_cs.yaw), cy = cosf(g_cs.yaw), cpch = cosf(g_cs.pitch), spch = sinf(g_cs.pitch);
    float fw[3] = {sy * cpch, spch, cy * cpch};     /* followed forward */
    float rt[3] = {cy, 0, -sy};                      /* followed right (horizontal) */
    float piv[3] = {c[0], c[1], c[2]};
    const float *o = CAM_OFS[mode];
    float back = o[2], height = o[1], side = o[0];
    if (mode >= 2 && mode <= 4) back -= hz;          /* tail views: the table offset counts from the rear */
    if (mode >= 5 && mode <= 7) {                    /* heli: pulled back up to 2 m with speed */
        float pull = fabsf(v->speed) * 0.05f;
        back -= pull < 2.0f ? pull : 2.0f;
    }
    for (int a = 0; a < 3; a++) eye[a] = piv[a] + fw[a] * back + rt[a] * side;
    eye[1] += height;
    float lift = mode == 9 ? 0.3f : mode >= 5 && mode <= 7 ? 1.6f : 1.3f;
    float tgt[3] = {piv[0], piv[1] + lift, piv[2]};
    float pv[3] = {piv[0], piv[1] + 0.6f, piv[2]};
    cam_clear(pv, eye, dt);
    for (int a = 0; a < 3; a++) at[a] = tgt[a];
}

/* One race session. Returns 0 = back to menu, 1 = quit. Autotest: script runs and returns 1. */
static FILE *g_felog;          /* front-end autotest log (results.txt) */
/* track records (0x4fb100 / 0x4fafc0): not in Evolution or Factory Driver; circuits enter the best lap,
   point-to-point tracks the race time */
static void submit_record(const Setup *su) {
    if (g_rs.recorded || su->cat[0] < 0 || su->testdrive || g_race.mode == MODE_EVOLUTION || g_race.mode == MODE_FACTORY)
        return;
    g_rs.recorded = 1;
    float t = fg_trk_circuit(su->fe_track) ? g_rs.best[0] : g_rs.finish[0];
    const uint8_t *cr = fg_car(su->cat[0]);
    record_submit(su->fe_track, su->direction, (int)(t * 64.0f), career_player_name(), cr ? (const char *)cr + 0x34 : "");   /* short model name */
}

/* replays (replay.c): the header saved in front of the samples, enough to load the race again for viewing */
typedef struct {
    Setup su;                         /* parts pointers cleared */
    int mode, ncars;                  /* g_race.mode, racers + traffic */
    char track[32];
    char name[MAX_CARS][24], car[MAX_CARS][40];
    float len;
} RpHeader;

static RpHeader g_rph;   /* the loaded replay's header (load replay screen) */
static int g_rp_only;     /* run_race shows the loaded replay only */

static void replay_enter(void) {
    g_rs.ui = RUI_REPLAY;
    g_rs.rp_t = 0;
    g_rs.rp_len = replay_length();
    g_rs.rp_watch = 0;
    g_rs.rp_cam = 0;
    g_rs.rp_pause = 0;
    g_rs.rp_speed = 2;
    g_rs.rp_msg = NULL;
    tvcam_reset();
    g_cam_valid = 0;
}

static const char *replay_store(const Setup *su) {
    static char msg[64];
    static RpHeader h;
    char dir[320], p[352];
    memset(&h, 0, sizeof(h));
    h.su = *su;
    memset(h.su.parts, 0, sizeof(h.su.parts));
    h.mode = g_race.mode;
    h.ncars = replay_ncars();
    snprintf(h.track, sizeof(h.track), "%s", g_tracks[su->track]);
    for (int i = 0; i < g_rs.ncars && i < MAX_CARS; i++) {
        snprintf(h.name[i], sizeof(h.name[i]), "%s", g_rs.name[i] ? g_rs.name[i] : "");
        snprintf(h.car[i], sizeof(h.car[i]), "%s", g_rs.car[i] ? g_rs.car[i] : "");
    }
    h.len = replay_length();
    snprintf(dir, sizeof(dir), "%ssave", g_base);
    sceIoMkdir(dir, 0777);
    snprintf(dir, sizeof(dir), "%ssave/replay", g_base);
    sceIoMkdir(dir, 0777);
    for (int k = 1; k < 100; k++) {
        snprintf(p, sizeof(p), "%s/replay%02d.rpl", dir, k);
        FILE *f = fopen(p, "rb");
        if (f) { fclose(f); continue; }
        ReplayInfo info;
        memset(&info, 0, sizeof(info));
        snprintf(info.track, sizeof(info.track), "%s", su->fe_track >= 0 ? fe_str(fg_trk_title(su->fe_track)) : h.track);
        snprintf(info.desc, sizeof(info.desc), "%s", h.car[0]);
        info.len = h.len;
        int e = replay_save(p, &info, &h, sizeof(h));
        if (e) snprintf(msg, sizeof(msg), "Replay could not be saved (%d).", e);
        else snprintf(msg, sizeof(msg), "Saved as replay%02d.", k);
        return msg;
    }
    return "No free replay slot (99 replays).";
}

static int g_fe_force;         /* autotest feforce */
static int g_fe_idle;          /* autotest idle: the player does not drive */
static FILE *g_camlog;         /* autotest camlog: per frame pose + camera of the player */
static int g_fe_replay;        /* autotest fereplay */
static int g_fe_auto_frames;   /* > 0: a front-end autotest race, ends after that many frames */
/* knockout series: drivers stay with their participant; the last of the race is out */
static void ko_after_race(const Setup *su) {
    for (int i = 0; i < g_nrc; i++) {
        int p = su->part[i];
        g_ko.driver[p] = g_veh[i].driver;
        g_ko.name_sid[p] = g_veh[i].name_sid;
    }
    if (g_rs.finish[0] <= 0) {   /* left the race: the series ends */
        g_ko.active = 0;
        if (!strcmp(fe_screen(), "knockoutraceinfo")) fe_back(1);
        return;
    }
    int last = 0, lp = 0;
    for (int i = 0; i < g_nrc; i++) {
        int pos = race_position_of(&g_rs, g_veh, i);
        g_ko.last_place[su->part[i]] = pos;
        if (pos > lp) { lp = pos; last = i; }
    }
    g_ko.round++;
    g_ko.out[su->part[last]] = g_ko.round;
    int in = 0;
    for (int p = 0; p < g_ko.n; p++) if (!g_ko.out[p]) in++;
    if (su->part[last] == 0 || in <= 1) {
        g_ko.active = 0;
        if (!strcmp(fe_screen(), "knockoutraceinfo")) fe_back(1);
        fe_message(su->part[last] == 0 ? "You have been knocked out." : "CONGRATULATIONS - you won the knockout!");
        return;
    }
    if (strcmp(fe_screen(), "knockoutraceinfo")) fe_goto("knockoutraceinfo");
}

/* names in the race summary: the player, the AI drivers (nfs5.per), the catalogue car names */
static void race_names(const Setup *su) {
    for (int i = 0; i < g_nrc; i++) {
        g_rs.name[i] = i == 0 ? career_player_name() : g_veh[i].name_sid ? fe_str(g_veh[i].name_sid) : "AI";
        g_rs.car[i] = su->cat[0] >= 0 && su->cat[i] >= 0 ? fg_car_name(su->cat[i]) : g_cars[su->car];
    }
}

static int run_race(Setup *su, const AutoCfg *at, FILE *res) {
    static SceneIn in_buf[2];
    SceneStats st[2];
    int use_me = su->me && me_active();
    memset(st, 0, sizeof(st));
    int frame = 0, prev_fb = -1;
    uint64_t t_prev = now_us(), t_submit = 0, t_fps = t_prev;
    float fps_show = 0, ms_show = 0, cpu_show = 0, ge_show = 0, sim_show = 0;
    int fps_frames = 0;
    double cpu_acc = 0, ge_acc = 0, sim_acc = 0;
    unsigned int old = 0;
    float avg_frame_ms = 16.0f;
    float phys_acc = 0, race_time = 0, rec_t = 0;   /* rec_t: replay clock (runs with the simulation) */
    int rp_watch = -1;
    /* autotest script */
    int script = at->mode ? 1 : 0, step = 0, step_frames = 0;
    Bench bench;
    bench_reset(&bench);
    static const int seg_cars[] = {8, 0, 8, 8, 1}, seg_view[] = {1, 1, 2, 0, 1};
    int nseg = at->mode == 2 ? 5 : 0;
    if (at->mode == 2 && at->all_tracks) nseg = 1;
    uint64_t seg_t0 = now_us();
    int ncars_active = g_nrc;
    float ge_ms = 0;
    int frozen = 0;   /* screenshots: no simulation, cars stay where they were placed */
    if (!script) g_autopilot = 0;
    int session = !script;   /* a race with countdown, laps, finish and menus */
    if (session) {
        g_intro_t = !g_rp_only && g_intro_n > 1 && !(g_ms.active && g_ms.start >= 0) ? 0.0f : -1.0f;
        race_begin(&g_rs, g_nrc, su->laps, g_road.loop);
        g_rs.ko_laps = su->ko_laps;
        g_rs.title_sid = su->title_sid;
        g_rs.scenario = g_ms.active && g_ms.start >= 0;
        race_names(su);
        if (g_rp_only) {   /* a saved replay: straight into the viewer; leaving it ends the session */
            for (int i = 0; i < g_nrc; i++) { g_rs.name[i] = g_rph.name[i]; g_rs.car[i] = g_rph.car[i]; }
            replay_enter();
            g_rs.rp_only = 1;
        } else replay_begin(g_nrc + g_ntr);
        if (g_felog && g_ms.active) {
            fprintf(g_felog, "mission inst=%d trig=%d start=%d groups=%d pos=%.1f %.1f %.1f%c", g_ms.ninst, g_ms.ntrig,
                    g_ms.start, g_track.ngroups, g_veh[0].oc.pos[0], g_veh[0].oc.pos[1], g_veh[0].oc.pos[2], 10);
            fflush(g_felog);
        }
    }
    if (!at->mode || at->music) music_play("list");   /* the CD player playlist (race start 0x4155f4) */
    else music_play("");
    MusicStats ms_dummy;
    music_stats(&ms_dummy, 1);

    for (;;) {
        SceCtrlData pad;
        sceCtrlPeekBufferPositive(&pad, 1);
        unsigned int pressed = pad.Buttons & ~old;
        old = pad.Buttons;
        if (g_fe_auto_frames > 0) {   /* front-end autotest: drive by autopilot, then a screenshot */
            g_autopilot = !g_fe_idle && !g_smack_hold;
            if (g_felog && g_ms.active && g_fe_auto_frames % 300 == 0)
                fprintf(g_felog, "mission seq=%d done=%d cones=%d pos=%.1f %.1f %.1f F=%.2f %.2f v=%.1f s35c=%.1f st=%.2f%c", g_ms.seq[0],
                        g_ms.done[0], g_ms.cones, g_veh[0].oc.pos[0], g_veh[0].oc.pos[1], g_veh[0].oc.pos[2], g_veh[0].oc.ax[2][0],
                        g_veh[0].oc.ax[2][2], g_veh[0].speed, g_veh[0].oc.speed_35c, g_veh[0].steer_in, 10);
            if (g_felog && g_fe_auto_frames % 300 == 0) {
                fprintf(g_felog, "race frames_left=%d state=%d ui=%d clock=%.1f lap=%d/%d pos=%d fin=%d best=%.2f skid=%d/%d maxsk=%.2f surf=%d rumble=%.2f/%.2f sqidx=%d resets=%d objs=%d near=%d objhits=%d smash=%d smk=%d smkhits=%d objg=%d/%d debris=%d anims=%d/%d list=%d%c", g_fe_auto_frames,
                        g_rs.state, g_rs.ui, g_rs.clock, g_rs.lap[0], g_rs.nlaps, race_position_of(&g_rs, g_veh, 0), g_rs.nfin,
                        g_rs.best[0], g_skid_blk, g_skid_seg, g_skid_max, g_veh[0].oc.surface_464, g_dbg_rumble, g_dbg_rumble_max,
                        squeal_sample(&g_veh[0]), g_resets, g_oworld.nobj, g_oobj_near, g_oobj_hits, g_osmash, g_oworld.nsmk, g_osmack_hits,
                        g_objects_matched, g_objects_flagged, g_debris_sets, g_anims, g_anim_verts, g_list_max, 10);
                g_dbg_rumble_max = 0;
                fflush(g_felog);
            }
            {   /* one shot on the grid during the countdown (the cars must be visible) */
                static int cd_shot;
                if (g_rs.state == RS_COUNTDOWN && g_rs.t > 1.5f && !cd_shot && prev_fb >= 0) { save_bmp("shot_fe_countdown.bmp", prev_fb); cd_shot = 1; }
            }
            if (g_fe_auto_frames % 900 == 0 && prev_fb >= 0) {
                char nm[32]; snprintf(nm, sizeof(nm), "shot_fe_race%03d.bmp", g_fe_auto_frames / 900); save_bmp(nm, prev_fb);
            }
            if (g_fe_replay == 1 && g_rs.ui == RUI_SUMMARY && g_rs.t > 4.0f) {   /* test: view and save the replay */
                save_bmp("shot_fe_summary.bmp", prev_fb);
                replay_enter();
                g_fe_replay = 2;
                g_fe_auto_frames = 1200;
                if (g_felog) { fprintf(g_felog, "replay len=%.1f cars=%d%c", g_rs.rp_len, replay_ncars(), 10); fflush(g_felog); }
            }
            if (g_fe_replay == 2 && g_rs.ui == RUI_REPLAY) {
                int k = 1200 - g_fe_auto_frames;
                if (k == 1) g_rs.rp_speed = 3;                     /* x2: the whole race */
                if (k == 900) g_rs.rp_watch = g_nrc > 1 ? 1 : 0;   /* observe another car */
                if (k == 1000) g_rs.rp_cam = 1;                    /* chase camera */
                if (k % 100 == 50 && prev_fb >= 0) {
                    char nm[32]; snprintf(nm, sizeof(nm), "shot_fe_replay%02d.bmp", k / 100); save_bmp(nm, prev_fb);
                    int moved = 0;
                    for (int q = 0; q < g_oworld.nsmk; q++) {
                        const OSmack *o = &g_oworld.smk[q];
                        float dx = o->car.pos[0] - o->pos0[0], dz = o->car.pos[2] - o->pos0[2];
                        moved += dx * dx + dz * dz > 0.25f;
                    }
                    if (g_felog) { fprintf(g_felog, "replay t=%.1f watch=%d cam=%d objev=%d objmoved=%d%c", g_rs.rp_t, g_rs.rp_watch, g_rs.rp_cam, replay_world_events(), moved, 10); fflush(g_felog); }
                }
                if (k == 1100) {
                    g_rs.ui = RUI_SUMMARY;
                    const char *m = replay_store(su);
                    if (g_felog) { fprintf(g_felog, "replay save: %s%c", m, 10); fflush(g_felog); }
                    g_fe_replay = 3;
                }
            }
            if (g_rs.ui == RUI_SUMMARY && g_rs.t > 6.0f && g_fe_replay != 1) { save_bmp("shot_fe_summary.bmp", prev_fb); break; }
            if (--g_fe_auto_frames == 0) {
                save_bmp("shot_fe_race.bmp", prev_fb);
                if (g_fe_force && g_rs.finish[0] <= 0) {   /* test hook: everyone finishes in the current order */
                    int pos[MAX_CARS];
                    for (int i = 0; i < g_rs.ncars; i++) pos[i] = race_position_of(&g_rs, g_veh, i);
                    for (int p = 1; p <= g_rs.ncars; p++)
                        for (int i = 0; i < g_rs.ncars; i++)
                            if (pos[i] == p && g_rs.finish[i] <= 0 && !g_rs.out[i]) {
                                g_rs.finish[i] = g_rs.clock + p * 0.1f;
                                g_rs.fin_order[g_rs.nfin++] = i;
                            }
                    if (g_felog) { fprintf(g_felog, "forced finish, player place %d%c", pos[0], 10); fflush(g_felog); }
                    submit_record(su);
                    if (g_fe_replay == 1) {   /* on to the summary and the replay */
                        g_rs.state = RS_DONE;
                        g_rs.t = 3.0f;
                        g_fe_auto_frames = 1200;
                        continue;
                    }
                }
                break;
            }
        }
        int ract = session ? race_input(&g_rs, pressed) : RACT_NONE;
        if (ract == RACT_QUIT) break;
        if (ract == RACT_RESTART) {
            race_restart(su);
            race_names(su);
            replay_begin(g_nrc + g_ntr);
            rec_t = 0;
            g_autopilot = 0;
            continue;
        }
        if (ract == RACT_REPLAY) replay_enter();
        if (ract == RACT_SAVEREPLAY) g_rs.rp_msg = replay_store(su);
        if (session && g_rs.ui != RUI_NONE) pressed = 0;   /* menus take the buttons */
        {   /* autotest `offroad N`: N s into the race the player is put 40 m beside the centre line (reset watch test) */
            static int done;
            if (frame < 2) done = 0;
            if (g_at_offroad > 0 && !done && session && g_rs.clock > g_at_offroad) {
                done = 1;
                vehicle_place(&g_veh[0], &g_track, &g_road, g_veh[0].path_idx, 40.0f);
                if (g_felog) fprintf(g_felog, "offroad placed lat=%.1f surf=%d\n", g_veh[0].lat, g_veh[0].oc.surface_464);
            }
        }
        {   /* autotest `smacktest N`: N s into the race the player is put 12 m before the nearest smackable, heading at
               it at 18 m/s; 0.5 / 2.5 s later the object's state is logged and a picture saved (objects.c test) */
            static int st, k;
            static float t0, fdir[2];
            if (frame < 2) st = 0;
            int boxes = g_at_smackbox != 0;
            if (g_at_smack > 0 && session && (boxes ? g_oworld.nobj : g_oworld.nsmk)) {
                OCar *c = &g_veh[0].oc;
                if (st == 0 && g_rs.clock > g_at_smack) {
                    float bd = 1e30f, tp[3] = {0, 0, 0}, hy = 0;
                    k = -1;
                    for (int i = 0; i < (boxes ? g_oworld.nobj : g_oworld.nsmk); i++) {
                        float p[3];
                        if (boxes) {
                            const OObj *o = &g_oworld.obj[i];
                            if (!(o->flags & 2)) continue;
                            for (int a = 0; a < 3; a++) p[a] = (o->bmin[a] + o->bmax[a]) * 0.5f;
                        } else memcpy(p, g_oworld.smk[i].pos0, sizeof(p));
                        float d = (p[0] - c->pos[0]) * (p[0] - c->pos[0]) + (p[2] - c->pos[2]) * (p[2] - c->pos[2]);
                        if (d < bd) {
                            bd = d; k = i; memcpy(tp, p, sizeof(p));
                            hy = boxes ? (g_oworld.obj[i].bmax[1] - g_oworld.obj[i].bmin[1]) * 0.5f : g_oworld.smk[i].half0[1];
                        }
                    }
                    if (k < 0) { st = 3; goto smack_done; }
                    float f[3] = {tp[0] - c->pos[0], 0, tp[2] - c->pos[2]}, l = sqrtf(f[0] * f[0] + f[2] * f[2]);
                    if (l < 1e-3f) { f[0] = 0; f[2] = 1; l = 1; }
                    f[0] /= l; f[2] /= l;
                    float p[3] = {tp[0] - f[0] * 12.0f, tp[1] - hy, tp[2] - f[2] * 12.0f};
                    vehicle_place_at(&g_veh[0], &g_track, p, f);
                    fdir[0] = f[0]; fdir[1] = f[2];
                    g_smack_hold = 1;
                    g_free_roam = 1;   /* the target may be far from the centre line */
                    t0 = g_rs.clock;
                    st = 1;
                    if (g_felog) fprintf(g_felog, "smacktest placed %s=%d dist=%.1f\n", boxes ? "box" : "obj", k, l);
                }
                int hit = boxes ? (g_oworld.obj[k].flags & 0x80) != 0 : g_oworld.smk[k].car.ground_on_7c;
                if (boxes && st >= 1) {   /* boxes: log the smash and save pictures during the piece animation */
                    if (st == 1 && g_felog && ((int)((g_rs.clock - t0) * 60) % 6) == 0) {
                        const OObj *o = &g_oworld.obj[k];
                        fprintf(g_felog, "boxtrace t=%.2f car=%.1f %.1f %.1f v=%.1f %.1f box=%.1f %.1f %.1f..%.1f\n", g_rs.clock - t0,
                                c->pos[0], c->pos[1], c->pos[2], c->vel[0], c->vel[2], (o->bmin[0] + o->bmax[0]) * 0.5f,
                                (o->bmin[2] + o->bmax[2]) * 0.5f, o->bmin[1], o->bmax[1]);
                    }
                    if (st == 1 && g_rs.clock > t0 + 1.6f) {
                        if (g_felog) fprintf(g_felog, "smacktest box smashed=%d debris=%d\n", hit, g_debris_sets);
                        if (prev_fb >= 0) save_bmp("shot_fe_smack1.bmp", prev_fb);
                        st = 3; g_smack_hold = 0;
                    } else if (st == 1 && hit) {   /* pictures 0.1 / 0.3 / 0.5 s after the smash */
                        static float th = -1;
                        static int shot;
                        if (th < 0 || th > g_rs.clock + 5) { th = g_rs.clock; shot = 0; }
                        if (shot < 3 && g_rs.clock > th + 0.1f + 0.2f * shot && prev_fb >= 0) {
                            char nm[40];
                            snprintf(nm, sizeof(nm), "shot_fe_smack0%c.bmp", 'a' + shot);
                            save_bmp(nm, prev_fb);
                            shot++;
                        }
                    }
                    if (st == 1 && g_rs.clock < t0 + 1.2f && !hit) {   /* aim at the box every frame */
                        const OObj *o = &g_oworld.obj[k];
                        float ax = (o->bmin[0] + o->bmax[0]) * 0.5f - c->pos[0], az = (o->bmin[2] + o->bmax[2]) * 0.5f - c->pos[2];
                        float al = sqrtf(ax * ax + az * az);
                        if (al > 0.1f) { fdir[0] = ax / al; fdir[1] = az / al; }
                        c->vel[0] = fdir[0] * 18.0f; c->vel[2] = fdir[1] * 18.0f;
                    }
                    else if (st == 1) { c->vel[0] *= 0.5f; c->vel[2] *= 0.5f; }
                    goto smack_done;
                }
                if (st == 1 && g_rs.clock < t0 + 0.8f && !hit) {   /* the place's brake hold */
                    c->vel[0] = fdir[0] * 18.0f; c->vel[2] = fdir[1] * 18.0f;
                } else if (st >= 1 && st < 3) {   /* after the hit: stop, so the camera sees the object fly */
                    c->vel[0] *= 0.5f; c->vel[2] *= 0.5f;
                }
                if (st == 1 && g_felog && ((int)((g_rs.clock - t0) * 60) % 6) == 0) {
                    const OSmack *o = &g_oworld.smk[k];
                    fprintf(g_felog, "smacktrace t=%.2f car=%.1f %.1f %.1f v=%.1f %.1f obj=%.1f %.1f asleep=%d\n", g_rs.clock - t0, c->pos[0], c->pos[1],
                            c->pos[2], c->vel[0], c->vel[2], o->car.pos[0], o->car.pos[2], o->car.frozen_7d);
                }
                if ((st == 1 && g_rs.clock > t0 + 1.0f) || (st == 2 && g_rs.clock > t0 + 2.5f)) {
                    const OSmack *o = &g_oworld.smk[k];
                    float dx = o->car.pos[0] - o->pos0[0], dz = o->car.pos[2] - o->pos0[2];
                    if (g_felog) fprintf(g_felog, "smacktest t=%.1f moved=%.2f up=%.2f hit=%d asleep=%d hits=%d car_v=%.1f car=%.1f %.1f %.1f obj=%.1f %.1f %.1f\n", g_rs.clock - t0,
                                         sqrtf(dx * dx + dz * dz), o->car.ax[1][1], o->car.ground_on_7c, o->car.frozen_7d, g_osmack_hits,
                                         sqrtf(c->vel[0] * c->vel[0] + c->vel[2] * c->vel[2]), c->pos[0], c->pos[1], c->pos[2],
                                         o->car.pos[0], o->car.pos[1], o->car.pos[2]);
                    if (prev_fb >= 0) save_bmp(st == 1 ? "shot_fe_smack0.bmp" : "shot_fe_smack1.bmp", prev_fb);
                    if (++st == 3) g_smack_hold = 0;
                }
            }
        smack_done:;
        }
        if (!script) {
            if (!session && (pressed & PSP_CTRL_START)) break;
#ifndef NFS5_RELEASE
            if (pressed & PSP_CTRL_LEFT) g_autopilot ^= 1;
            if (pressed & PSP_CTRL_UP) user_shot(prev_fb);   /* was a debug view distance cycle (now in the options) */
            if (pressed & PSP_CTRL_RIGHT) vehicle_place(&g_veh[0], &g_track, &g_road, g_veh[0].path_idx, 0);
            /* L/R: gear down/up with the manual gearbox; with the debug HUD: frame rate mode / ME on-off */
            if (g_hud == 2 && (pressed & PSP_CTRL_LTRIGGER)) g_vsync_mode = (g_vsync_mode + 1) % 4;
#endif
            if (g_hud != 2 && su->manual && (pressed & PSP_CTRL_LTRIGGER)) g_veh[0].shift_req = -1;
            if (g_hud != 2 && su->manual && (pressed & PSP_CTRL_RTRIGGER)) g_veh[0].shift_req = 1;
#ifndef NFS5_RELEASE
            if (pressed & PSP_CTRL_SELECT) g_hud = (g_hud + 1) % 3;
#endif
            if (pressed & PSP_CTRL_TRIANGLE) { g_cam_slot = (g_cam_slot + 1) & 3; g_cam_valid = 0; }
#ifndef NFS5_RELEASE
            if (g_hud == 2 && (pressed & PSP_CTRL_RTRIGGER) && me_active()) {
                sceGuSync(0, 0);
                sceKernelDcacheWritebackInvalidateAll();
                use_me ^= 1;
            }
#endif
        }
        uint64_t t_now = now_us();
        float dt = (t_now - t_prev) * 1e-6f;
        t_prev = t_now;
        {   /* With VSync every frame advances the world by the lock interval (the time it will be on screen), not by
               the interval measured between the last presents: those are two frames old, and when the GE load makes
               the intervals alternate (1, 2, 1 vblanks) the measured value moved each shown frame by the wrong amount
               (strong judder on the PSP, PPSSPP does not show it). Missed vblanks are caught up one per frame. */
            static unsigned int vc0;
            static int sim_vb, sync_ok;
            if (g_vsync_mode != 3) {
                int real = (int)(g_last_vc - vc0);
                int debt = real - sim_vb;
                if (!sync_ok || debt > 30 || debt < -30) { vc0 = g_last_vc; sim_vb = 0; debt = 0; sync_ok = 1; }
                int n = g_interval;
                if (debt > g_interval) n++;
                sim_vb += n;
                dt = n * (1.0f / 59.94f);
            } else sync_ok = 0;
        }
        if (dt > 0.1f) dt = 0.1f;

        /* ---- autotest control ---- */
        if (script) {
            if (at->mode == 1 || (at->mode == 2 && step == 0)) {
                /* screenshots: two spots, clip on/off at the first; cars placed on a grid ahead of the camera */
                static const float spots[] = {0.03f, 0.5f};
                int spot = step / 2;
                if (at->mode == 2) spot = 0;
                g_autopilot = 0;
                if (step_frames == 0) {
                    int sl = 20 + (int)(spots[spot] * (g_track.npath - 60)) + 4;
                    if (g_at_slice >= 0) sl = g_at_slice + spot * 8;
                    if (g_at_sweep > 0 && at->mode == 1) sl = (g_at_slice >= 0 ? g_at_slice : 10) + step * g_at_sweep;
                    if (g_at_view >= 0 && g_at_view < 4) g_view = g_at_view;
                    if (g_oai_reverse) sl = g_track.npath - 1 - sl;   /* backward races: the same distance from their start */
                    place_grid(sl, g_nrc);
                }
                frozen = 1;
                g_clip = (step & 1) && !(g_at_sweep > 0 && at->mode == 1) ? 0 : 1;
            } else {
                int seg = step - 1;
                g_autopilot = 1;
                g_clip = g_at_clip;
                frozen = 0;
                if (!at->all_tracks) { ncars_active = seg_cars[seg] < g_nrc ? seg_cars[seg] : g_nrc; g_view = seg_view[seg]; }
                if (g_at_view >= 0 && g_at_view < 4) g_view = g_at_view;
            }
        } else {
            ncars_active = g_nrc;
        }
        if (g_ntr) ncars_active = g_nrc + g_ntr;   /* with traffic everything runs (segments vary the view only) */
        int nsim = ncars_active > 0 ? ncars_active : 1;

        /* ---- game: AI / player input, fixed-step physics ---- */
        int dmg_frame = 0;
        float dmg_ms = 0;
        float impact[MAX_CARS] = {0};   /* strongest hit of this frame per car (m/s) -> crash sound */
        uint64_t t_sim0 = now_us();
        if (g_prof_reset) { memset(g_prof, 0, sizeof(g_prof)); g_prof_n = 0; g_prof_reset = 0; }
        int hold = session && race_frozen(&g_rs);   /* countdown, pause */
        if (session && g_rs.state == RS_DONE) g_autopilot = 1;   /* finished: the AI brings the car to a stop */
        if (!frozen && hold && g_rs.state == RS_COUNTDOWN) {   /* the player revs the engine on the grid */
            player_input(&pad, &g_veh[0]);
            g_veh[0].steer_in = 0;
            phys_acc += dt;
            while (phys_acc >= 1.0f / 32) {
                ocar_countdown_rev(&g_veh[0].oc, g_veh[0].throttle);
                phys_acc -= 1.0f / 32;
            }
            g_veh[0].rpm = g_veh[0].oc.rpm_db4;
        }
        if (!frozen && !hold) {
            g_veh[0].manual = su->manual && !g_autopilot;
            g_veh[0].abs = su->abs;
            g_veh[0].tcs = su->traction;
            g_air_car = &g_veh[0];
            for (int i = 0; i < nsim; i++) {
                memcpy(g_veh[i].dmg, g_dmg[i].zone, sizeof(g_veh[i].dmg));
                g_veh[i].ai = i != 0 || g_autopilot;
            }
            float mtgt[3];
            int mdrive = g_autopilot && g_ms.active && !(session && g_rs.state == RS_DONE) && mission_target(&g_ms, 0, mtgt);
            if (mdrive) {   /* test autopilot on a scenario course: steer at the next trigger, about 50 km/h */
                Vehicle *pv = &g_veh[0];
                const OCar *c = &pv->oc;
                float d[3] = {mtgt[0] - c->pos[0], 0, mtgt[2] - c->pos[2]};
                float lx = d[0] * c->ax[0][0] + d[2] * c->ax[0][2], lz = d[0] * c->ax[2][0] + d[2] * c->ax[2][2];
                float a = atan2f(lx, lz), s = -a * 2.0f;
                pv->ai = 0;
                pv->steer_in = s > 1 ? 1 : s < -1 ? -1 : s;
                float sp = fabsf(pv->speed);
                pv->throttle = sp < 14.0f ? 0.7f : 0;
                pv->brake = sp > 17.0f ? 0.5f : 0;
                pv->handbrake = 0;
            }
            for (int i = 0; i < nsim; i++) {
                if (i == 0 && !g_autopilot) player_input(&pad, &g_veh[0]);
                else if (i == 0 && mdrive) continue;
                else if (i >= g_nrc) traffic_drive(&g_ai[i], g_veh, i, nsim, &g_track, &g_road, dt);
                /* racers: the original AI plans inside the physics step (vehicles_step -> oai_plan) */
            }
            phys_acc += dt;
            int steps = 0;
            uint64_t t_p0 = now_us();
            while (phys_acc >= 1.0f / PHYS_HZ && steps < 12) {
                vehicles_step(g_veh, nsim, &g_track, &g_road, 1.0f / PHYS_HZ);
                phys_acc -= 1.0f / PHYS_HZ;
                steps++;
            }
            if (steps == 12) phys_acc = 0;
            uint64_t t_p1 = now_us();
            if (steps) objects_update(&g_track, &g_oworld, (float)steps / PHYS_HZ);
            g_prof[0] += (t_p1 - t_p0) * 1e-3f;
            g_prof[1] += (now_us() - t_p1) * 1e-3f;
            vehicles_interp(g_veh, nsim, phys_acc * PHYS_HZ, dt);
            /* damage: impacts of this frame -> zones; deformed vertices rebuilt only for cars that were hit */
            uint64_t t_d0 = now_us();
            int budget = DMG_VERTS_PER_FRAME;   /* player first, then the others in order */
            for (int i = 0; i < nsim; i++) {
                for (int z = 0; z < 4; z++) if (g_veh[i].hit[z] > impact[i]) impact[i] = g_veh[i].hit[z];
                if (g_veh[i].impact > impact[i]) impact[i] = g_veh[i].impact;
                g_veh[i].impact = 0;
                if (su->damage) damage_hit(&g_dmg[i], g_veh[i].hit);
                else memset(g_veh[i].hit, 0, sizeof(g_veh[i].hit));
                budget -= damage_update(&g_dmg[i], g_model[i], budget, &dmg_frame);
            }
            dmg_ms = (now_us() - t_d0) * 1e-3f;
            race_time += dt;
            if (session) { rec_t += dt; replay_record(g_veh, g_dmg, rec_t); replay_record_world(&g_oworld, rec_t); }
        }
        /* replay viewer: poses (and damage zones) from the recording at the replay clock */
        int replaying = session && g_rs.ui == RUI_REPLAY;
        float rp_prev[3] = {0, 0, 0};
        if (replaying) {
            int w = g_rs.rp_watch;
            memcpy(rp_prev, g_veh[w].rpos, sizeof(rp_prev));
            if (w != rp_watch) { tvcam_reset(); g_cam_valid = 0; rp_watch = w; }
            if (!g_rs.rp_pause && g_rs.rp_t >= g_rs.rp_len) { g_rs.rp_t = 0; tvcam_reset(); g_cam_valid = 0; }
            if (!g_rs.rp_pause) g_rs.rp_t += dt * g_rp_speeds[g_rs.rp_speed & 3];
            if (g_rs.rp_t >= g_rs.rp_len) { g_rs.rp_t = g_rs.rp_len; g_rs.rp_pause = 1; }
            replay_apply(g_veh, g_dmg, g_rs.rp_t);
            {   /* track objects: poses of the recording; smash pieces run on the replay clock */
                static float rp_obj_t;
                float odt = g_rs.rp_t - rp_obj_t;
                rp_obj_t = g_rs.rp_t;
                replay_apply_world(&g_oworld, g_rs.rp_t);
                objects_update(&g_track, &g_oworld, odt > 0 && odt < 0.5f ? odt : 0);
                objects_animate(&g_track, odt > 0 && odt < 0.5f ? odt : 0, NULL, NULL, 0);
            }
            int budget = DMG_VERTS_PER_FRAME;
            for (int i = 0; i < nsim; i++) budget -= damage_update(&g_dmg[i], g_model[i], budget, &dmg_frame);
        } else {
            rp_watch = -1;
            uint64_t t_a0 = now_us();
            if (!(session && (g_rs.ui == RUI_PAUSE || g_rs.ui == RUI_CONFIRM))) objects_animate(&g_track, dt, g_anim_eye_ok && g_mir_cur < 0 ? g_anim_eye : NULL, g_anim_back, g_vd_list[g_view]);   /* the rear view mirror sees behind */
            g_prof[2] += (now_us() - t_a0) * 1e-3f;
        }
        if (session && g_intro_t >= 0) {   /* intro: the countdown waits; X skips */
            g_intro_t += dt;
            if (g_intro_t >= INTRO_SECONDS || (pressed & PSP_CTRL_CROSS)) { g_intro_t = -1.0f; g_cam_valid = 0; }
            {   /* autotest check: one shot in the middle of the intro */
                static int ishot;
                if (g_lights_test && !ishot && g_intro_t > INTRO_SECONDS * 0.5f && prev_fb >= 0) { save_bmp("shot_fe_intro.bmp", prev_fb); ishot = 1; }
            }
        } else if (session) {
            race_update(&g_rs, g_veh, dt);
            if (g_ms.active && g_rs.state != RS_COUNTDOWN && g_rs.ui == RUI_NONE) {
                unsigned ended = mission_update(&g_ms, &g_track, g_veh, g_nrc, dt);
                for (int i = 0; i < g_nrc; i++) if (ended & (1u << i)) race_finish_car(&g_rs, g_veh, i);
            }
            /* track records (0x4fb100 / 0x4fafc0): not in Evolution or Factory Driver; circuits enter the best lap,
               point-to-point tracks the race time */
            if (g_rs.state == RS_DONE) submit_record(su);
        }

        /* ---- camera ---- */
        float vd = g_vd_list[g_view];
        float eye[3], look[3], up[3] = {0, 1, 0};
        /* Camera_Set 0x465790: half horizontal field of view 37.5 degrees at 4:3 = vertical 59.8, kept on the wider
           PSP screen (wider horizontally, as the original on a 16:9 PC screen: user screenshots 2026-12-12 show the
           chase car at ~23 % of the width with its centre at ~77 % of the height; 52 degrees, used until then, put it
           bigger and lower, close to the bottom edge) */
        float fovy = 59.8f;
        int cam_mode = g_at_cam >= 0 && !g_cam_slot ? g_at_cam : g_cam_slots[g_cam_slot & 3];
        /* bumper and driver's view: the player's car is not part of the scene; the driver's view draws it with its
           cockpit after the scene (cockpit.c) */
        int hide = !replaying && cam_mode <= 1 ? 0 : replaying && g_rs.rp_cam == 5 ? g_rs.rp_watch : -1;
        if (replaying) {
            const Vehicle *wv = &g_veh[g_rs.rp_watch];
            float hfov;
            if (g_rs.rp_cam == 0 && tvcam_update(rp_prev, wv->rpos, NULL, eye, look, &hfov)) {
                /* the camera's field of view, taken as horizontal */
                fovy = 2.0f * atanf(tanf(hfov * 0.5f * 3.14159265f / 180.0f) * SCR_H / SCR_W) * 180.0f / 3.14159265f;
                g_cam_valid = 0;
            } else {
                /* the original replay set (0x5cc654) where the mode is known: TailCam2, HeliCam1, ShotgunCam2,
                   BumperCam */
                /* the original replay set 0x5cc654 without the circle/spline/reverse cameras: TV, ShotgunCam2,
                   ShotgunCam3, HeliCam1, TailCam2, BumperCam (TailCam2 while no TV camera is active) */
                static const int rp_modes[RP_NCAMS] = {4, 8, 9, 6, 4, 0};
                camera(g_rs.rp_watch, rp_modes[g_rs.rp_cam % RP_NCAMS], g_rs.rp_pause ? 0 : dt, eye, look, up);
            }
        } else if (session && g_intro_t >= 0 && g_intro_fr) {
            float m[16], wm[4][16];
            vehicle_matrices(&g_veh[0], m, wm);
            float x = g_intro_t / INTRO_SECONDS * (float)(g_intro_n - 1);
            int k = (int)x;
            if (k > g_intro_n - 2) k = g_intro_n - 2;
            float a = x - (float)k;
            const float *f0 = g_intro_fr + k * 9, *f1 = f0 + 9;
            float q[9];
            for (int j = 0; j < 9; j++) q[j] = f0[j] + (f1[j] - f0[j]) * a;
            for (int j = 0; j < 3; j++) {
                eye[j] = m[j] * q[0] + m[4 + j] * q[1] + m[8 + j] * q[2] + m[12 + j];
                look[j] = eye[j] + m[j] * q[3] + m[4 + j] * q[4] + m[8 + j] * q[5];
                up[j] = m[j] * q[6] + m[4 + j] * q[7] + m[8 + j] * q[8];
            }
            hide = -1;
        } else camera(0, cam_mode, dt, eye, look, up);
        if (g_camlog && !replaying) {
            const Vehicle *lv = &g_veh[0];
            fprintf(g_camlog, "%u %d %.4f %.3f %.3f %.3f %.4f %.4f %.4f %.4f %.4f %.4f %.3f %.3f %.3f %.4f %.4f %.4f %.2f\n",
                    g_last_vc, cam_mode, dt, lv->rpos[0], lv->rpos[1], lv->rpos[2], lv->rax[2][0], lv->rax[2][1],
                    lv->rax[2][2], lv->rax[1][0], lv->rax[1][1], lv->rax[1][2], eye[0], eye[1], eye[2],
                    look[0] - eye[0], look[1] - eye[1], look[2] - eye[2], lv->speed);
            static int camn;
            if (++camn % 120 == 0) fflush(g_camlog);
        }
        float proj[16];
        int b = frame & 1;
        SceneIn *inp = &in_buf[b];
#define in (*inp)
        in.track = &g_track;
        mat_lookat(in.view, eye, look, up);
        for (int k = 0; k < 3; k++) in.org[k] = floorf(eye[k] * (1.0f / 32.0f)) * 32.0f;
        /* far plane at twice the view distance: groups reaching past the view distance (mountain backdrops) are
           drawn whole and fade into the fog instead of being cut off with a straight edge (user report: grey slab
           over alps). Culling still drops groups lying entirely beyond the view distance. */
        mat_persp(proj, fovy, (float)SCR_W / SCR_H, NEAR_Z, vd * 2.0f);
        memcpy(in.eye, eye, sizeof(eye));
        memcpy(g_anim_eye, eye, sizeof(g_anim_eye));
        g_anim_back[0] = in.view[2]; g_anim_back[1] = in.view[6]; g_anim_back[2] = in.view[10];
        g_anim_eye_ok = 1;
        in.kx = proj[0];
        in.ky = proj[5];
        in.view_dist = vd;
        in.time = (float)(sceKernelGetSystemTimeWide() % 625000000ull) * 1e-6f;   /* 625 s: 0.0128 x 625 = 8, seamless wrap */
        in.clip = g_clip;
        in.textures = 1;
        in.ncars = 0;
        for (int i = 0; i < ncars_active; i++) {
            if (g_veh[i].out || i == hide) continue;   /* knocked out / in-car view */
            int k = in.ncars++;
            in.cars[k].model = g_model[i];
            in.cars[k].clut = g_cluts[i];
            vehicle_matrices(&g_veh[i], in.cars[k].m, in.cars[k].wm);
            in.cars[k].dverts = damage_verts(&g_dmg[i]);
            in.cars[k].denv = damage_env(&g_dmg[i]);
            in.cars[k].roof_down = i == 0 && g_roof_down;
            in.cars[k].decal = g_decals[i];
        }
        in.skip = ((g_fx_off >> 3) & 3) | (g_fx_off & 512) | (g_at_holes ? 1024 : 0);   /* fxoff 512: track back faces not culled */
        in.use_mips = !(g_fx_off & 32);   /* fxoff 32: track mip levels off (cost check) */
        in.mip_bias = g_mip_bias;
        for (int k = 0; k < 3; k++) in.env_tex[k] = g_fx_off & 128 ? NULL : g_fx[TFX_SPC1 + k];   /* fxoff 128: no car reflections */
        {   /* rain and snow at the camera's track node (SkyManager_Draw 0x45d4f0 locates the camera) */
            static int wx_node;
            if (g_oai.nnodes) {
                float op[3] = {-eye[0], eye[1], eye[2]};
                wx_node = oai_locate(&g_oai, op, wx_node);
            }
            uint32_t wc = g_night == 2 ? 0xFF705040u : g_night == 1 ? 0xFFA0A0C0u : 0xFFFFFFFFu;
            weather_frame(b, dt, in.view, eye, in.org, g_at_node >= 0 ? g_at_node : wx_node,
                          (g_fx_off & 64) ? -1 - g_oai.nnodes : g_oai.nnodes, wc);   /* fxoff 64: no particles */
        }
        uint64_t t_s0 = now_us();
        if (g_fx_off & 1) in.nshadow = 0;
        else build_shadows(&in, b, ncars_active, hide, eye);
        uint64_t t_s1 = now_us();
        build_glares(&in, b, ncars_active, hide, eye, replaying);
        g_prof[3] += (t_s1 - t_s0) * 1e-3f;
        g_prof[4] += (now_us() - t_s1) * 1e-3f;
        in.night_mul = g_night == 2 ? 0x705040u : g_night == 1 ? 0xA0A0C0u : 0;   /* 0xBBGGRR */
        if (g_fx_off & 2) in.nglare[0] = in.nglare[1] = 0;
        if (!replaying && !frozen && !(g_fx_off & 4)) skid_update(ncars_active, eye);
        in.skid_v = g_skid_v;
        in.skid_g = g_skid_g;
        in.skid_tex = g_fx[TFX_SKDP];
        in.nskid = SKID_BLOCKS;
        Cockpit ck;
        ck.model = NULL;
        if (!replaying && cam_mode == 1 && !g_veh[0].out && g_model[0]->int_count) {
            float wm[4][16];
            ck.model = g_model[0];
            ck.clut = g_cluts[0];
            ck.decal = g_decals[0];
            ck.dverts = damage_verts(&g_dmg[0]);
            vehicle_matrices(&g_veh[0], ck.m, wm);
            for (int k = 0; k < 3; k++) ck.m[12 + k] -= in.org[k];   /* drawn with view_rebased */
            ck.steer = g_veh[0].steer_in;
            ck.roof_down = g_roof_down;
            ck.dim = g_night == 2 ? 0x705040u : g_night == 1 ? 0xA0A0C0u : 0;
            ck.denv = damage_env(&g_dmg[0]);
            for (int k = 0; k < 3; k++) {
                ck.env_tex[k] = g_fx_off & 128 ? NULL : g_fx[TFX_SPC1 + k];
                ck.cam_right[k] = in.view[k * 4];
                ck.cam_up[k] = in.view[k * 4 + 1];
            }
            hud_gauge_angles(fabsf(g_veh[0].speed) * 3.6f, g_veh[0].rpm, ck.gauge_a);
            if (g_lights_test == 2) ck.gauge_a[0] = ck.gauge_a[1] = 0;   /* test: both needles point left */
        }

        /* ---- engine sounds ---- */
        audio_set_voices(ncars_active > 0 ? ncars_active : 1);
        for (int i = 0; i < (ncars_active > 0 ? ncars_active : 1); i++) {
            const Vehicle *v = &g_veh[i];
            float dx = v->px - eye[0], dy = v->py - eye[1], dz = v->pz - eye[2];
            float d = sqrtf(dx * dx + dy * dy + dz * dz) + 0.1f;
            /* listener behind (+1) or in front of (-1) the car: the exterior views' group crossfade between the
               exhaust (slots < 0x40) and engine bay recordings; as the original (0x4a7918..0x4a799e):
               FixedDiv(dot(car - camera, car forward +0x37c), |car - camera|) clamped to +-1 */
            audio_set_front_back(i, (dx * v->sfwd[0] + dy * v->sfwd[1] + dz * v->sfwd[2]) / d);
            int near = i == 0 && !replaying;   /* the player's car is heard from inside, except in the replay */
            float vol = near ? 1.0f : (i >= g_nrc ? 0.6f : 1.0f) / (1.0f + d / 12.0f);   /* player: not attenuated */
            float pan = near ? 0 : (dx * in.view[0] + dy * in.view[4] + dz * in.view[8]) / d;
            if (g_mirror) pan = -pan;
            /* original view modes (CarSound_Update 0x4aa050): 0 driver's view (cockpit tables), 1 bumper, 2 tail
               cameras, 3 any other view and every other car */
            int mode = i || replaying ? 3 : cam_mode == 1 ? 0 : cam_mode == 0 ? 1 : cam_mode <= 4 ? 2 : 3;
            float sq_pitch, sq = squeal_level(v, &sq_pitch);
            if (replaying) {   /* the replay samples carry only the slip, not the wheel skids */
                sq = (v->slip * 2.0f < 1.0f ? v->slip * 2.0f : 1.0f) * 0.65f;
                sq_pitch = 0.8f;
            }
            audio_set_voice(i, g_bank[i], mode, v->rpm, v->p->redline, v->throttle, frozen || v->out ? 0 : vol, pan, sq);
            audio_set_squeal_pitch(i, sq_pitch);
            audio_set_squeal_sample(i, replaying ? -1 : squeal_sample(v));
            /* horn: the player holds d-pad down (the original's horn key, input word bit 1) */
            audio_set_horn(i, i == 0 && !replaying && !frozen && session && g_rs.ui == RUI_NONE &&
                              (pad.Buttons & PSP_CTRL_DOWN) ? 1 : 0);
            {   /* gear shift sound on every gear change (engine bank sample) */
                static int last_gear[MAX_CARS];
                if (!frozen && v->gear != last_gear[i] && last_gear[i] != 0 && v->gear != 0 && !v->out) {
                    audio_shift(g_bank[i], vol, pan);
                    if (v->gear > last_gear[i] && last_gear[i] >= 1) audio_engine_upshift(i);   /* throttle cut */
                }
                last_gear[i] = v->gear;
            }
            if (i == 0 && !replaying && !frozen && !v->out) {
                int ri;
                float rp, rl = rumble_level(v, cam_mode <= 1, &ri, &rp);
                audio_set_rumble(0, ri, rl, rp);
                g_dbg_rumble = rl;
                if (rl > g_dbg_rumble_max) g_dbg_rumble_max = rl;
            } else audio_set_rumble(i, -1, 0, 1.0f);
            float sc = v->wall_time > 0 ? fabsf(v->speed) / 20.0f : 0;
            audio_set_scrape(i, frozen ? 0 : sc);
            {   /* contact sounds of the original (Car_ContactEffectsTick 0x40f891 events -> Sfx_PlayEvent 0x4a93c0):
                   one-shot level, global gate 0x656860 (a sound needs level >> 4 above it; it drops by one per
                   audio update, ~33 Hz), slot 0x4a8e60 */
                static int gate;
                static float gate_t;
                if (i == 0) { gate_t += dt; while (gate_t > 0.03f) { gate_t -= 0.03f; if (gate > 0) gate--; } }
                OCar *oc = &g_veh[i].oc;
                for (int e = 0; e < oc->nsnd; e++) {
                    if (frozen || replaying) continue;
                    int lvl = orig_contact_level(oc->snd_patch[e], oc->snd_vol[e]);
                    if ((lvl >> 4) <= gate) continue;
                    int slot = orig_contact_slot(oc->snd_kind[e], oc->snd_patch[e]);
                    if (slot < 0) continue;
                    gate = lvl >> 4;
                    audio_sfx_contact(slot, lvl / 127.0f * (i == 0 ? 0.9f : 1.2f / (1.0f + d / 10.0f)), pan);
                    bench_impacts++;
                    if (g_felog && g_at_smack > 0)
                        fprintf(g_felog, "contact car=%d kind=%d patch=0x%x vol=%.2f lvl=%d slot=0x%x\n", i, oc->snd_kind[e],
                                oc->snd_patch[e], oc->snd_vol[e], lvl, slot);
                }
                oc->nsnd = 0;
            }
            (void)impact;
        }
        if (g_engine_start && !frozen) {   /* race start: the racers' start samples, the loops fade in */
            for (int i = 0; i < g_nrc; i++) audio_engine_start(i);
            g_engine_start = 0;
        }
        float sim_ms = (now_us() - t_sim0) * 1e-3f;
        g_prof[5] += dmg_ms;
        g_prof_n++;

        /* ---- build frame k (GE still draws k-1): on the Media Engine or on the main CPU ---- */
        uint64_t t_b0 = now_us();
        float cpu_ms = 0;
        if (use_me) {
            sceKernelDcacheWritebackAll();       /* scene input, cluts */
            me_post(&in, g_scene_list[b], LIST_WORDS, g_vbuf[b], VBUF_VERTS);
        } else {
            scene_build(&in, g_scene_list[b], LIST_WORDS, g_vbuf[b], VBUF_VERTS, &st[b]);
            sceKernelDcacheWritebackAll();
            cpu_ms = (now_us() - t_b0) * 1e-3f;
        }

        float main_ms = (now_us() - t_now) * 1e-3f;   /* main CPU: game + build or post */

        /* ---- wait for frame k-1 on the GE (the ME builds frame k meanwhile) ---- */
        sceGuSync(0, 0);
        if (prev_fb >= 0) ge_ms = g_ge_done_us > t_submit ? (g_ge_done_us - t_submit) * 1e-3f : 0;   /* no callback yet: 0 */
        if (use_me) {
            if (me_wait(&st[b]) == 0) {
                cpu_ms = me_wait_ms();   /* ME has no usable timer: time the main CPU waits for it after the GE */
            } else {
                /* ME hung or crashed: log it, continue on the main CPU (rebuild this frame there) */
                uint32_t a0 = me_alive();
                sceKernelDelayThread(2000);
                char p[320];
                make_path(p, sizeof(p), "me_error.txt");
                FILE *f = fopen(p, "a");
                if (f) {
                    fprintf(f, "ME timeout: track=%s car0=%s cars=%d frame=%d seq=%lu done=%lu alive=%lu->%lu view=%.0f "
                               "cam=%d player=(%.1f %.1f %.1f) slice=%d\n",
                            g_track.name, g_model[0]->name, in.ncars, frame, me_seq(), me_done(), a0, me_alive(),
                            in.view_dist, cam_mode, g_veh[0].px, g_veh[0].py, g_veh[0].pz, g_veh[0].path_idx);
                    for (int i = 0; i < in.ncars; i++)
                        fprintf(f, "  car%d %s pos=(%.1f %.1f %.1f) dverts=%d\n", i, g_model[i]->name, in.cars[i].m[12],
                                in.cars[i].m[13], in.cars[i].m[14], in.cars[i].dverts != 0);
                    fclose(f);
                }
                if (res) { fprintf(res, "me_timeout frame=%d\n", frame); fflush(res); }
                use_me = 0;
                su->me = 0;
                snprintf(g_me_msg, sizeof(g_me_msg), "Media Engine stopped - running on the CPU");
                scene_build(&in, g_scene_list[b], LIST_WORDS, g_vbuf[b], VBUF_VERTS, &st[b]);
                sceKernelDcacheWritebackAll();
            }
        }

        /* rear view mirror of frame k (main CPU, the ME is done) */
        int mb = g_mir_cur < 0 ? 0 : g_mir_cur ^ 1;   /* the buffer the GE is not reading */
        if (!(g_disp[DISP_REARVIEW] && !replaying && g_mir_list[0] && !g_veh[0].out)) g_mir_cur = -1;
        else if (g_mir_cur < 0 || (frame & 1)) {
            static SceneIn mir;
            const Vehicle *pv = &g_veh[0];
            mir = in;
            mir.ncars = 0;
            for (int i = 0; i < in.ncars; i++)
                if (in.cars[i].clut != g_cluts[0]) mir.cars[mir.ncars++] = in.cars[i];
            const float *f = pv->rax[2], *u = pv->rax[1];
            float me[3], ml[3], mu[3] = {u[0], u[1], u[2]};
            for (int k = 0; k < 3; k++) { me[k] = pv->rpos[k] + u[k] * 1.05f + f[k] * 0.2f; ml[k] = me[k] - f[k]; }
            mat_lookat(mir.view, me, ml, mu);
            float mp[16];
            float mvd = in.view_dist < 250.0f ? in.view_dist : 250.0f;
            mat_persp(mp, MIR_FOVY, (float)MIR_W / MIR_H, NEAR_Z, mvd);
            mir.kx = mp[0];
            mir.ky = mp[5];
            mir.view_dist = mvd;
            memcpy(mir.eye, me, sizeof(me));
            static SceneStats mst;
            scene_build(&mir, g_mir_list[mb], MIR_WORDS, g_mir_vbuf[mb], MIR_VERTS, &mst);
            sceKernelDcacheWritebackAll();
            view_rebased(g_mir_view[mb], mir.view, mir.org);
            g_mir_cur = mb;
        }

        /* HUD / screenshot on frame k-1, which is complete now */
        if (prev_fb >= 0) {
            const SceneStats *ps = &st[b ^ 1];
            if (script && prev_fb >= 0 && frame > 1) {
                step_frames++;
                if (at->mode == 1 || (at->mode == 2 && step == 0)) {
                    if (step_frames > 12) {
                        char nm[64];
                        if (g_at_sweep > 0 && at->mode == 1)
                            snprintf(nm, sizeof(nm), "shot_%s_s%04d.bmp", g_track.name, g_veh[0].path_idx);
                        else snprintf(nm, sizeof(nm), "shot_%s_%d%s.bmp", g_track.name, step / 2, (step & 1) ? "_noclip" : "");
                        save_bmp(nm, prev_fb);
                        if (res) {
                            fprintf(res, "shot %s s=%d tris=%d groups=%d clipped=%d/%d cars=%d binds=%d words=%d wx=%d flashes=%d thunders=%d node=%d shd=%d/%d/%d%s\n", nm,
                                    g_veh[0].path_idx, ps->tris, ps->groups, ps->clipped_groups, ps->clipped_tris, ps->car_tris,
                                    ps->tex_binds, ps->words, weather_particles(), weather_flashes(), weather_thunders(), g_veh[0].oa.node, g_shd_hit, g_shd_miss, g_shd_low,
                                    ps->overflow ? " OVERFLOW" : "");
                            fflush(res);
                        }
                        step++;
                        step_frames = 0;
                        int nshots = at->mode == 1 ? 4 : 2;
                        if (g_at_sweep > 0 && at->mode == 1)
                            nshots = (g_track.npath - 30 - (g_at_slice >= 0 ? g_at_slice : 10)) / g_at_sweep + 1;
                        if (g_at_sweep > 0 && at->mode == 1 && g_at_sweepn > 0 && nshots > g_at_sweepn) nshots = g_at_sweepn;
                        if (step >= nshots) {
                            if (at->mode == 1) break;
                            step = 1;   /* -> benchmark segments: a race from the starting grid */
                            g_autopilot = 1;
                            frozen = 0;
                            bench_reset(&bench);
                            music_stats(&ms_dummy, 1);
                            seg_t0 = now_us();
                            place_grid(-1, g_nrc);
                            place_traffic();
                            race_time = 0;
                        }
                    }
                } else {
                    double el = (now_us() - seg_t0) * 1e-6;
                    if (el > 2.0) {
                        double fm = dt * 1000.0;
                        bench.frames++;
                        bench.sum_ms += fm; if (fm > bench.max_ms) bench.max_ms = fm;
                        if (fm > 17.5) bench.over16++;
                        if (fm > 34.2) bench.over33++;
                        bench.sum_cpu += cpu_ms; if (cpu_ms > bench.max_cpu) bench.max_cpu = cpu_ms;
                        bench.sum_main += main_ms;
                        bench.sum_sim += sim_ms; if (sim_ms > bench.max_sim) bench.max_sim = sim_ms;
                        bench.sum_audio += audio_cpu_ms();
                        bench.dmg_updates += dmg_frame;
                        if (dmg_ms > bench.max_dmg) bench.max_dmg = dmg_ms;
                        if (use_me) { float w = me_wait_ms(); bench.sum_wait += w; if (w > bench.max_wait) bench.max_wait = w; }
                        bench.sum_ge += ge_ms; if (ge_ms > bench.max_ge) bench.max_ge = ge_ms;
                        bench.sum_tris += ps->tris; if (ps->tris > bench.max_tris) bench.max_tris = ps->tris;
                    }
                    int secs = at->seconds;
                    if (el > secs && bench.frames) {
                        MusicStats mst;
                        music_stats(&mst, 1);
                        int dmg_cars = 0, dmg_kb = 0;
                        for (int i = 0; i < MAX_CARS; i++)
                            if (g_dmg[i].buf) { dmg_cars++; dmg_kb += g_model[i]->ndeform * sizeof(Vert) / 1024; }
                        if (res) {
                            float kmh = 0;
                            for (int i = 0; i < nsim; i++) kmh += fabsf(g_veh[i].speed) * 3.6f;
                            fprintf(res, "bench track=%s me=%d cars=%d traffic=%d view=%.0fm vsync=%s frames=%d avg_ms=%.2f (%.1f fps) max_ms=%.2f "
                                         "over16=%d over33=%d missed_vblank=%d tris_avg=%.0f tris_max=%.0f build_avg=%.2f "
                                         "build_max=%.2f main_cpu_avg=%.2f me_wait_avg=%.2f me_wait_max=%.2f ge_avg=%.2f ge_max=%.2f "
                                         "game_avg=%.2f game_max=%.2f audio_ms_per_11.6ms=%.2f audio_streams=%.1f player_slice=%d laps=%d avg_kmh=%.0f "
                                         "music=%s music_dec_ms_per_11.6ms=%.3f music_io_ms_per_11.6ms=%.3f music_reads=%d music_underruns=%d "
                                         "dmg_updates=%d dmg_ms_max=%.2f dmg_cars=%d dmg_kb=%d impacts=%d upshifts=%d downshifts=%d hunts=%d air_max0=%.2f flashes=%d thunders=%d\n",
                                    g_track.name, use_me, ncars_active - g_ntr, g_ntr, g_vd_list[g_view], g_vsync_names[g_vsync_mode], bench.frames,
                                    bench.sum_ms / bench.frames, 1000.0 * bench.frames / bench.sum_ms, bench.max_ms,
                                    bench.over16, bench.over33, g_missed - bench.missed0, bench.sum_tris / bench.frames,
                                    bench.max_tris, bench.sum_cpu / bench.frames, bench.max_cpu, bench.sum_main / bench.frames,
                                    bench.sum_wait / bench.frames, bench.max_wait, bench.sum_ge / bench.frames,
                                    bench.max_ge, bench.sum_sim / bench.frames, bench.max_sim, bench.sum_audio / bench.frames, audio_streams(),
                                    g_veh[0].path_idx, g_veh[0].laps, kmh / nsim,
                                    music_track(), mst.dec_ms, mst.io_ms, mst.reads, mst.underruns,
                                    bench.dmg_updates, bench.max_dmg, dmg_cars, dmg_kb, bench_impacts, g_upshifts, g_downshifts, g_hunts, g_air_max, weather_flashes(), weather_thunders());
                            if (g_prof_n)
                                fprintf(res, "prof track=%s phys=%.2f objects=%.2f anim=%.2f shadows=%.2f glares=%.2f damage=%.2f ms/frame\n", g_track.name,
                                        g_prof[0] / g_prof_n, g_prof[1] / g_prof_n, g_prof[2] / g_prof_n, g_prof[3] / g_prof_n,
                                        g_prof[4] / g_prof_n, g_prof[5] / g_prof_n);
                            g_prof_reset = 1;
                            {
                                float mx[5];
                                audio_mix_stats(mx, 1);
                                fprintf(res, "mix track=%s camera=%d player_engine=%.1f cars=%.1f music=%.1f out=%.1f dBFS rms limiter_min=%.1f dB\n",
                                        g_track.name, cam_mode, mx[0], mx[1], mx[2], mx[3], mx[4]);
                            }
                            fflush(res);
                        }
                        {
                            char nm[64];
                            snprintf(nm, sizeof(nm), "shot_%s_race%d.bmp", g_track.name, step - 1);
                            save_bmp(nm, prev_fb);
                        }
                        step++;
                        bench_reset(&bench);
                        seg_t0 = now_us();
                        if (step - 1 >= nseg) break;
                    }
                }
            }
            if (g_hud == 2) {
                text_on(prev_fb);
                pspDebugScreenSetXY(0, 0);
                pspDebugScreenPrintf("%s %s  %4.1f fps %4.1fms  %s %4.1f  GE %4.1f  Game %4.2f Snd %4.2f  Sync %s/%d miss %d\n",
                                     g_track.name, g_model[0]->name, fps_show, ms_show, use_me ? "ME[R]" : "CPU[R]",
                                     cpu_show, ge_show, sim_show, audio_cpu_ms(),
                                     g_vsync_names[g_vsync_mode], g_interval, g_missed);
                pspDebugScreenPrintf("Tris %5d Cars %4d Grp %4d Clip[<] %s %d/%d Tex %d View %.0f Slice %d/%d %s Music %s\n",
                                     ps->tris, ps->car_tris, ps->groups, g_clip ? "on" : "off", ps->clipped_groups,
                                     ps->clipped_tris, ps->tex_binds, g_vd_list[g_view], g_veh[0].path_idx, g_track.npath,
                                     g_autopilot ? "AUTO[O]" : "", music_track());
            }
        }

#undef in

        /* ---- submit frame k ---- */
        int fb = frame % NFB;
        sceGuStart(GU_DIRECT, g_main_list[b]);
        sceGuDrawBufferList(GU_PSM_5650, (void *)(fb * FB_BYTES), BUF_W);
        sceGuClearColor(g_at_holes ? 0xFFFF00FFu : g_track.fog | 0xFF000000u);   /* the original's clear colour (Sky/<track>.bin +0xce8) */
        sceGuClearDepth(0);
        sceGuClear(GU_COLOR_BUFFER_BIT | GU_DEPTH_BUFFER_BIT);
        {
            float pm[16];
            memcpy(pm, proj, sizeof(pm));
            if (g_mirror) { pm[0] = -pm[0]; pm[4] = -pm[4]; pm[8] = -pm[8]; pm[12] = -pm[12]; }
            sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)pm);
        }
        {
            float vr[16];
            view_rebased(vr, in_buf[b].view, in_buf[b].org);
            sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)vr);
        }
        {   /* the clear colour fade at the end of the view, or the original's world fog of the node when it is denser */
            uint32_t fc = g_track.fog | 0xFF000000u;
            float f0 = vd * 0.9f, f1 = vd;   /* port: only a short fade at the end of the view (the original has world fog only from the weather keys) */
            frame_fog(&f0, &f1, &fc);
            sceGuFog(f0, f1, fc);
        }
        sceGuFrontFace(g_mirror ? GU_CCW : GU_CW);   /* a mirrored projection turns the winding over (culled sign plates) */
        sceGuCallList(g_scene_list[b]);
        sceGuFrontFace(GU_CW);
        {   /* rain and snow in front of the camera, before the cockpit */
            float vr[16];
            view_rebased(vr, in_buf[b].view, in_buf[b].org);
            weather_draw(b, vr);
        }
        if (ck.model) {
            float pm[16];
            memcpy(pm, proj, sizeof(pm));
            if (g_mirror) { pm[0] = -pm[0]; pm[4] = -pm[4]; pm[8] = -pm[8]; pm[12] = -pm[12]; }
            cockpit_draw(&ck, pm);
        }
        draw_flash(g_fx_off & 64 ? 0 : weather_flash());
        {   /* thunder after a flash (0x4a8380) */
            float tp;
            int tk = weather_thunder(&tp);
            if (tk >= 0 && !(g_fx_off & 64)) audio_sfx_thunder(tk, tp);
        }
        if (g_mir_cur >= 0) {   /* the mirror: left and right swapped */
            float mp[16];
            float mvd = vd < 250.0f ? vd : 250.0f;
            mat_persp(mp, MIR_FOVY, (float)MIR_W / MIR_H, NEAR_Z, mvd);
            if (!g_mirror) { mp[0] = -mp[0]; mp[4] = -mp[4]; mp[8] = -mp[8]; mp[12] = -mp[12]; }
            sceGuViewport(2048 - SCR_W / 2 + MIR_X + MIR_W / 2, 2048 - SCR_H / 2 + MIR_Y + MIR_H / 2, MIR_W, MIR_H);
            /* sceGuScissor takes width and height, not the far corner; the frame's upper edge is off the screen */
            sceGuScissor(MIR_X - MIR_FRAME, MIR_Y, MIR_W + 2 * MIR_FRAME, MIR_H + MIR_FRAME);
            sceGuClearColor(0xFF000000u);
            sceGuClear(GU_COLOR_BUFFER_BIT);
            sceGuScissor(MIR_X, MIR_Y, MIR_W, MIR_H);
            sceGuClearColor(g_track.fog | 0xFF000000u);   /* the original's clear colour (Sky/<track>.bin +0xce8) */
            sceGuClearDepth(0);
            sceGuClear(GU_COLOR_BUFFER_BIT | GU_DEPTH_BUFFER_BIT);
            sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)mp);
            sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)g_mir_view[g_mir_cur]);
            {
                uint32_t fc = g_track.fog | 0xFF000000u;
                float f0 = mvd * 0.9f, f1 = mvd;
                frame_fog(&f0, &f1, &fc);
                sceGuFog(f0, f1, fc);
            }
            sceGuFrontFace(g_mirror ? GU_CW : GU_CCW);
            sceGuCallList(g_mir_list[g_mir_cur]);
            sceGuFrontFace(GU_CW);
            sceGuViewport(2048, 2048, SCR_W, SCR_H);
            sceGuScissor(0, 0, SCR_W, SCR_H);
        }
        if (g_hud) {
            const Vehicle *pv = &g_veh[0];
            HudInfo hi;
            hi.speed_kmh = fabsf(pv->speed) * 3.6f;
            hi.rpm = pv->rpm;
            hi.redline_rpm = pv->p->redline;
            hi.rpm01 = pv->rpm / pv->p->redline;
            hi.gear = pv->gear;
            int nrace = nsim < g_nrc ? nsim : g_nrc;
            hi.position = session ? race_position_of(&g_rs, g_veh, 0) : race_position(0, nrace);
            hi.ncars = nrace;
            if (session) { hi.ncars = 0; for (int i = 0; i < nrace; i++) hi.ncars += !g_veh[i].out; }
            hi.nlaps = session && g_rs.loop && !g_rs.scenario ? g_rs.nlaps : 0;
            hi.lap = session ? (g_rs.lap[0] < g_rs.nlaps ? g_rs.lap[0] + 1 : g_rs.nlaps) : pv->laps + 1;
            hi.race_time = session ? (g_rs.finish[0] > 0 ? g_rs.finish[0] : g_rs.clock) : race_time;
            hi.path_xyz = &g_track.path[0].x; hi.path_stride = sizeof(PathPt) / sizeof(float); hi.npath = g_track.npath;
            hi.nmap = nsim; hi.yaw = pv->yaw;
            hi.nrace = 0; hi.names = session ? g_rs.name : NULL;
            for (int k = 0; k < MAX_CARS; k++) { hi.order[k] = -1; hi.col[k] = 0; hi.gap[k] = 0; }   /* a place nobody took is skipped by the HUD */
            for (int i = 0; i < nrace; i++) {
                if (session && g_veh[i].out) continue;
                int p = session ? race_position_of(&g_rs, g_veh, i) : race_position(i, nrace);
                if (p >= 1 && p <= MAX_CARS) { hi.order[p - 1] = i; if (p > hi.nrace) hi.nrace = p; }
                hi.col[i] = 0xFF000000u | (g_car_rgb[i] & 0xFFFFFF);
            }
            gap_times(&hi, nrace, hi.race_time);
            hi.record = su->fe_track >= 0 ? record_time(su->fe_track, su->direction) / 64.0f : 0;
            hi.best = session ? g_rs.best[0] : 0; hi.last = session ? g_rs.last[0] : 0;
            for (int k = 0; k < 4; k++) hi.dmg[k] = pv->dmg[k];
            for (int k = 0; k < 9; k++) hi.zdmg[k] = pv->oc.damage[k];
            hi.place_done = session && g_rs.state == RS_DONE ? hi.position : 0;
            hi.mission = su->mission > 0;
            if (hi.mission) {
                int tl, cl, cp;
                factory_limits(&tl, &cl, &cp);
                hi.limit = (float)tl;
                hi.limit_left = tl - (g_rs.state == RS_DONE ? g_rs.finish[0] : g_rs.clock) - g_ms.cones * cp;
                hi.cones = g_ms.cones;
                hi.cone_limit = cl;
                if (g_nrc == 1) hi.place_done = 0;   /* alone on the course: no finishing place */
            }
            for (int i = 0; i < nsim && i < MAX_CARS; i++) { hi.map_x[i] = g_veh[i].px; hi.map_z[i] = g_veh[i].pz; }
            /* the main list holds 64 KB (about 20 KB in a race): never let the 2D layers overflow it */
            if ((!session || (g_rs.ui != RUI_SUMMARY && g_rs.ui != RUI_REPLAY)) && sceGuCheckList() < 40 * 1024) hud_draw(&hi);
        }
        if (session && sceGuCheckList() < 48 * 1024) race_draw(&g_rs, g_veh);
        {   /* main list use (64 KB per buffer; an overflow trashes the statics after g_main_list) */
            int used = sceGuCheckList();
            if (used > g_list_max) g_list_max = used;
        }
        sceGuFinish();
        t_submit = now_us();

        /* ---- show frame k-1 at the next allowed vblank (GE draws frame k meanwhile) ---- */
        if (prev_fb >= 0) {
            if (g_vsync_mode == 0) {
                avg_frame_ms = avg_frame_ms * 0.9f + (cpu_ms > ge_ms ? cpu_ms : ge_ms) * 0.1f;
                /* also drop to 30 fps when presents keep missing their vblank (GE time hovering at the limit) */
                static int miss_seen;
                static float miss_rate;
                miss_rate = miss_rate * 0.97f + (g_missed != miss_seen ? 1.0f : 0.0f);
                miss_seen = g_missed;
                if (g_interval == 1 && (avg_frame_ms > 15.5f || miss_rate > 1.5f)) { g_interval = 2; miss_rate = 0; }
                else if (g_interval == 2 && avg_frame_ms < 12.5f) g_interval = 1;
            } else {
                g_interval = g_vsync_mode == 2 ? 2 : 1;
            }
            present(prev_fb);
        }
        prev_fb = fb;
        frame++;

        fps_frames++;
        cpu_acc += cpu_ms;
        ge_acc += ge_ms;
        sim_acc += sim_ms;
        if (t_now - t_fps > 500000) {
            float el = (t_now - t_fps) * 1e-6f;
            fps_show = fps_frames / el;
            ms_show = el * 1000.0f / fps_frames;
            cpu_show = cpu_acc / fps_frames;
            ge_show = ge_acc / fps_frames;
            sim_show = sim_acc / fps_frames;
            fps_frames = 0; cpu_acc = ge_acc = sim_acc = 0;
            t_fps = t_now;
        }
    }
    sceGuSync(0, 0);
    audio_set_voices(0);
    music_play("menu");
    return script ? 1 : 0;
}

/* ------------------------------------------------------------ front end ---- */
/* the race the front end set up (g_race) -> Setup */
static void fe_race_setup(Setup *su) {
    char name[48];
    int trk = g_race.track, dir = g_race.direction, traffic = g_race.traffic, laps = g_race.laps;
    for (int i = 0; i < MAX_CARS; i++) { su->driver[i] = -1; su->part[i] = i; }
    su->ko_laps = 0;
    su->title_sid = 18129;                       /* Single Race */
    su->opponents = g_race.opponents;
    if (g_race.mode == MODE_QUICKKO) {          /* one race on a circuit: the last car is out on every lap */
        su->ko_laps = 1;
        su->title_sid = 18175;
        su->opponents = g_race.ko_opponents;
        laps = g_race.ko_opponents;
    }
    su->cat[0] = g_race.car;
    g_player_interior = -1;   /* the career setups below set the owned car's */
    g_player_pcode = -1;
    su->paint[0] = fg_car_colour_rgb(g_race.car, g_race.colour);
    su->carry = 0;
    memset(su->nparts, 0, sizeof(su->nparts));
    static CareerRace cr;
    int scene = 0, night = 0, cops = 0, traffic_n = -1;   /* traffic_n: absolute count from the event */
    su->ntcat = 0;
    su->night = 0;
    su->cops = 0;
    su->scene = 0;
    su->mission = 0;
    su->testdrive = 0;
    if (g_race.mode == MODE_FACTORY && (su->mission = factory_race_setup(&cr, &scene, &night, &cops) + 1) > 0) {
        trk = cr.track; dir = 0; laps = cr.laps; traffic = 0; traffic_n = cr.traffic;
        for (int i = 0; i < cr.n; i++) {
            su->cat[i] = cr.cat[i]; su->paint[i] = cr.paint[i]; su->driver[i] = cr.driver[i];
            su->stripe[i][0] = cr.stripe[i][0]; su->stripe[i][1] = cr.stripe[i][1];
            su->intc[i] = cr.intc[i]; su->has_stripe[i] = cr.has_stripe[i];
            su->nparts[i] = cr.nparts[i];
            memcpy(su->parts[i], cr.parts[i], sizeof(cr.parts[i]));
        }
        su->opponents = cr.n - 1;
        su->scene = scene;
        su->night = night;
        su->cops = cops;
        su->title_sid = 18129;
    } else if (g_race.mode == MODE_EVOLUTION && career_testdrive_setup(&cr) == 0) {   /* a test drive: alone */
        trk = cr.track; dir = 0; laps = 1; traffic = 0;
        su->cat[0] = cr.cat[0]; su->paint[0] = cr.paint[0];
        su->nparts[0] = cr.nparts[0];
        memcpy(su->parts[0], cr.parts[0], sizeof(cr.parts[0]));
        su->opponents = 0;
        su->carry = 1;
        memcpy(su->zone, cr.zone, sizeof(su->zone));
        memcpy(su->part_dmg, cr.part_dmg, sizeof(su->part_dmg));
        su->testdrive = 1;
        if (cr.tune) { memcpy(su->tune, cr.tune, sizeof(su->tune)); su->has_tune = 1; }
    } else if (g_race.mode == MODE_EVOLUTION && career_race_setup(&cr) == 0) {   /* a tournament race */
        trk = cr.track; dir = cr.direction; laps = cr.laps; traffic = 0; traffic_n = cr.traffic;
        su->ntcat = cr.ntcat;
        memcpy(su->tcat, cr.tcat, sizeof(su->tcat));
        for (int i = 0; i < cr.n; i++) {
            su->cat[i] = cr.cat[i]; su->paint[i] = cr.paint[i]; su->driver[i] = cr.driver[i];
            su->stripe[i][0] = cr.stripe[i][0]; su->stripe[i][1] = cr.stripe[i][1];
            su->intc[i] = cr.intc[i]; su->has_stripe[i] = cr.has_stripe[i];
            su->nparts[i] = cr.nparts[i];
            memcpy(su->parts[i], cr.parts[i], sizeof(cr.parts[i]));
        }
        su->opponents = cr.n - 1;
        su->carry = 1;
        if (cr.tune) { memcpy(su->tune, cr.tune, sizeof(su->tune)); su->has_tune = 1; }
        memcpy(su->zone, cr.zone, sizeof(su->zone));
        memcpy(su->part_dmg, cr.part_dmg, sizeof(su->part_dmg));
    } else if (g_race.mode == MODE_KNOCKOUT) {          /* a series: the remaining participants on this race's track */
        const KoRound *kr = &g_race.ko[g_ko.round];
        trk = kr->track; dir = kr->direction; traffic = kr->traffic; laps = kr->laps;
        su->title_sid = 18169;
        int n = 0;
        for (int p = 0; p < g_ko.n; p++) {
            if (g_ko.out[p]) continue;
            su->cat[n] = g_ko.cat[p];
            su->paint[n] = fg_car_colour_rgb(g_ko.cat[p], g_ko.paint[p]);
            su->driver[n] = g_ko.driver[p];
            su->part[n] = p;
            n++;
        }
        su->opponents = n - 1;
    } else {
        int cars[MAX_CARS], paints[MAX_CARS];
        fg_seed((uint32_t)now_us());
        fg_pick_opponents(su->opponents, cars, paints);
        for (int i = 0; i < su->opponents; i++) {
            su->cat[1 + i] = cars[i];
            su->paint[1 + i] = fg_car_colour_rgb(cars[i], paints[i]);
        }
    }
    snprintf(name, sizeof(name), "%s", fg_trk_name(trk));
    su->track = 0;
    for (int i = 0; i < g_ntracks; i++) if (!strcasecmp(g_tracks[i], name)) su->track = i;
    static const int traffic_cars[4] = {0, 3, 5, 8};   /* none, light, medium, heavy */
    su->traffic = traffic_n >= 0 ? traffic_n : traffic_cars[traffic & 3];
    su->manual = g_race.manual;
    su->difficulty = g_race.difficulty;
    su->laps = laps;
    su->direction = dir;
    su->damage = g_race.damage;
    su->abs = g_race.abs && fg_car_has(su->cat[0], "Car.ABS");
    su->traction = g_race.traction && fg_car_has(su->cat[0], "Car.Traction");
    su->view = g_opt_view;
    su->me = 1;
    su->car = model_index(fg_car_model(su->cat[0]));
    if (su->car < 0) su->car = 0;
    su->fe_track = trk;
}

/* an Evolution race is over: places, the damage the car keeps and the distance driven go to the career */
static void career_after_race(const Setup *su) {
    if (g_rs.finish[0] <= 0) { fe_message("The race was abandoned and does not count."); return; }
    int place[8] = {0};
    for (int i = 0; i < g_nrc && i < 8; i++) place[i] = race_position_of(&g_rs, g_veh, i);
    /* distance (approx): the player's race time at an average 30 m/s */
    float km = g_rs.finish[0] * 30.0f / 1000.0f;
    float pd[20];
    opart_damage_end(&g_veh[0].oc, pd);
    career_race_done(place, g_nrc < 8 ? g_nrc : 8, g_veh[0].oc.damage, pd, km);
}

/* race loading screen as the original (0x4a4b40): the era picture with the LOADING band (tools/fe_data.py
   build_loading -> fe/load/era<k>.img; Evolution shows its era, other modes era 0) and the progress bar (x 302,
   y 467 at 640x480, 6 high, 12.4 px per tenth, 0xffbb00). load_race steps it via load_progress. */
static FeImg g_load_img;
static int g_load_fb = -1, g_load_tenth = -1;

static void load_draw(void) {
    int fb = g_load_fb;
    sceGuStart(GU_DIRECT, g_main_list[0]);
    sceGuDrawBufferList(GU_PSM_5650, (void *)(fb * FB_BYTES), BUF_W);
    sceGuClearColor(0xFF000000);
    sceGuClear(GU_COLOR_BUFFER_BIT);
    fe_begin2d();
    if (g_load_img.px) {
        fe_img_draw(&g_load_img, 0, 0, SCR_W, SCR_H, 0xFFFFFFFF);
        int w = (int)(g_load_tenth * 12.4f * SCR_W / 640.0f + 0.5f);
        if (w > 0) fe_rect(302 * SCR_W / 640, 467 * SCR_H / 480, w, 6 * SCR_H / 480 > 3 ? 6 * SCR_H / 480 : 3, 0xFF00BBFFu);
    } else fe_text(2, SCR_W / 2, SCR_H / 2 - 8, "Loading", 0xFFFFFFFF, 1);
    fe_end2d();
    sceGuFinish();
    sceGuSync(0, 0);
    sceDisplaySetFrameBuf(vram_abs(fb * FB_BYTES), BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
}

static void load_progress(int tenth) {
    if (g_load_fb < 0 || tenth == g_load_tenth) return;
    g_load_tenth = tenth < 0 ? 0 : tenth > 10 ? 10 : tenth;
    g_load_fb ^= 1;
    load_draw();
    if (g_lights_test && g_load_tenth == 5) save_bmp("shot_fe_loading.bmp", g_load_fb);   /* autotest check */
}

static void fe_loading_screen(int fb) {
    char rel[64];
    int era = g_race.mode == MODE_EVOLUTION ? career_era_index() : 0;
    snprintf(rel, sizeof(rel), "load/era%d.img", era < 0 || era > 3 ? 0 : era);
    fe_img_free(&g_load_img);
    if (fe_img_load(&g_load_img, rel)) memset(&g_load_img, 0, sizeof(g_load_img));
    g_load_fb = fb;
    g_load_tenth = 0;
    load_draw();
}

static void loading_done(void) {
    fe_img_free(&g_load_img);
    memset(&g_load_img, 0, sizeof(g_load_img));
    g_load_fb = -1;
}

/* ------------------------------------------------------------ menu --------- */
static void menu_draw(const Setup *su, int field, const char *msg) {
    static int fbsel = 0;
    fbsel ^= 1;
    int fb = fbsel;
    uint16_t *px = vram_abs(fb * FB_BYTES);
    for (int i = 0; i < BUF_W * SCR_H; i++) px[i] = 0x2104;
    text_on(fb);
    pspDebugScreenSetXY(0, 1);
    pspDebugScreenSetTextColor(0xFFFFFFFF);
    pspDebugScreenPrintf("  NFS Porsche Unleashed  -  PSP engine skeleton\n\n");
    const char *labels[] = {"Track", "Car", "Opponents", "View dist.", "Media Engine", "Traffic", "Gearbox",
                            "Difficulty"};
    static const char *diff[] = {"beginner", "advanced", "expert"};
    char val[8][48];
    snprintf(val[0], 48, "%s", g_tracks[su->track]);
    snprintf(val[1], 48, "%s", g_cars[su->car]);
    snprintf(val[2], 48, "%d", su->opponents);
    snprintf(val[3], 48, "%.0f m", g_vd_list[su->view]);
    snprintf(val[4], 48, "%s", !su->me ? "off" : me_active() ? "on (running)" : "on (starts with the race)");
    snprintf(val[5], 48, "%d cars", su->traffic);
    snprintf(val[6], 48, "%s", su->manual ? "manual (L/R)" : "automatic");
    snprintf(val[7], 48, "%s", diff[su->difficulty % 3]);
    for (int i = 0; i < 8; i++) {
        pspDebugScreenSetTextColor(i == field ? 0xFF40E0FF : 0xFFC0C0C0);
        pspDebugScreenPrintf("  %s %-12s  < %s >\n", i == field ? ">" : " ", labels[i], val[i]);
    }
    pspDebugScreenSetTextColor(0xFFC0C0C0);
    pspDebugScreenPrintf("\n  X = start   START = quit\n\n");
    pspDebugScreenPrintf("  In race: analog steer, X gas, SQUARE brake/reverse, O handbrake,\n");
    pspDebugScreenPrintf("  TRIANGLE camera, L/R gear down/up (manual), d-pad up/down view distance,\n");
    pspDebugScreenPrintf("  left autopilot, right reset car, SELECT HUD, START menu\n");
    pspDebugScreenPrintf("  Debug HUD (SELECT twice): L frame rate (auto/60/30/off), R ME/CPU\n");
    pspDebugScreenPrintf("\n  Free heap: %d KB\n", heap_free_kb());
    if (msg && msg[0]) {
        pspDebugScreenSetTextColor(0xFF4040FF);
        pspDebugScreenPrintf("\n  %s\n", msg);
    }
    sceDisplayWaitVblankStart();
    sceDisplaySetFrameBuf(px, BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
}

/* HOME button: the system's exit dialog calls this; give a running Media Engine job and the GE a moment to
   finish (a frame is a few ms), then leave to the XMB as the menu's quit does */
static int exit_cb(int a, int b, void *c) {
    (void)a; (void)b; (void)c;
    sceKernelDelayThread(100 * 1000);
    sceKernelExitGame();
    return 0;
}

static int cb_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    int id = sceKernelCreateCallback("exit_cb", exit_cb, NULL);
    sceKernelRegisterExitCallback(id);
    sceKernelSleepThreadCB();
    return 0;
}

int main(int argc, char **argv) {
    /* no FPU traps (the compiler may hoist a guarded division into a branch delay slot); NaNs are caught by the
       game code instead */
    pspFpuSetEnable(0);
    {
        int th = sceKernelCreateThread("cb_thread", cb_thread, 0x11, 0x1000, PSP_THREAD_ATTR_USER, NULL);
        if (th >= 0) sceKernelStartThread(th, 0, NULL);
    }
    scePowerSetClockFrequency(333, 333, 166);
    if (argc > 0) {
        strncpy(g_base, argv[0], sizeof(g_base) - 1);
        char *sl = strrchr(g_base, '/');
        if (sl) sl[1] = 0; else g_base[0] = 0;
    }
    sceCtrlSetSamplingCycle(0);
    sceCtrlSetSamplingMode(PSP_CTRL_MODE_ANALOG);
    for (int i = 0; i < 2; i++) {
        g_scene_list[i] = memalign(64, LIST_WORDS * 4);
        g_vbuf[i] = memalign(64, VBUF_VERTS * sizeof(Vert));
        g_mir_list[i] = memalign(64, MIR_WORDS * 4);
        g_mir_vbuf[i] = memalign(64, MIR_VERTS * sizeof(Vert));
    }
    scene_init();
    video_init();
    audio_start();
    int nmusic = music_init(g_base);
    movie_init(g_base);
    {
        char p[320];
        make_path(p, sizeof(p), "data/sound/sfx.snd");
        audio_sfx_load(p);
        fx_load();
        car_packages_load(g_base);
        car_decal_font_load(g_base);
        char q[320];
        make_path(p, sizeof(p), "data/sound/speech.snd");
        make_path(q, sizeof(q), "data/sound/speech.txt");
        g_speech_n = speech_load(p, q);
    }
    options_apply();
    sceGuSetCallback(GU_CALLBACK_FINISH, ge_finish_cb);
    pspDebugScreenInitEx(vram_abs(0), PSP_DISPLAY_PIXEL_FORMAT_565, 0);
    pspDebugScreenEnableBackColor(0);

    char msg[128] = "";
    if (read_index() || !g_ntracks || !g_ncars) {
        snprintf(msg, sizeof(msg), "data/index.txt missing (%s) - run tools/convert.py first", g_base);
        Setup su0 = {0, 0, 0, 1, 0};
        menu_draw(&su0, -1, msg);
        sceKernelDelayThread(8000000);
        sceKernelExitGame();
        return 0;
    }

    Setup su = {find_name(g_tracks, g_ntracks, "alps"), find_name(g_cars, g_ncars, "993"), 7, 1, 1, 4, 0, 1};
    su.damage = 1;
    su.laps = 3;
    for (int i = 0; i < MAX_CARS; i++) { su.driver[i] = -1; su.part[i] = i; }
    su.title_sid = 18129;
    su.cat[0] = -1;
    AutoCfg at;
    read_autotest(&at);
    if (at.mode == 1 || at.mode == 2) {
        if (at.rearview) g_disp[DISP_REARVIEW] = 1;
        char p[320];
        make_path(p, sizeof(p), "results.txt");
        FILE *res = fopen(p, "w");
        su.car = find_name(g_cars, g_ncars, at.car);
        if (at.car[0] == '#' && fe_init(g_base) == 0 && fg_init(g_base) == 0) {   /* catalogue variants for the 8 racers: "car #52,53,..." (nfs5.car indices) */
            const char *q = at.car + 1;
            for (int i = 0; i < 8; i++) {
                su.cat[i] = atoi(q);
                su.paint[i] = fg_car_colour_rgb(su.cat[i], 0);
                const char *c = strchr(q, ',');
                if (c) q = c + 1;
            }
            su.car = model_index(fg_car_model(su.cat[0]));
            if (su.car < 0) su.car = 0;
        }
        su.difficulty = at.difficulty;
        su.me = 0;
        if (at.me) {
            int r = me_start();
            su.me = r > 0;
            if (res) { fprintf(res, "me_start %d music_tracks %d\n", r, nmusic); fflush(res); }
        }
        int n = at.all_tracks ? g_ntracks : (at.ntr ? at.ntr : 1);
        for (int i = 0; i < n; i++) {
            su.track = at.all_tracks ? i : (at.ntr ? find_name(g_tracks, g_ntracks, at.tracks[i]) : su.track);
            su.opponents = 7;
            su.view = 1;
            su.traffic = at.traffic;
            su.direction = at.direction;
            uint64_t t0 = now_us();
            if (load_race(&su, msg, sizeof(msg))) {
                if (res) fprintf(res, "error %s\n", msg);
                continue;
            }
            if (res) {
                fprintf(res, "load track=%s groups=%d tris_total~%d tex=%d path=%d time=%.1fs heap_free=%dKB road_tris=%d ground_tris=%d walls=%d road_grid=%dKB loop=%d car0=%s sound_banks=%dKB bank0=%d\n", g_track.name,
                        g_track.ngroups, g_track.nverts / 3, g_track.ntex, g_track.npath, (now_us() - t0) * 1e-6,
                        heap_free_kb(), g_road.ntris - g_road.nground, g_road.nground, g_road.nwalls, g_road.bytes / 1024, g_road.loop, g_params[0].name,
                        audio_banks_bytes() / 1024, g_bank[0]);
                fflush(res);
            }
            run_race(&su, &at, res);
        }
        if (res) {
            for (int i = 0; i < g_nrc; i++)
                fprintf(res, "engine car%d bank=%s redline=%.0f peak=%d spl7=%d\n", i, audio_bank_name(g_bank[i]),
                        g_params[i].redline, audio_engine_peak(i, 0), audio_engine_spl(i, 7));
            fprintf(res, "done\n"); fclose(res);
        }
        audio_stop();
        sceKernelExitGame();
        return 0;
    }

    /* the front end: the original layouts */
    FILE *fres = NULL;
    if (at.mode == 3) { char rp[320]; make_path(rp, sizeof(rp), "results.txt"); fres = fopen(rp, "w"); }
    int fe_e = fe_init(g_base), fg_e = fe_e ? 0 : fg_init(g_base);
    if (fres) { fprintf(fres, "fe_init %d fg_init %d speech %d\n", fe_e, fg_e, g_speech_n); fflush(fres); }
    if (fe_e || fg_e) {
        snprintf(msg, sizeof(msg), "data/fe missing or incomplete - run tools/fe_data.py");
        Setup su0 = {0, 0, 0, 1, 0};
        menu_draw(&su0, -1, msg);
        sceKernelDelayThread(8000000);
        sceKernelExitGame();
        return 0;
    }
    const char *keys = at.mode == 3 ? at.keys : NULL;
    g_osk_off = keys != NULL;
    if (!at.mode || at.intro) {   /* the intro films (0x5d99bc earts-av, 0x5d998c inPC-av); any button skips */
        static const char *const films[2] = {"EArts-av", "inPC-av"};
        int fbi = 0;
        for (int k = 0; k < 2; k++) {
            { int oe = movie_open(films[k], 1, 0); if (fres) { fprintf(fres, "movie_open %s %d%c", films[k], oe, 10); fflush(fres); } if (oe) continue; }
            unsigned prev = 0xFFFFFFFF;
            int frames = 0, dbg_it = 0;
            for (;;) {
                SceCtrlData pad;
                sceCtrlReadBufferPositive(&pad, 1);
                unsigned pr = pad.Buttons & ~prev;
                prev = pad.Buttons;
                if (pr & (PSP_CTRL_CROSS | PSP_CTRL_START | PSP_CTRL_CIRCLE)) break;
                if (!movie_update()) break;
                if (fres && keys && (++dbg_it % 120) == 1) { char mb[200]; movie_debug(mb, sizeof(mb)); fprintf(fres, "movie %s %s%c", films[k], mb, 10); fflush(fres); }
                if (keys && at.intro && k == 1 && ++frames == 1500) save_bmp("shot_intro.bmp", fbi);
                fbi ^= 1;
                sceGuStart(GU_DIRECT, g_main_list[0]);
                sceGuDrawBufferList(GU_PSM_5650, (void *)(fbi * FB_BYTES), BUF_W);
                sceGuClearColor(0xFF000000);
                sceGuClear(GU_COLOR_BUFFER_BIT);
                fe_begin2d();
                movie_draw_wide();
                fe_end2d();
                sceGuFinish();
                sceGuSync(0, 0);
                sceDisplayWaitVblankStart();
                sceDisplaySetFrameBuf(vram_abs(fbi * FB_BYTES), BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
            }
            if (fres) { int f, l, d; movie_stats(&f, &l, &d); fprintf(fres, "intro %s frames=%d late=%d decode_us=%d\n", films[k], f, l, d); fflush(fres); }
            movie_close();
        }
    }
    fe_reset("GameSetup");
    music_play("menu");
    if (keys && at.profile[0]) career_autoload(at.profile);
    if (!keys || at.startup) career_startup();
    if (keys && at.fescreen[0]) fe_goto(at.fescreen);
    if (keys && at.roof) g_race.roof = 1;
    if (at.rearview) g_disp[DISP_REARVIEW] = 1;   /* also bench/shots */
    if (keys && at.idle) g_fe_idle = 1;
    if (at.camlog && !g_camlog) {
        char cp[320];
        make_path(cp, sizeof(cp), "camlog.txt");
        g_camlog = fopen(cp, "w");
    }
    if (keys && at.fetrack[0])
        for (int i = 0; i < fg_ntrks(); i++) if (!strcasecmp(fg_trk_name(i), at.fetrack)) g_race.track = i;
    if (keys && at.felaps) g_race.laps = at.felaps;
    if (keys && at.fekoopp) g_race.ko_opponents = at.fekoopp;
    for (int k = 0; keys && at.fetrack[0] && k < 8; k++) { g_race.ko[k].track = g_race.track; g_race.ko[k].laps = at.felaps ? at.felaps : 1; }
    int kpos = 0, kwait = 30, nshot = 0;
    unsigned int old = PSP_CTRL_CROSS;
    int fb = 0;
    /* screen sweep (autotest fescreens 1): fescreens.txt lists screen names, each shown for 50 frames */
    char *scr_list = NULL, *scr_next = NULL, scr_cur[32] = "";
    int scr_wait = 0;
    if (keys && at.fescreens) {
        char sp[320];
        make_path(sp, sizeof(sp), "fescreens.txt");
        FILE *sf = fopen(sp, "rb");
        if (sf) {
            fseek(sf, 0, SEEK_END); int sn = ftell(sf); fseek(sf, 0, SEEK_SET);
            scr_list = malloc(sn + 1);
            if (scr_list) { sn = fread(scr_list, 1, sn, sf); scr_list[sn] = 0; scr_next = scr_list; }
            fclose(sf);
        }
    }
    for (;;) {
        SceCtrlData pad;
        sceCtrlReadBufferPositive(&pad, 1);
        if (scr_next) {   /* screen sweep: no input; shoot the shown screen, then open the next */
            pad.Buttons = 0;
            if (scr_wait > 0) scr_wait--;
            else {
                if (scr_cur[0]) { char nm[48]; snprintf(nm, sizeof(nm), "shot_s_%s.bmp", scr_cur); save_bmp(nm, fb); }
                while (*scr_next == '\r' || *scr_next == '\n' || *scr_next == ' ') scr_next++;
                if (!*scr_next) break;
                int l = strcspn(scr_next, "\r\n ");
                snprintf(scr_cur, sizeof(scr_cur), "%.*s", l < 31 ? l : 31, scr_next);
                scr_next += l;
                fe_reset(scr_cur);
                if (fres) { fprintf(fres, "screen %s focus %s\n", fe_screen(), fe_focus_info()); fflush(fres); }
                scr_wait = 50;
            }
        } else if (keys) {   /* scripted input: one key every 10 frames */
            pad.Buttons = 0;
            if (kwait > 0) kwait--;
            else if (!keys[kpos]) break;
            else {
                static const struct { char k; unsigned b; } km[] = {{'U', PSP_CTRL_UP}, {'D', PSP_CTRL_DOWN},
                    {'L', PSP_CTRL_LEFT}, {'R', PSP_CTRL_RIGHT}, {'X', PSP_CTRL_CROSS}, {'O', PSP_CTRL_CIRCLE},
                    {'S', PSP_CTRL_START}, {'T', PSP_CTRL_TRIANGLE}, {'[', PSP_CTRL_LTRIGGER}, {']', PSP_CTRL_RTRIGGER}};
                char k = keys[kpos++];
                for (unsigned i = 0; i < sizeof(km) / sizeof(km[0]); i++) if (km[i].k == k) pad.Buttons = km[i].b;
                if (k == 'P') { char nm[32]; snprintf(nm, sizeof(nm), "shot_fe%02d.bmp", nshot++); save_bmp(nm, fb); }
                kwait = k == 'W' ? 60 : 10;
            }
        }
        unsigned int pressed = pad.Buttons & ~old;
        old = pad.Buttons;
#ifndef NFS5_RELEASE
        if (pressed & PSP_CTRL_SELECT) user_shot(fb);
#endif
        int act = fe_update(pad.Buttons, pressed);
        if (fres && pressed) { extern int g_room_row[2]; fprintf(fres, "key %x screen %s act %d focus %s row %d/%d\n", pressed, fe_screen(), act, fe_focus_info(), g_room_row[0], g_room_row[1]); fflush(fres); }
        if (fres && pressed && movie_name()[0]) { char mb[200]; movie_debug(mb, sizeof(mb)); fprintf(fres, "film %s %s\n", movie_name(), mb); fflush(fres); }
        if (act == FE_QUIT) break;
        if (act == FE_REPLAY || act == FE_RACE) movie_close();   /* the film buffers go before a race loads */
        if (act == FE_REPLAY) {   /* load replay: the race's setup from the file, then the viewer */
            extern char g_replay_path[];
            fe_loading_screen(fb ^= 1);
            int e = replay_load(g_replay_path, &g_rph, sizeof(g_rph));
            if (e) snprintf(msg, sizeof(msg), "The replay could not be loaded (%d).", e);
            else {
                su = g_rph.su;
                su.me = keys ? at.me : 1;
                e = load_race(&su, msg, sizeof(msg));
                loading_done();
                if (!e && g_nrc + g_ntr != replay_ncars()) { snprintf(msg, sizeof(msg), "The replay does not match its race."); e = -1; }
                if (!e) {
                    if (su.me && !me_active() && me_start() <= 0) su.me = 0;
                    AutoCfg free_run;
                    memset(&free_run, 0, sizeof(free_run));
                    g_felog = fres;
                    g_rp_only = 1;
                    if (keys) { g_fe_auto_frames = at.seconds * 60; g_fe_force = 0; free_run.music = 1; }
                    run_race(&su, &free_run, NULL);
                    g_rp_only = 0;
                    replay_free();
                    if (fres) { fprintf(fres, "replay viewed %s%c", g_replay_path, 10); fflush(fres); }
                }
            }
            if (e) { replay_free(); fe_message(msg); }
            music_play("menu");
            old = 0xFFFFFFFF;
            continue;
        }
        if (act == FE_RACE) {
            if (g_race.mode == MODE_KNOCKOUT && !g_ko.active) {   /* a new knockout series */
                int cars[8], paints[8];
                fg_seed((uint32_t)now_us());
                fg_pick_opponents(g_race.ko_opponents, cars, paints);
                memset(&g_ko, 0, sizeof(g_ko));
                g_ko.active = 1;
                g_ko.n = g_race.ko_opponents + 1;
                g_ko.cat[0] = g_race.car;
                g_ko.paint[0] = g_race.colour;
                g_ko.driver[0] = -1;
                for (int i = 1; i < g_ko.n; i++) { g_ko.cat[i] = cars[i - 1]; g_ko.paint[i] = paints[i - 1]; g_ko.driver[i] = -1; }
            }
            fe_race_setup(&su);
            if (keys) su.me = at.me;   /* PPSSPP has no Media Engine */
            if (fres) { fprintf(fres, "setup track=%d car=%d opp=%d cat0=%d cat1=%d\n", su.track, su.car, su.opponents, su.cat[0], su.cat[1]); fflush(fres); }
            fe_loading_screen(fb ^= 1);
            int lr = load_race(&su, msg, sizeof(msg));
            loading_done();
            if (fres) { fprintf(fres, "load %d %s models=%d cars=%d memhog=%d heap_free=%dKB\n", lr, lr ? msg : "", g_nmodels, lr ? 0 : g_nrc + g_ntr, g_at_memhog, heap_free_kb()); fflush(fres); }
            if (lr == 0) {
                if (su.me && !me_active()) {
                    int r = me_start();
                    if (r <= 0) su.me = 0;
                }
                AutoCfg free_run;
                memset(&free_run, 0, sizeof(free_run));
                g_felog = fres;
                if (keys) { g_fe_auto_frames = at.seconds * 60; g_fe_force = at.feforce; g_fe_replay = at.fereplay; free_run.music = 1; }
                run_race(&su, &free_run, NULL);
                replay_free();   /* the recording ends with the session ("save replay" is in the summary) */
                if (g_race.mode == MODE_KNOCKOUT && g_ko.active) ko_after_race(&su);
                if (g_race.mode == MODE_EVOLUTION && !su.testdrive) career_after_race(&su);
                if (g_race.mode == MODE_FACTORY && su.mission > 0)
                    factory_race_done(g_rs.finish[0] > 0, race_position_of(&g_rs, g_veh, 0), g_rs.finish[0], g_ms.cones,
                                      g_veh[0].oc.damage);
                if (fres && g_race.mode == MODE_FACTORY) { fprintf(fres, "%s screen=%s\n", factory_last_result(), fe_screen()); fflush(fres); }
                if (fres) {
                    fprintf(fres, "race track=%s car=%s opponents=%d traffic=%d cops=%d\n", g_tracks[su.track], g_cars[su.car], su.opponents, g_ntr, g_ncop);
                    for (int i = 0; i < g_nrc + g_ntr; i++)   /* engine bank and .spl per car (pitch scale, bin scale, levels) */
                        fprintf(fres, "engine car%d bank=%s peak=%d redline=%.0f spl=%d,%d,%d,%d,%d heap_kb_banks=%d\n", i, audio_bank_name(g_bank[i]), audio_engine_peak(i, 1), g_params[i].redline,
                                audio_engine_spl(i, 8), audio_engine_spl(i, 9), audio_engine_spl(i, 0), audio_engine_spl(i, 2), audio_engine_spl(i, 7),
                                audio_banks_bytes() / 1024);
                    fflush(fres);
                }
                if (g_me_msg[0]) { snprintf(msg, sizeof(msg), "%s (see me_error.txt)", g_me_msg); g_me_msg[0] = 0; fe_message(msg); }
            } else fe_message(msg);
            music_play("menu");
            old = 0xFFFFFFFF;
            continue;
        }
        fb ^= 1;
        sceGuStart(GU_DIRECT, g_main_list[0]);
        sceGuDrawBufferList(GU_PSM_5650, (void *)(fb * FB_BYTES), BUF_W);
        sceGuClearColor(0xFF000000);
        sceGuClear(GU_COLOR_BUFFER_BIT);
        fe_draw();
        sceGuFinish();
        sceGuSync(0, 0);
        sceDisplayWaitVblankStart();
        sceDisplaySetFrameBuf(vram_abs(fb * FB_BYTES), BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
        g_fe_fb = fb;   /* the on-screen keyboard draws over this frame */
    }
    if (fres) { fprintf(fres, "done\n"); fclose(fres); }
    sceKernelExitGame();
    return 0;
}
