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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include "engine.h"
#include "me.h"
#include "game.h"
#include "fe.h"
#include "fe_game.h"
#include "race.h"
#include "mission.h"
#include "replay.h"
#include "car3d.h"
#include "cockpit.h"
#include "factory.h"

PSP_MODULE_INFO("NFS5PSP", 0, 1, 0);
PSP_MAIN_THREAD_ATTR(PSP_THREAD_ATTR_USER | PSP_THREAD_ATTR_VFPU);
PSP_HEAP_SIZE_KB(-1024);

#define BUF_W 512
#define FB_BYTES (BUF_W * SCR_H * 2)
#define NFB 3
#define LIST_WORDS (192 * 1024)
#define VBUF_VERTS (24 * 1024)
#define NEAR_Z 0.5f
#define PHYS_HZ 64   /* Sched_Step: the original's fixed step */

static uint32_t __attribute__((aligned(64))) g_main_list[2][16 * 1024];
static uint32_t *g_scene_list[2];
static Vert *g_vbuf[2];
/* rear view mirror (Display.RearView): a second, small scene looking backward from the player's car, built on the
   main CPU after the Media Engine's job (the scene builder's work arrays are shared) */
#define MIR_WORDS (48 * 1024)
#define MIR_VERTS (8 * 1024)
#define MIR_X 160
#define MIR_Y 4
#define MIR_W 160
#define MIR_H 44
#define MIR_FOVY 22.0f
static uint32_t *g_mir_list[2];
static Vert *g_mir_vbuf[2];
static float g_mir_view[2][16];
static int g_mir_on[2];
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

/* ------------------------------------------------------------ race --------- */
static Track g_track;
static CarModel g_models[MAX_CARS];
static int g_nmodels;
static uint32_t __attribute__((aligned(64))) g_cluts[MAX_CARS][256];
static uint32_t __attribute__((aligned(64))) g_icluts[MAX_CARS][256];   /* interior colour */

typedef struct {
    int track, car, opponents, view, me, traffic, manual, difficulty;
    int cat[MAX_CARS];        /* front end: nfs5.car index per racer (-1: g_cars model of `car`) */
    uint32_t paint[MAX_CARS]; /* body colour per racer (R | G << 8 | B << 16) */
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
} Setup;
static const float g_vd_list[] = {300, 500, 800, 1200};

static CarParams g_params[MAX_CARS];
static int g_bank[MAX_CARS];   /* engine sound bank per car */

/* data/sound/cars.txt: "<car> <bank>" -> load the bank of a car */
static int load_car_sound(const char *car) {
    char p[320], line[96], bank[32] = "";
    snprintf(p, sizeof(p), "%sdata/sound/cars.txt", g_base);
    FILE *f = fopen(p, "r");
    if (!f) return -10;
    while (fgets(line, sizeof(line), f)) {
        char c[48], b[32];
        if (sscanf(line, "%47s %31s", c, b) == 2 && !strcmp(c, car)) { strcpy(bank, b); break; }
    }
    fclose(f);
    if (!bank[0]) return -11;
    snprintf(p, sizeof(p), "%sdata/sound/%s.snd", g_base, bank);
    return audio_bank_load(p, bank);
}
static Vehicle g_veh[MAX_CARS];
static Race g_rs;              /* race session of a front-end race */
static AiDriver g_ai[MAX_CARS];
static CarDamage g_dmg[MAX_CARS];
#define DMG_VERTS_PER_FRAME 2500   /* deformed vertices rebuilt per frame (a car has ~9k in LOD 0/1) */
static RoadGrid g_road;
static int g_nrc;          /* racers: vehicles 0 .. g_nrc-1 */
static char g_me_msg[64];  /* set when the ME watchdog fired */
static int g_ntr;          /* traffic: vehicles g_nrc .. g_nrc+g_ntr-1 */

/* traffic spread over the track, alternating direction (oncoming on the other side of the centre line) */
static void place_traffic(void) {
    int np = g_track.npath;
    for (int k = 0; k < g_ntr; k++) {
        Vehicle *v = &g_veh[g_nrc + k];
        int dir = (k & 1) ? -1 : 1;
        int slice = 45 + (int)((float)(k + 1) / (g_ntr + 1) * (np - 70));
        v->dir = dir;
        v->laps = 0;
        vehicle_place(v, &g_track, &g_road, slice, dir > 0 ? -2.6f : 2.6f);
        AiDriver *a = &g_ai[g_nrc + k];
        a->cruise = 16.0f + 2.5f * (k % 4);   /* 58 .. 85 km/h */
        a->lane_now = dir > 0 ? -2.6f : 2.6f;
    }
}
static int g_clip = 1, g_hud = 2, g_autopilot = 1, g_view = 1;
static float g_cam[3];
static int g_cam_valid;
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
        vehicle_place_grid(&g_veh[i], &g_track, start, n, n - i);
        g_ai[i].lane_now = g_veh[i].lat;
    }
    vehicles_race_start(g_veh, n);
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

static int load_race(const Setup *su, char *err, int errn) {
    car3d_free();   /* the front end's preview car */
    g_roof_down = su->cat[0] >= 0 && g_race.roof && fg_car_has(su->cat[0], "Car.Roof");
    char p[320];
    audio_banks_free();
    road_free(&g_road);
    track_free(&g_track);
    for (int i = 0; i < MAX_CARS; i++) damage_free(&g_dmg[i]);
    for (int i = 0; i < g_nmodels; i++) car_free(&g_models[i]);
    g_nmodels = 0;
    hud_setup(su->cat[0] >= 0 ? fg_car(su->cat[0]) : NULL, 0, 0);
    snprintf(p, sizeof(p), "%sdata/tracks/%s.trk", g_base, g_tracks[su->track]);
    int e = track_load(&g_track, p);
    if (e) { snprintf(err, errn, "Track %s: error %d", g_tracks[su->track], e); return -1; }
    mission_clear(&g_ms);
    g_free_roam = su->scene > 0;
    if (su->scene > 0) {   /* before anything keeps pointers into the track: mission_load grows it */
        snprintf(p, sizeof(p), "%sdata/tracks/%s_st%d.scn", g_base, g_tracks[su->track], su->scene);
        e = mission_load(&g_ms, &g_track, p);
        if (e) { snprintf(err, errn, "Scenario %s: error %d", p, e); return -1; }
    }
    snprintf(p, sizeof(p), "%sdata/tracks/%s_cameras.scn", g_base, g_tracks[su->track]);
    tvcam_load(p);   /* replay TV cameras (none: chase camera) */
    snprintf(p, sizeof(p), "%sdata/tracks/%s.col", g_base, g_tracks[su->track]);
    e = physics_load_track(p, !strcmp(g_tracks[su->track], "autobahn"));
    if (e) { snprintf(err, errn, "Track %s: collision error %d", g_tracks[su->track], e); return -1; }
    {
        char per[320];
        g_mirror = g_hud_mirror = (su->direction & 2) != 0;
        snprintf(p, sizeof(p), "%sdata/tracks/%s%s.ai", g_base, g_tracks[su->track], (su->direction & 1) ? "_b" : "");
        snprintf(per, sizeof(per), "%sdata/ai/drivers.per", g_base);
        e = physics_load_ai(p, per);
        if (e) { snprintf(err, errn, "Track %s: AI data error %d", g_tracks[su->track], e); return -1; }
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
        }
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
        e = car_load(&g_models[g_nmodels], p);
        if (e) { snprintf(err, errn, "Car %s: error %d", g_cars[names[i]], e); return -1; }
        CarModel *m = &g_models[g_nmodels];
        int cat = i < g_nrc && su->cat[0] >= 0 ? su->cat[i] : -1;
        g_car_rgb[i] = cat >= 0 ? su->paint[i] : m->paints[i % (m->npaints ? m->npaints : 1)];
        car_make_clut(m, g_car_rgb[i], g_cluts[g_nmodels]);
        car_make_iclut(m, cat >= 0 ? fg_car_interior_rgb(cat, i == 0 ? g_player_interior : 0) : 0x707070,
                       g_icluts[g_nmodels]);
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
            g_bank[i] = audio_bank_load(bank, (const char *)fg_car(cat) + 0x179);
            if (g_bank[i] < 0) g_bank[i] = load_car_sound(g_cars[names[i]]);
        } else {
            snprintf(p, sizeof(p), "%sdata/cars/%s.sim", g_base, g_cars[names[i]]);
            car_params_load(&g_params[i], p, NULL, i == 0 ? su->manual : 0, i == 0 && su->has_tune ? su->tune : NULL);
            g_bank[i] = load_car_sound(g_cars[names[i]]);
        }
        memset(&g_veh[i], 0, sizeof(g_veh[i]));
        g_veh[i].p = &g_params[i];
        car_wheels_from_model(m, g_veh[i].wg);
        load_driver_cam(i, g_cars[names[i]], cat >= 0 ? fg_car_style(cat) : 0);
        g_nmodels++;
    }
    e = road_build(&g_road, &g_track);
    if (e) { snprintf(err, errn, "Track %s: road grid error %d", g_tracks[su->track], e); return -1; }
    vehicles_ai_setup(g_veh, g_nrc, su->difficulty, su->driver);
    g_odamage = su->damage;
    place_grid(-1, g_nrc);
    place_mission(g_nrc);
    place_traffic();
    start_damage(su);
    g_view = su->view;
    return 0;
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
    int camlog;         /* write camlog.txt: the player's pose and the camera of every frame */
    char profile[16];   /* mode fe: load this Evolution profile first */
    char fescreen[32];  /* mode fe: open this screen first (test of a screen without a key path) */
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
        else if (!strncmp(line, "profile ", 8)) strncpy(a->profile, line + 8, 15);
        else if (!strncmp(line, "roof ", 5)) a->roof = atoi(line + 5);
        else if (!strncmp(line, "rearview ", 9)) a->rearview = atoi(line + 9);
        else if (!strncmp(line, "idle ", 5)) a->idle = atoi(line + 5);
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

/* player input -> vehicle 0 (or the AI when the autopilot drives) */
static void player_input(const SceCtrlData *pad, Vehicle *v) {
    float ax = (pad->Lx - 128) / 128.0f, ay = (pad->Ly - 128) / 128.0f;
    if (fabsf(ax) < 0.15f) ax = 0;
    if (fabsf(ay) < 0.25f) ay = 0;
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
static float g_ocam_ofs[3];   /* +0x08 smoothed eye offset (world) */
static float g_ocam_settle;   /* +0xc1: 50 steps with the fixed 0.1 lag after a camera change */
static int g_ocam_mode = -1, g_ocam_car = -1;

/* ---- car shadows: port of R3DCar_DrawShadow 0x43b820 / 0x43b220 / 0x43b5b0 ----
   The original lays the SHAD texture of Render/common.fsh (black, alpha 136, a 1-pixel softer rim) over the
   footprint of the collision box (half extents x and z about the car's position, along its axes). Near cars get
   an n x n grid whose vertices sit on the ground below them, n = 6 - int(d^2 / 100) with d the distance to the
   camera (at least 1: beyond ~24 m only the four corners). Ours: untextured, vertex alpha 136 (passes the alpha
   test > 128), lifted a little against the 16-bit depth buffer. */
#define SHADOW_N 6
static Vert g_shadow_v[2][MAX_CARS * SHADOW_N * SHADOW_N * 6];

static void build_shadows(SceneIn *in, int b, int ncars, int hide, const float *eye) {
    in->shadow_v = g_shadow_v[b];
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
        int n = SHADOW_N - (int)(d2 * 0.01f);
        if (n > SHADOW_N) n = SHADOW_N;
        if (n < 1) n = 1;
        float lift = 0.03f + sqrtf(d2) * 0.002f;
        float fallback = P[1] - v->p->half[1];
        float gy[SHADOW_N + 1][SHADOW_N + 1][3];
        int any = 0;
        for (int r = 0; r <= n; r++)
            for (int c = 0; c <= n; c++) {
                float a = (2.0f * c / n - 1.0f) * hx, f = (2.0f * r / n - 1.0f) * hz;
                float x = P[0] + R[0] * a + F[0] * f, z = P[2] + R[2] * a + F[2] * f;
                float y0 = P[1] + R[1] * a + F[1] * f, h, gn[3];
                if (road_ground(&g_road, x, y0 + 1.0f, z, &h, gn, NULL) && h > y0 - 1.5f) any = 1;
                else h = fallback;
                gy[r][c][0] = x; gy[r][c][1] = h + lift; gy[r][c][2] = z;
            }
        if (!any) continue;   /* airborne above nothing / off the collision world */
        Group *g = &in->shadow_g[in->nshadow++];
        g->first = (uint32_t)(w - g_shadow_v[b]);
        g->cx = P[0]; g->cy = P[1]; g->cz = P[2];
        g->r = sqrtf(hx * hx + hz * hz) + 0.5f;
        g->tex = -1; g->flags = 0; g->pad = 0;
        const uint32_t col = 0x88000000u;
        for (int r = 0; r < n; r++)
            for (int c = 0; c < n; c++) {
                const float *q[4] = {gy[r][c], gy[r][c + 1], gy[r + 1][c + 1], gy[r + 1][c]};
                static const int ord[6] = {0, 1, 2, 0, 2, 3};
                for (int k = 0; k < 6; k++) {
                    const float *s = q[ord[k]];
                    w->u = 0; w->v = 0; w->c = col; w->x = s[0]; w->y = s[1]; w->z = s[2];
                    w++;
                }
            }
        g->count = (uint32_t)(w - g_shadow_v[b]) - g->first;
    }
}

static float cam_rate(float k, float dt) { return 1.0f - powf(1.0f - k, dt * 64.0f); }

static void camera(int i, int mode, float dt, float *eye, float *at, float *up) {
    const Vehicle *v = &g_veh[i];
    float ax[3][3], c[3];
    const float (*src)[3] = v->rax[1][1] > 0.1f ? v->rax : v->cax[1][1] > 0.1f ? v->cax : NULL;
    if (src) memcpy(ax, src, sizeof(ax));
    else {
        float s0 = sinf(v->yaw), c0 = cosf(v->yaw);
        float d[3][3] = {{c0, 0, -s0}, {0, 1, 0}, {s0, 0, c0}};
        memcpy(ax, d, sizeof(ax));
    }
    const float base[3] = {v->px, v->py, v->pz};
    for (int a = 0; a < 3; a++) c[a] = base[a] + v->p->half[1] * ax[1][a];
    float R[3] = {-ax[0][0], -ax[0][1], -ax[0][2]}, *U = ax[1], *F = ax[2];
#define XF(o, a) ((o)[0] * R[a] + (o)[1] * U[a] + (o)[2] * F[a])
    up[0] = 0; up[1] = 1; up[2] = 0;
    if (mode >= 8 && (mode != g_ocam_mode || i != g_ocam_car)) { g_cam_valid = 0; g_ocam_mode = mode; g_ocam_car = i; }
    if (mode <= 7 && (mode != g_ocam_mode || i != g_ocam_car || !g_cam_valid)) {   /* Camera_Set: offset -4 F, settle */
        for (int a = 0; a < 3; a++) g_ocam_ofs[a] = -4.0f * F[a];
        if (mode <= 1) {   /* the snap 0x4618b0 for the in-car views */
            const float *row = mode == 1 ? g_dcam[i] : CAM_OFS[0];
            for (int a = 0; a < 3; a++) g_ocam_ofs[a] = XF(row, a);
        }
        g_ocam_settle = 50.0f / 64.0f;
        g_ocam_mode = mode;
        g_ocam_car = i;
        g_cam_valid = 1;
    }
    if (mode == 0 || mode == 1) {
        const float *row = mode == 1 ? g_dcam[i] : CAM_OFS[0];
        float pr = mode == 1 ? g_dcam[i][3] * 3.14159265f / 180.0f : 0, cp = cosf(pr), sp = sinf(pr);
        float t[3];
        for (int a = 0; a < 3; a++) t[a] = XF(row, a);
        if (mode == 1) {
            float kxy = cam_rate(0.2f, dt), kz = cam_rate(0.5f, dt);
            g_ocam_ofs[0] += (t[0] - g_ocam_ofs[0]) * kxy;
            g_ocam_ofs[1] += (t[1] - g_ocam_ofs[1]) * kxy;
            g_ocam_ofs[2] += (t[2] - g_ocam_ofs[2]) * kz;
        } else memcpy(g_ocam_ofs, t, sizeof(t));
        for (int a = 0; a < 3; a++) {
            eye[a] = c[a] + g_ocam_ofs[a];
            float f = F[a] * cp - U[a] * sp;   /* drivercamrot x: rotate_x 0x5563d0 */
            at[a] = eye[a] + f * 20.0f;
            up[a] = U[a] * cp + F[a] * sp;
        }
        return;
    }
    if (mode >= 2 && mode <= 7) {
        int heli = mode >= 5, var = heli ? mode - 5 : mode - 2;
        float row[3] = {CAM_OFS[mode][0], CAM_OFS[mode][1], CAM_OFS[mode][2]};
        float local[3] = {row[0], row[1], heli ? row[2] : row[2] - v->p->half[2]};
        /* ground speed: max(|vf|, |vl|) + 0.25 min(|vf|, |vl|) */
        const OCar *oc = &v->oc;
        float vf = fabsf(oc->vel[0] * oc->ax[2][0] + oc->vel[1] * oc->ax[2][1] + oc->vel[2] * oc->ax[2][2]);
        float vl = fabsf(oc->vel[0] * oc->ax[0][0] + oc->vel[1] * oc->ax[0][1] + oc->vel[2] * oc->ax[0][2]);
        float gs = vl <= vf ? vf + vl * 0.25f : vf * 0.25f + vl;
        float k = 0.1f, ky = 0.05f;
        if (var) {
            float kmax = var == 2 ? 0.05f : 0.1f, sv = gs / 900.0f;
            if (sv > kmax) sv = kmax;
            k = sv < 0.02f ? 0.02f : sv;
        }
        if (heli) { float pull = gs * 0.05f; local[2] = row[2] - (pull <= 2 ? pull : 2); }
        /* slope from the centre line 3 slices (18 m) ahead (nodes: TrackNodes_Step) */
        if (var && g_track.npath > 4) {
            int n0 = v->path_idx < 0 ? 0 : v->path_idx >= g_track.npath ? g_track.npath - 1 : v->path_idx;
            int n1 = n0 + (g_oai_reverse ? -3 : 3);
            if (n1 < 0) n1 = 0;
            if (n1 >= g_track.npath) n1 = g_track.npath - 1;
            float sl = (g_track.path[n1].y - g_track.path[n0].y) * (heli ? 0.5f : 1.0f / 3.0f);
            float lo = heli ? (var == 1 ? 0.25f : -0.75f) : (var == 1 ? 0.25f : -0.25f);
            float hi = heli ? (var == 1 ? 1.25f : 3.0f) : (var == 1 ? 1.0f : 2.0f);
            local[1] += sl < lo ? lo : sl > hi ? hi : sl;
        }
        float t[3];
        for (int a = 0; a < 3; a++) t[a] = XF(local, a);
        int settling = g_ocam_settle > 0;
        if (settling) { k = 0.1f; ky = 0.1f; g_ocam_settle -= dt; }
        float kh = cam_rate(k, dt), kv = cam_rate(ky, dt);
        g_ocam_ofs[0] += (t[0] - g_ocam_ofs[0]) * kh;
        g_ocam_ofs[1] += (t[1] - g_ocam_ofs[1]) * kv;
        g_ocam_ofs[2] += (t[2] - g_ocam_ofs[2]) * kh;
        if (!settling) {
            float mind = heli ? 6.32f : 4.94f;
            float l = sqrtf(g_ocam_ofs[0] * g_ocam_ofs[0] + g_ocam_ofs[1] * g_ocam_ofs[1] + g_ocam_ofs[2] * g_ocam_ofs[2]);
            if (l > 1e-4f && l < mind) for (int a = 0; a < 3; a++) g_ocam_ofs[a] *= mind / l;
        }
        for (int a = 0; a < 3; a++) eye[a] = c[a] + g_ocam_ofs[a];
        /* keep the camera out of walls and hills (the original's view corrections 0x4649e0/0x464330 are not
           ported): pull it towards the car in front of the first wall, then above the ground */
        float piv[3] = {c[0], c[1] + 0.6f, c[2]};
        float tr = road_ray(&g_road, piv, eye);
        if (tr < 1.0f) {
            float len = sqrtf((eye[0] - piv[0]) * (eye[0] - piv[0]) + (eye[2] - piv[2]) * (eye[2] - piv[2]));
            float f = len > 0.5f ? tr - 0.5f / len : 0;
            if (f < 0.1f) f = 0.1f;
            for (int a = 0; a < 3; a++) eye[a] = piv[a] + (eye[a] - piv[a]) * f;
        }
        float gh, gn[3];
        if (road_ground(&g_road, eye[0], eye[1] + 0.5f, eye[2], &gh, gn, NULL) && eye[1] < gh + 0.6f) eye[1] = gh + 0.6f;
        /* Camera_LookAt: forward = (car - eye) / 4 + lift */
        float lift = mode <= 4 ? 0.325f : 0.4f;
        float fw[3] = {(c[0] - eye[0]) * 0.25f, (c[1] - eye[1]) * 0.25f + lift, (c[2] - eye[2]) * 0.25f};
        for (int a = 0; a < 3; a++) at[a] = eye[a] + fw[a];
        return;
    }
#undef XF
    if (mode < 0 || mode >= CAM_NMODES) mode = 2;
    const float *o = CAM_OFS[mode];
    float sy = sinf(v->yaw), cy = cosf(v->yaw);   /* heading: forward (sy, 0, cy), right (-cy, 0, sy) in render space */
    float target[3] = {c[0] + o[0] * -cy + o[2] * sy, c[1] + o[1], c[2] + o[0] * sy + o[2] * cy};
    float dist = sqrtf(o[0] * o[0] + o[2] * o[2]);
    if (mode == 9) {   /* ShotgunCam3: ahead of the car, looking back at it */
        memcpy(eye, target, sizeof(target));
        at[0] = c[0]; at[1] = c[1] + 0.3f; at[2] = c[2];
        g_cam_valid = 0;
        return;
    }
    float k = dt * 7.0f;
    if (k > 1 || !g_cam_valid) k = 1;
    for (int a = 0; a < 3; a++) g_cam[a] += (target[a] - g_cam[a]) * k;
    /* keep the distance (the lag would otherwise stretch the camera at speed) */
    float dx = g_cam[0] - c[0], dz = g_cam[2] - c[2], l = sqrtf(dx * dx + dz * dz);
    if (l > 1e-3f && dist > 0.1f) { g_cam[0] = c[0] + dx / l * dist; g_cam[2] = c[2] + dz / l * dist; }
    g_cam_valid = 1;
    memcpy(eye, g_cam, sizeof(g_cam));
    /* keep the camera out of walls and hills: pull it towards the car in front of the first wall, then above
       the ground (the smoothed position g_cam is kept, so it glides back once the view is free) */
    float piv[3] = {c[0], c[1] + 0.6f, c[2]};
    float t = road_ray(&g_road, piv, eye);
    if (t < 1.0f) {
        float len = sqrtf((eye[0] - piv[0]) * (eye[0] - piv[0]) + (eye[2] - piv[2]) * (eye[2] - piv[2]));
        float f = len > 0.5f ? t - 0.5f / len : 0;
        if (f < 0.1f) f = 0.1f;
        for (int a = 0; a < 3; a++) eye[a] = piv[a] + (eye[a] - piv[a]) * f;
    }
    float gh, gn[3];
    if (road_ground(&g_road, eye[0], eye[1] + 0.5f, eye[2], &gh, gn, NULL) && eye[1] < gh + 0.6f) eye[1] = gh + 0.6f;
    at[0] = v->px + sy * 3.0f; at[1] = v->py + 1.0f; at[2] = v->pz + cy * 3.0f;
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
            g_autopilot = !g_fe_idle;
            if (g_felog && g_ms.active && g_fe_auto_frames % 300 == 0)
                fprintf(g_felog, "mission seq=%d done=%d cones=%d pos=%.1f %.1f %.1f F=%.2f %.2f v=%.1f s35c=%.1f st=%.2f%c", g_ms.seq[0],
                        g_ms.done[0], g_ms.cones, g_veh[0].oc.pos[0], g_veh[0].oc.pos[1], g_veh[0].oc.pos[2], g_veh[0].oc.ax[2][0],
                        g_veh[0].oc.ax[2][2], g_veh[0].speed, g_veh[0].oc.speed_35c, g_veh[0].steer_in, 10);
            if (g_felog && g_fe_auto_frames % 300 == 0) {
                fprintf(g_felog, "race frames_left=%d state=%d ui=%d clock=%.1f lap=%d/%d pos=%d fin=%d best=%.2f%c", g_fe_auto_frames,
                        g_rs.state, g_rs.ui, g_rs.clock, g_rs.lap[0], g_rs.nlaps, race_position_of(&g_rs, g_veh, 0), g_rs.nfin,
                        g_rs.best[0], 10);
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
                    if (g_felog) { fprintf(g_felog, "replay t=%.1f watch=%d cam=%d%c", g_rs.rp_t, g_rs.rp_watch, g_rs.rp_cam, 10); fflush(g_felog); }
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
        if (!script) {
            if (!session && (pressed & PSP_CTRL_START)) break;
            if (pressed & PSP_CTRL_LEFT) g_autopilot ^= 1;
            if (pressed & PSP_CTRL_UP) g_view = (g_view + 1) % 4;
            if (pressed & PSP_CTRL_DOWN) g_view = (g_view + 3) % 4;
            if (pressed & PSP_CTRL_RIGHT) vehicle_place(&g_veh[0], &g_track, &g_road, g_veh[0].path_idx, 0);
            /* L/R: gear down/up with the manual gearbox; with the debug HUD: frame rate mode / ME on-off */
            if (g_hud == 2 && (pressed & PSP_CTRL_LTRIGGER)) g_vsync_mode = (g_vsync_mode + 1) % 4;
            if (g_hud != 2 && su->manual && (pressed & PSP_CTRL_LTRIGGER)) g_veh[0].shift_req = -1;
            if (g_hud != 2 && su->manual && (pressed & PSP_CTRL_RTRIGGER)) g_veh[0].shift_req = 1;
            if (pressed & PSP_CTRL_SELECT) g_hud = (g_hud + 1) % 3;
            if (pressed & PSP_CTRL_TRIANGLE) { g_cam_slot = (g_cam_slot + 1) & 3; g_cam_valid = 0; }
            if (g_hud == 2 && (pressed & PSP_CTRL_RTRIGGER) && me_active()) {
                sceGuSync(0, 0);
                sceKernelDcacheWritebackInvalidateAll();
                use_me ^= 1;
            }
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
                    if (g_oai_reverse) sl = g_track.npath - 1 - sl;   /* backward races: the same distance from their start */
                    place_grid(sl, g_nrc);
                }
                frozen = 1;
                g_clip = (step & 1) ? 0 : 1;
            } else {
                int seg = step - 1;
                g_autopilot = 1;
                g_clip = 1;
                frozen = 0;
                if (!at->all_tracks) { ncars_active = seg_cars[seg] < g_nrc ? seg_cars[seg] : g_nrc; g_view = seg_view[seg]; }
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
            while (phys_acc >= 1.0f / PHYS_HZ && steps < 12) {
                vehicles_step(g_veh, nsim, &g_track, &g_road, 1.0f / PHYS_HZ);
                phys_acc -= 1.0f / PHYS_HZ;
                steps++;
            }
            if (steps == 12) phys_acc = 0;
            vehicles_interp(g_veh, nsim, phys_acc * PHYS_HZ);
            /* damage: impacts of this frame -> zones; deformed vertices rebuilt only for cars that were hit */
            uint64_t t_d0 = now_us();
            int budget = DMG_VERTS_PER_FRAME;   /* player first, then the others in order */
            for (int i = 0; i < nsim; i++) {
                for (int z = 0; z < 4; z++) if (g_veh[i].hit[z] > impact[i]) impact[i] = g_veh[i].hit[z];
                if (g_veh[i].impact > impact[i]) impact[i] = g_veh[i].impact;
                g_veh[i].impact = 0;
                if (su->damage) damage_hit(&g_dmg[i], g_veh[i].hit);
                else memset(g_veh[i].hit, 0, sizeof(g_veh[i].hit));
                budget -= damage_update(&g_dmg[i], &g_models[i], budget, &dmg_frame);
            }
            dmg_ms = (now_us() - t_d0) * 1e-3f;
            race_time += dt;
            if (session) { rec_t += dt; replay_record(g_veh, g_dmg, rec_t); }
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
            int budget = DMG_VERTS_PER_FRAME;
            for (int i = 0; i < nsim; i++) budget -= damage_update(&g_dmg[i], &g_models[i], budget, &dmg_frame);
        } else rp_watch = -1;
        if (session) {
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
        /* Camera_Set 0x465790: half horizontal field of view 37.5 degrees at 4:3 (vertical 59.8). The PSP is wider:
           the original's horizontal view (vertical 47) cut the car off at the bottom of the screen, its vertical view
           made the car small. 52 degrees vertical frames the chase cameras' car like the original's picture (about
           27 % of the screen width, whole car visible). */
        float fovy = 52.0f;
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
        mat_persp(proj, fovy, (float)SCR_W / SCR_H, NEAR_Z, vd);
        memcpy(in.eye, eye, sizeof(eye));
        in.kx = proj[0];
        in.ky = proj[5];
        in.view_dist = vd;
        in.clip = g_clip;
        in.textures = 1;
        in.ncars = 0;
        for (int i = 0; i < ncars_active; i++) {
            if (g_veh[i].out || i == hide) continue;   /* knocked out / in-car view */
            int k = in.ncars++;
            in.cars[k].model = &g_models[i];
            in.cars[k].clut = g_cluts[i];
            in.cars[k].iclut = g_icluts[i];
            vehicle_matrices(&g_veh[i], in.cars[k].m, in.cars[k].wm);
            in.cars[k].dverts = damage_verts(&g_dmg[i]);
            in.cars[k].roof_down = i == 0 && g_roof_down;
        }
        build_shadows(&in, b, ncars_active, hide, eye);
        Cockpit ck;
        ck.model = NULL;
        if (!replaying && cam_mode == 1 && !g_veh[0].out && g_models[0].int_count) {
            float wm[4][16];
            ck.model = &g_models[0];
            ck.clut = g_cluts[0];
            ck.iclut = g_icluts[0];
            ck.dverts = damage_verts(&g_dmg[0]);
            vehicle_matrices(&g_veh[0], ck.m, wm);
            ck.steer = g_veh[0].steer_in;
            ck.roof_down = g_roof_down;
        }

        /* ---- engine sounds ---- */
        audio_set_voices(ncars_active > 0 ? ncars_active : 1);
        for (int i = 0; i < (ncars_active > 0 ? ncars_active : 1); i++) {
            const Vehicle *v = &g_veh[i];
            float dx = v->px - eye[0], dy = v->py - eye[1], dz = v->pz - eye[2];
            float d = sqrtf(dx * dx + dy * dy + dz * dz) + 0.1f;
            int near = i == 0 && !replaying;   /* the player's car is heard from inside, except in the replay */
            float vol = near ? 0.8f : (i >= g_nrc ? 0.6f : 1.0f) / (1.0f + d / 12.0f);
            float pan = near ? 0 : (dx * in.view[0] + dy * in.view[4] + dz * in.view[8]) / d;
            if (g_mirror) pan = -pan;
            int mode = i ? 1 : cam_mode == 1 && !replaying ? 2 : 0;   /* cockpit tables in the driver's view */
            audio_set_voice(i, g_bank[i], mode, v->rpm, v->p->redline, v->throttle, frozen || v->out ? 0 : vol, pan,
                            v->slip * 2.0f);
            float sc = v->wall_time > 0 ? fabsf(v->speed) / 20.0f : 0;
            audio_set_scrape(i, frozen ? 0 : sc);
            if (impact[i] > 2.5f && !frozen) {
                audio_sfx_impact((impact[i] - 2.5f) / 15.0f, i == 0 ? 0.9f : 1.2f / (1.0f + d / 10.0f), pan);
                bench_impacts++;
            }
        }
        float sim_ms = (now_us() - t_sim0) * 1e-3f;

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
                            g_track.name, g_models[0].name, in.ncars, frame, me_seq(), me_done(), a0, me_alive(),
                            in.view_dist, cam_mode, g_veh[0].px, g_veh[0].py, g_veh[0].pz, g_veh[0].path_idx);
                    for (int i = 0; i < in.ncars; i++)
                        fprintf(f, "  car%d %s pos=(%.1f %.1f %.1f) dverts=%d\n", i, g_models[i].name, in.cars[i].m[12],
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
        g_mir_on[b] = 0;
        if (g_disp[DISP_REARVIEW] && !replaying && g_mir_list[b] && !g_veh[0].out) {
            static SceneIn mir;
            const Vehicle *pv = &g_veh[0];
            mir = in;
            mir.ncars = 0;
            for (int i = 0; i < in.ncars; i++)
                if (in.cars[i].model != &g_models[0]) mir.cars[mir.ncars++] = in.cars[i];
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
            scene_build(&mir, g_mir_list[b], MIR_WORDS, g_mir_vbuf[b], MIR_VERTS, &mst);
            sceKernelDcacheWritebackAll();
            memcpy(g_mir_view[b], mir.view, 64);
            g_mir_on[b] = 1;
        }

        /* HUD / screenshot on frame k-1, which is complete now */
        if (prev_fb >= 0) {
            const SceneStats *ps = &st[b ^ 1];
            if (script && prev_fb >= 0 && frame > 1) {
                step_frames++;
                if (at->mode == 1 || (at->mode == 2 && step == 0)) {
                    if (step_frames > 12) {
                        char nm[64];
                        snprintf(nm, sizeof(nm), "shot_%s_%d%s.bmp", g_track.name, step / 2, (step & 1) ? "_noclip" : "");
                        save_bmp(nm, prev_fb);
                        if (res) {
                            fprintf(res, "shot %s s=%d tris=%d groups=%d clipped=%d/%d cars=%d binds=%d words=%d%s\n", nm,
                                    g_veh[0].path_idx, ps->tris, ps->groups, ps->clipped_groups, ps->clipped_tris, ps->car_tris,
                                    ps->tex_binds, ps->words, ps->overflow ? " OVERFLOW" : "");
                            fflush(res);
                        }
                        step++;
                        step_frames = 0;
                        int nshots = at->mode == 1 ? 4 : 2;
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
                            if (g_dmg[i].buf) { dmg_cars++; dmg_kb += g_models[i].ndeform * sizeof(Vert) / 1024; }
                        if (res) {
                            float kmh = 0;
                            for (int i = 0; i < nsim; i++) kmh += fabsf(g_veh[i].speed) * 3.6f;
                            fprintf(res, "bench track=%s me=%d cars=%d traffic=%d view=%.0fm vsync=%s frames=%d avg_ms=%.2f (%.1f fps) max_ms=%.2f "
                                         "over16=%d over33=%d missed_vblank=%d tris_avg=%.0f tris_max=%.0f build_avg=%.2f "
                                         "build_max=%.2f main_cpu_avg=%.2f me_wait_avg=%.2f me_wait_max=%.2f ge_avg=%.2f ge_max=%.2f "
                                         "game_avg=%.2f game_max=%.2f audio_ms_per_11.6ms=%.2f audio_streams=%.1f player_slice=%d laps=%d avg_kmh=%.0f "
                                         "music=%s music_dec_ms_per_11.6ms=%.3f music_io_ms_per_11.6ms=%.3f music_reads=%d music_underruns=%d "
                                         "dmg_updates=%d dmg_ms_max=%.2f dmg_cars=%d dmg_kb=%d impacts=%d upshifts=%d downshifts=%d hunts=%d air_max0=%.2f\n",
                                    g_track.name, use_me, ncars_active - g_ntr, g_ntr, g_vd_list[g_view], g_vsync_names[g_vsync_mode], bench.frames,
                                    bench.sum_ms / bench.frames, 1000.0 * bench.frames / bench.sum_ms, bench.max_ms,
                                    bench.over16, bench.over33, g_missed - bench.missed0, bench.sum_tris / bench.frames,
                                    bench.max_tris, bench.sum_cpu / bench.frames, bench.max_cpu, bench.sum_main / bench.frames,
                                    bench.sum_wait / bench.frames, bench.max_wait, bench.sum_ge / bench.frames,
                                    bench.max_ge, bench.sum_sim / bench.frames, bench.max_sim, bench.sum_audio / bench.frames, audio_streams(),
                                    g_veh[0].path_idx, g_veh[0].laps, kmh / nsim,
                                    music_track(), mst.dec_ms, mst.io_ms, mst.reads, mst.underruns,
                                    bench.dmg_updates, bench.max_dmg, dmg_cars, dmg_kb, bench_impacts, g_upshifts, g_downshifts, g_hunts, g_air_max);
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
                                     g_track.name, g_models[0].name, fps_show, ms_show, use_me ? "ME[R]" : "CPU[R]",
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
        sceGuClearColor(g_track.sky_horizon | 0xFF000000u);
        sceGuClearDepth(0);
        sceGuClear(GU_COLOR_BUFFER_BIT | GU_DEPTH_BUFFER_BIT);
        {
            float pm[16];
            memcpy(pm, proj, sizeof(pm));
            if (g_mirror) { pm[0] = -pm[0]; pm[4] = -pm[4]; pm[8] = -pm[8]; pm[12] = -pm[12]; }
            sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)pm);
        }
        sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)in_buf[b].view);
        sceGuFog(vd * 0.45f, vd, g_track.fog | 0xFF000000u);
        sceGuCallList(g_scene_list[b]);
        if (ck.model) {
            float pm[16];
            memcpy(pm, proj, sizeof(pm));
            if (g_mirror) { pm[0] = -pm[0]; pm[4] = -pm[4]; pm[8] = -pm[8]; pm[12] = -pm[12]; }
            cockpit_draw(&ck, pm);
        }
        if (g_mir_on[b]) {   /* the mirror: left and right swapped */
            float mp[16];
            float mvd = vd < 250.0f ? vd : 250.0f;
            mat_persp(mp, MIR_FOVY, (float)MIR_W / MIR_H, NEAR_Z, mvd);
            if (!g_mirror) { mp[0] = -mp[0]; mp[4] = -mp[4]; mp[8] = -mp[8]; mp[12] = -mp[12]; }
            sceGuViewport(2048 - SCR_W / 2 + MIR_X + MIR_W / 2, 2048 - SCR_H / 2 + MIR_Y + MIR_H / 2, MIR_W, MIR_H);
            sceGuScissor(MIR_X, MIR_Y, MIR_X + MIR_W, MIR_Y + MIR_H);
            sceGuClearColor(g_track.sky_horizon | 0xFF000000u);
            sceGuClearDepth(0);
            sceGuClear(GU_COLOR_BUFFER_BIT | GU_DEPTH_BUFFER_BIT);
            sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)mp);
            sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)g_mir_view[b]);
            sceGuFog(mvd * 0.45f, mvd, g_track.fog | 0xFF000000u);
            sceGuCallList(g_mir_list[b]);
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
                hi.gap[i] = (g_veh[i].progress - pv->progress) * 6.0f;   /* centre-line slices of 6 m */
            }
            hi.record = su->fe_track >= 0 ? record_time(su->fe_track, su->direction) / 64.0f : 0;
            hi.best = session ? g_rs.best[0] : 0; hi.last = session ? g_rs.last[0] : 0;
            for (int k = 0; k < 4; k++) hi.dmg[k] = pv->dmg[k];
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
            if (!session || (g_rs.ui != RUI_SUMMARY && g_rs.ui != RUI_REPLAY)) hud_draw(&hi);
        }
        if (session) race_draw(&g_rs, g_veh);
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
    su->paint[0] = fg_car_colour_rgb(g_race.car, g_race.colour);
    su->carry = 0;
    memset(su->nparts, 0, sizeof(su->nparts));
    static CareerRace cr;
    int scene = 0, night = 0;
    (void)night;   /* night lighting is not implemented */
    su->scene = 0;
    su->mission = 0;
    su->testdrive = 0;
    if (g_race.mode == MODE_FACTORY && (su->mission = factory_race_setup(&cr, &scene, &night) + 1) > 0) {
        trk = cr.track; dir = 0; laps = cr.laps; traffic = 0;
        for (int i = 0; i < cr.n; i++) {
            su->cat[i] = cr.cat[i]; su->paint[i] = cr.paint[i]; su->driver[i] = cr.driver[i];
            su->nparts[i] = cr.nparts[i];
            memcpy(su->parts[i], cr.parts[i], sizeof(cr.parts[i]));
        }
        su->opponents = cr.n - 1;
        su->scene = scene;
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
        trk = cr.track; dir = cr.direction; laps = cr.laps; traffic = 0;
        for (int i = 0; i < cr.n; i++) {
            su->cat[i] = cr.cat[i]; su->paint[i] = cr.paint[i]; su->driver[i] = cr.driver[i];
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
    su->traffic = traffic_cars[traffic & 3];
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

static void fe_loading_screen(int fb) {
    sceGuStart(GU_DIRECT, g_main_list[0]);
    sceGuDrawBufferList(GU_PSM_5650, (void *)(fb * FB_BYTES), BUF_W);
    sceGuClearColor(0xFF000000);
    sceGuClear(GU_COLOR_BUFFER_BIT);
    fe_text(2, SCR_W / 2, SCR_H / 2 - 8, "Loading", 0xFFFFFFFF, 1);
    sceGuFinish();
    sceGuSync(0, 0);
    sceDisplaySetFrameBuf(vram_abs(fb * FB_BYTES), BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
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
    {
        char p[320];
        make_path(p, sizeof(p), "data/sound/sfx.snd");
        audio_sfx_load(p);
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
        if (res) { fprintf(res, "done\n"); fclose(res); }
        audio_stop();
        sceKernelExitGame();
        return 0;
    }

    /* the front end: the original layouts */
    FILE *fres = NULL;
    if (at.mode == 3) { char rp[320]; make_path(rp, sizeof(rp), "results.txt"); fres = fopen(rp, "w"); }
    int fe_e = fe_init(g_base), fg_e = fe_e ? 0 : fg_init(g_base);
    if (fres) { fprintf(fres, "fe_init %d fg_init %d\n", fe_e, fg_e); fflush(fres); }
    if (fe_e || fg_e) {
        snprintf(msg, sizeof(msg), "data/fe missing or incomplete - run tools/fe_data.py");
        Setup su0 = {0, 0, 0, 1, 0};
        menu_draw(&su0, -1, msg);
        sceKernelDelayThread(8000000);
        sceKernelExitGame();
        return 0;
    }
    fe_reset("GameSetup");
    music_play("menu");
    const char *keys = at.mode == 3 ? at.keys : NULL;
    if (keys && at.profile[0]) career_autoload(at.profile);
    if (keys && at.fescreen[0]) fe_goto(at.fescreen);
    if (keys && at.roof) g_race.roof = 1;
    if (keys && at.rearview) g_disp[DISP_REARVIEW] = 1;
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
    for (;;) {
        SceCtrlData pad;
        sceCtrlReadBufferPositive(&pad, 1);
        if (keys) {   /* scripted input: one key every 10 frames */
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
        int act = fe_update(pad.Buttons, pressed);
        if (fres && pressed) { fprintf(fres, "key %x screen %s act %d focus %s\n", pressed, fe_screen(), act, fe_focus_info()); fflush(fres); }
        if (act == FE_QUIT) break;
        if (act == FE_REPLAY) {   /* load replay: the race's setup from the file, then the viewer */
            extern char g_replay_path[];
            fe_loading_screen(fb ^= 1);
            int e = replay_load(g_replay_path, &g_rph, sizeof(g_rph));
            if (e) snprintf(msg, sizeof(msg), "The replay could not be loaded (%d).", e);
            else {
                su = g_rph.su;
                su.me = keys ? at.me : 1;
                e = load_race(&su, msg, sizeof(msg));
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
            if (e) fe_message(msg);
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
            if (fres) { fprintf(fres, "load %d %s\n", lr, msg); fflush(fres); }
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
                if (fres) { fprintf(fres, "race track=%s car=%s opponents=%d\n", g_tracks[su.track], g_cars[su.car], su.opponents); fflush(fres); }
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
    }
    if (fres) { fprintf(fres, "done\n"); fclose(fres); }
    sceKernelExitGame();
    return 0;
}
