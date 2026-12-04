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
 * Menu: up/down field, left/right value, X start. Race: analog = speed / lane, d-pad up/down = camera
 * height, X autopilot, TRIANGLE clip, SQUARE view distance, L frame-rate mode, SELECT HUD, START menu.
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include "engine.h"
#include "me.h"

PSP_MODULE_INFO("NFS5PSP", 0, 1, 0);
PSP_MAIN_THREAD_ATTR(PSP_THREAD_ATTR_USER | PSP_THREAD_ATTR_VFPU);
PSP_HEAP_SIZE_KB(-1024);

#define BUF_W 512
#define FB_BYTES (BUF_W * SCR_H * 2)
#define NFB 3
#define LIST_WORDS (192 * 1024)
#define VBUF_VERTS (24 * 1024)
#define NEAR_Z 0.5f

static uint32_t __attribute__((aligned(64))) g_main_list[2][16 * 1024];
static uint32_t *g_scene_list[2];
static Vert *g_vbuf[2];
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

typedef struct {
    int track, car, opponents, view, me;
} Setup;
static const float g_vd_list[] = {300, 500, 800, 1200};

typedef struct {
    int model;
    float s, lane, speed;
} RaceCar;

static RaceCar g_rc[MAX_CARS];
static int g_nrc;
static int g_clip = 1, g_hud = 1, g_autopilot = 1, g_view = 1;
static float g_cam_h = 2.0f, g_cam_dist = 6.5f;

static int load_race(const Setup *su, char *err, int errn) {
    char p[320];
    track_free(&g_track);
    for (int i = 0; i < g_nmodels; i++) car_free(&g_models[i]);
    g_nmodels = 0;
    snprintf(p, sizeof(p), "%sdata/tracks/%s.trk", g_base, g_tracks[su->track]);
    int e = track_load(&g_track, p);
    if (e) { snprintf(err, errn, "Track %s: error %d", g_tracks[su->track], e); return -1; }
    /* player car + opponents (different Porsches, cycling through the list) */
    int names[MAX_CARS];
    names[0] = su->car;
    int k = su->car;
    for (int i = 1; i <= su->opponents; i++) {
        do { k = (k + 7) % g_ncars; } while (!is_porsche(g_cars[k]));
        names[i] = k;
    }
    g_nrc = su->opponents + 1;
    for (int i = 0; i < g_nrc; i++) {
        snprintf(p, sizeof(p), "%sdata/cars/%s.car", g_base, g_cars[names[i]]);
        e = car_load(&g_models[g_nmodels], p);
        if (e) { snprintf(err, errn, "Car %s: error %d", g_cars[names[i]], e); return -1; }
        CarModel *m = &g_models[g_nmodels];
        car_make_clut(m, m->paints[i % (m->npaints ? m->npaints : 1)], g_cluts[g_nmodels]);
        g_rc[i].model = g_nmodels++;
        g_rc[i].s = 20.0f + (float)((i + 1) / 2) * 3.0f;
        g_rc[i].lane = i == 0 ? 0 : ((i & 1) ? 2.6f : -2.6f);
        g_rc[i].speed = 25.0f;
    }
    g_view = su->view;
    return 0;
}

static void car_matrix(float s, float lane, float *m) {
    float pos[3], f[3];
    path_at(&g_track, s, pos, f);
    float lx = f[2], lz = -f[0];   /* left = up x fwd */
    float l = sqrtf(lx * lx + lz * lz);
    if (l < 1e-4f) { lx = 1; lz = 0; l = 1; }
    lx /= l; lz /= l;
    /* x = left, y = up, z = forward (right-handed) */
    /* up = fwd x left */
    float ux = f[1] * lz, uy = f[2] * lx - f[0] * lz, uz = -f[1] * lx;
    m[0] = lx; m[1] = 0; m[2] = lz; m[3] = 0;
    m[4] = ux; m[5] = uy; m[6] = uz; m[7] = 0;
    m[8] = f[0]; m[9] = f[1]; m[10] = f[2]; m[11] = 0;
    /* lane offset: positive = right of the centre line */
    m[12] = pos[0] - lx * lane; m[13] = pos[1]; m[14] = pos[2] - lz * lane; m[15] = 1;
}

typedef struct {
    double sum_ms, max_ms, sum_cpu, max_cpu, sum_ge, max_ge, sum_tris, max_tris, sum_main, sum_wait, max_wait;
    int frames, over16, over33, missed0;
} Bench;

static void bench_reset(Bench *b) { memset(b, 0, sizeof(*b)); b->missed0 = g_missed; }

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
    strcpy(a->car, "993");
    char line[256];
    while (fgets(line, sizeof(line), f)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!strncmp(line, "mode ", 5)) a->mode = !strcmp(line + 5, "shots") ? 1 : 2;
        else if (!strncmp(line, "car ", 4)) strncpy(a->car, line + 4, 31);
        else if (!strncmp(line, "me ", 3)) a->me = atoi(line + 3);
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

/* One race session. Returns 0 = back to menu, 1 = quit. Autotest: script runs and returns 1. */
static int run_race(Setup *su, const AutoCfg *at, FILE *res) {
    static SceneIn in_buf[2];
    SceneStats st[2];
    int use_me = su->me && me_active();
    memset(st, 0, sizeof(st));
    int frame = 0, prev_fb = -1;
    uint64_t t_prev = now_us(), t_submit = 0, t_fps = t_prev;
    float fps_show = 0, ms_show = 0, cpu_show = 0, ge_show = 0;
    int fps_frames = 0;
    double cpu_acc = 0, ge_acc = 0;
    unsigned int old = 0;
    float avg_frame_ms = 16.0f;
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

    for (;;) {
        SceCtrlData pad;
        sceCtrlPeekBufferPositive(&pad, 1);
        unsigned int pressed = pad.Buttons & ~old;
        old = pad.Buttons;
        if (!script) {
            if (pressed & PSP_CTRL_START) break;
            if (pressed & PSP_CTRL_TRIANGLE) g_clip ^= 1;
            if (pressed & PSP_CTRL_SQUARE) g_view = (g_view + 1) % 4;
            if (pressed & PSP_CTRL_LTRIGGER) g_vsync_mode = (g_vsync_mode + 1) % 4;
            if (pressed & PSP_CTRL_SELECT) g_hud ^= 1;
            if (pressed & PSP_CTRL_CROSS) g_autopilot ^= 1;
            if ((pressed & PSP_CTRL_RTRIGGER) && me_active()) {
                sceGuSync(0, 0);
                sceKernelDcacheWritebackInvalidateAll();
                use_me ^= 1;
            }
            if (pad.Buttons & PSP_CTRL_UP) g_cam_h += 0.05f;
            if ((pad.Buttons & PSP_CTRL_DOWN) && g_cam_h > 0.8f) g_cam_h -= 0.05f;
        }
        uint64_t t_now = now_us();
        float dt = (t_now - t_prev) * 1e-6f;
        t_prev = t_now;
        if (dt > 0.1f) dt = 0.1f;

        /* ---- autotest control ---- */
        if (script) {
            if (at->mode == 1 || (at->mode == 2 && step == 0)) {
                /* screenshots: two spots, clip on/off at the first */
                static const float spots[] = {0.03f, 0.5f};
                int spot = step / 2;
                if (at->mode == 2) spot = 0;
                g_autopilot = 0;
                g_rc[0].s = 20.0f + spots[spot] * (g_track.npath - 60);
                for (int i = 1; i < g_nrc; i++) g_rc[i].s = g_rc[0].s + (float)((i + 1) / 2) * 3.0f;
                g_clip = (step & 1) ? 0 : 1;
            } else {
                int seg = step - 1;
                g_autopilot = 1;
                g_clip = 1;
                if (!at->all_tracks) { ncars_active = seg_cars[seg] < g_nrc ? seg_cars[seg] : g_nrc; g_view = seg_view[seg]; }
            }
        } else {
            ncars_active = g_nrc;
        }

        /* ---- simulation: player and opponents follow the centre line ---- */
        float ax = (pad.Lx - 128) / 128.0f, ay = (pad.Ly - 128) / 128.0f;
        if (fabsf(ax) < 0.2f) ax = 0;
        if (fabsf(ay) < 0.2f) ay = 0;
        for (int i = 0; i < g_nrc; i++) {
            RaceCar *c = &g_rc[i];
            float v = c->speed;
            if (i == 0 && !g_autopilot && !script) v = -ay * 60.0f;
            if (i == 0 && !script) { c->lane += ax * 6.0f * dt; if (c->lane > 6) c->lane = 6; if (c->lane < -6) c->lane = -6; }
            c->s += v * dt / 6.0f;
            if (c->s > g_track.npath - 40) c->s = 20.0f + (c->s - (g_track.npath - 40));
            if (c->s < 1) c->s = 1;
        }

        /* ---- camera: behind and above the player car ---- */
        float vd = g_vd_list[g_view];
        float pm[16];
        car_matrix(g_rc[0].s, g_rc[0].lane, pm);
        float back[16], fpos[3];
        car_matrix(g_rc[0].s - g_cam_dist / 6.0f, g_rc[0].lane, back);
        fpos[0] = pm[12] + pm[8] * 8.0f; fpos[1] = pm[13] + 1.0f + pm[9] * 8.0f; fpos[2] = pm[14] + pm[10] * 8.0f;
        float eye[3] = {back[12], back[13] + g_cam_h, back[14]};
        float up[3] = {0, 1, 0}, proj[16];
        int b = frame & 1;
        SceneIn *inp = &in_buf[b];
#define in (*inp)
        in.track = &g_track;
        mat_lookat(in.view, eye, fpos, up);
        mat_persp(proj, 55.0f, (float)SCR_W / SCR_H, NEAR_Z, vd);
        memcpy(in.eye, eye, sizeof(eye));
        in.kx = proj[0];
        in.ky = proj[5];
        in.view_dist = vd;
        in.clip = g_clip;
        in.textures = 1;
        in.ncars = ncars_active;
        for (int i = 0; i < ncars_active; i++) {
            in.cars[i].model = &g_models[g_rc[i].model];
            in.cars[i].clut = g_cluts[g_rc[i].model];
            car_matrix(g_rc[i].s, g_rc[i].lane, in.cars[i].m);
        }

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

        float main_ms = (now_us() - t_now) * 1e-3f;   /* main CPU: simulation + build or post */

        /* ---- wait for frame k-1 on the GE (the ME builds frame k meanwhile) ---- */
        sceGuSync(0, 0);
        if (prev_fb >= 0) ge_ms = (g_ge_done_us - t_submit) * 1e-3f;
        if (use_me) {
            me_wait(&st[b]);
            cpu_ms = me_wait_ms();   /* ME has no usable timer: time the main CPU waits for it after the GE */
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
                            fprintf(res, "shot %s s=%.0f tris=%d groups=%d clipped=%d/%d cars=%d binds=%d words=%d%s\n", nm,
                                    g_rc[0].s, ps->tris, ps->groups, ps->clipped_groups, ps->clipped_tris, ps->car_tris,
                                    ps->tex_binds, ps->words, ps->overflow ? " OVERFLOW" : "");
                            fflush(res);
                        }
                        step++;
                        step_frames = 0;
                        int nshots = at->mode == 1 ? 4 : 2;
                        if (step >= nshots) {
                            if (at->mode == 1) break;
                            step = 1;   /* -> benchmark segments */
                            g_autopilot = 1;
                            bench_reset(&bench);
                            seg_t0 = now_us();
                            g_rc[0].s = 20;
                            for (int i = 1; i < g_nrc; i++) g_rc[i].s = 20.0f + (float)((i + 1) / 2) * 3.0f;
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
                        if (use_me) { float w = me_wait_ms(); bench.sum_wait += w; if (w > bench.max_wait) bench.max_wait = w; }
                        bench.sum_ge += ge_ms; if (ge_ms > bench.max_ge) bench.max_ge = ge_ms;
                        bench.sum_tris += ps->tris; if (ps->tris > bench.max_tris) bench.max_tris = ps->tris;
                    }
                    int secs = at->seconds;
                    if (el > secs && bench.frames) {
                        if (res) {
                            fprintf(res, "bench track=%s me=%d cars=%d view=%.0fm vsync=%s frames=%d avg_ms=%.2f (%.1f fps) max_ms=%.2f "
                                         "over16=%d over33=%d missed_vblank=%d tris_avg=%.0f tris_max=%.0f build_avg=%.2f "
                                         "build_max=%.2f main_cpu_avg=%.2f me_wait_avg=%.2f me_wait_max=%.2f ge_avg=%.2f ge_max=%.2f\n",
                                    g_track.name, use_me, ncars_active, g_vd_list[g_view], g_vsync_names[g_vsync_mode], bench.frames,
                                    bench.sum_ms / bench.frames, 1000.0 * bench.frames / bench.sum_ms, bench.max_ms,
                                    bench.over16, bench.over33, g_missed - bench.missed0, bench.sum_tris / bench.frames,
                                    bench.max_tris, bench.sum_cpu / bench.frames, bench.max_cpu, bench.sum_main / bench.frames,
                                    bench.sum_wait / bench.frames, bench.max_wait, bench.sum_ge / bench.frames,
                                    bench.max_ge);
                            fflush(res);
                        }
                        step++;
                        bench_reset(&bench);
                        seg_t0 = now_us();
                        if (step - 1 >= nseg) break;
                    }
                }
            }
            if (g_hud) {
                text_on(prev_fb);
                pspDebugScreenSetXY(0, 0);
                pspDebugScreenPrintf("%s %s  %4.1f fps %4.1fms  %s %4.1f  GE %4.1f  Sync %s/%d  missed %d\n",
                                     g_track.name, g_models[0].name, fps_show, ms_show, use_me ? "ME[R]" : "CPU[R]",
                                     cpu_show, ge_show,
                                     g_vsync_names[g_vsync_mode], g_interval, g_missed);
                pspDebugScreenPrintf("Tris %5d Cars %4d Grp %4d Clip[T] %s %d/%d Tex %d View[Q] %.0f Slice %.0f/%d\n",
                                     ps->tris, ps->car_tris, ps->groups, g_clip ? "on" : "off", ps->clipped_groups,
                                     ps->clipped_tris, ps->tex_binds, g_vd_list[g_view], g_rc[0].s, g_track.npath);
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
        sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)proj);
        sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)in_buf[b].view);
        sceGuFog(vd * 0.45f, vd, g_track.fog | 0xFF000000u);
        sceGuCallList(g_scene_list[b]);
        sceGuFinish();
        t_submit = now_us();

        /* ---- show frame k-1 at the next allowed vblank (GE draws frame k meanwhile) ---- */
        if (prev_fb >= 0) {
            if (g_vsync_mode == 0) {
                avg_frame_ms = avg_frame_ms * 0.9f + (cpu_ms > ge_ms ? cpu_ms : ge_ms) * 0.1f;
                if (g_interval == 1 && avg_frame_ms > 15.5f) g_interval = 2;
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
        if (t_now - t_fps > 500000) {
            float el = (t_now - t_fps) * 1e-6f;
            fps_show = fps_frames / el;
            ms_show = el * 1000.0f / fps_frames;
            cpu_show = cpu_acc / fps_frames;
            ge_show = ge_acc / fps_frames;
            fps_frames = 0; cpu_acc = ge_acc = 0;
            t_fps = t_now;
        }
    }
    sceGuSync(0, 0);
    return script ? 1 : 0;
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
    const char *labels[] = {"Track", "Car", "Opponents", "View dist.", "Media Engine"};
    char val[5][48];
    snprintf(val[0], 48, "%s", g_tracks[su->track]);
    snprintf(val[1], 48, "%s", g_cars[su->car]);
    snprintf(val[2], 48, "%d", su->opponents);
    snprintf(val[3], 48, "%.0f m", g_vd_list[su->view]);
    snprintf(val[4], 48, "%s", !su->me ? "off" : me_active() ? "on (running)" : "on (starts with the race)");
    for (int i = 0; i < 5; i++) {
        pspDebugScreenSetTextColor(i == field ? 0xFF40E0FF : 0xFFC0C0C0);
        pspDebugScreenPrintf("  %s %-12s  < %s >\n", i == field ? ">" : " ", labels[i], val[i]);
    }
    pspDebugScreenSetTextColor(0xFFC0C0C0);
    pspDebugScreenPrintf("\n  X = start   START = quit\n\n");
    pspDebugScreenPrintf("  In race: analog = speed/lane, X autopilot, TRIANGLE clipping, R ME/CPU,\n");
    pspDebugScreenPrintf("  SQUARE view distance, L frame rate (auto/60/30/off), SELECT HUD, START menu\n");
    pspDebugScreenPrintf("\n  Free memory: %d KB\n", (int)(sceKernelTotalFreeMemSize() / 1024));
    if (msg && msg[0]) {
        pspDebugScreenSetTextColor(0xFF4040FF);
        pspDebugScreenPrintf("\n  %s\n", msg);
    }
    sceDisplayWaitVblankStart();
    sceDisplaySetFrameBuf(px, BUF_W, PSP_DISPLAY_PIXEL_FORMAT_565, PSP_DISPLAY_SETBUF_IMMEDIATE);
}

int main(int argc, char **argv) {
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
    }
    scene_init();
    video_init();
    sceGuSetCallback(GU_CALLBACK_FINISH, ge_finish_cb);
    pspDebugScreenInitEx(vram_abs(0), PSP_DISPLAY_PIXEL_FORMAT_565, 0);
    pspDebugScreenEnableBackColor(0);

    char msg[128] = "";
    if (read_index() || !g_ntracks || !g_ncars) {
        snprintf(msg, sizeof(msg), "data/index.txt fehlt (%s) - erst tools/convert.py ausfuehren", g_base);
        Setup su0 = {0, 0, 0, 1, 0};
        menu_draw(&su0, -1, msg);
        sceKernelDelayThread(8000000);
        sceKernelExitGame();
        return 0;
    }

    Setup su = {find_name(g_tracks, g_ntracks, "alps"), find_name(g_cars, g_ncars, "993"), 7, 1, 1};
    AutoCfg at;
    read_autotest(&at);
    if (at.mode) {
        char p[320];
        make_path(p, sizeof(p), "results.txt");
        FILE *res = fopen(p, "w");
        su.car = find_name(g_cars, g_ncars, at.car);
        su.me = 0;
        if (at.me) {
            int r = me_start();
            su.me = r > 0;
            if (res) { fprintf(res, "me_start %d\n", r); fflush(res); }
        }
        int n = at.all_tracks ? g_ntracks : (at.ntr ? at.ntr : 1);
        for (int i = 0; i < n; i++) {
            su.track = at.all_tracks ? i : (at.ntr ? find_name(g_tracks, g_ntracks, at.tracks[i]) : su.track);
            su.opponents = 7;
            su.view = 1;
            uint64_t t0 = now_us();
            if (load_race(&su, msg, sizeof(msg))) {
                if (res) fprintf(res, "error %s\n", msg);
                continue;
            }
            if (res) {
                fprintf(res, "load track=%s groups=%d tris_total~%d tex=%d path=%d time=%.1fs free=%dKB\n", g_track.name,
                        g_track.ngroups, g_track.nverts / 3, g_track.ntex, g_track.npath, (now_us() - t0) * 1e-6,
                        (int)(sceKernelTotalFreeMemSize() / 1024));
                fflush(res);
            }
            run_race(&su, &at, res);
        }
        if (res) { fprintf(res, "done\n"); fclose(res); }
        sceKernelExitGame();
        return 0;
    }

    int field = 0;
    unsigned int old = PSP_CTRL_CROSS;
    for (;;) {
        menu_draw(&su, field, msg);
        SceCtrlData pad;
        sceCtrlReadBufferPositive(&pad, 1);
        unsigned int pressed = pad.Buttons & ~old;
        old = pad.Buttons;
        if (pressed & PSP_CTRL_START) break;
        if (pressed & PSP_CTRL_UP) field = (field + 4) % 5;
        if (pressed & PSP_CTRL_DOWN) field = (field + 1) % 5;
        int d = (pressed & PSP_CTRL_RIGHT) ? 1 : (pressed & PSP_CTRL_LEFT) ? -1 : 0;
        if (d) {
            if (field == 0) su.track = (su.track + d + g_ntracks) % g_ntracks;
            if (field == 1) su.car = (su.car + d + g_ncars) % g_ncars;
            if (field == 2) su.opponents = (su.opponents + d + MAX_CARS) % MAX_CARS;
            if (field == 3) su.view = (su.view + d + 4) % 4;
            if (field == 4) su.me ^= 1;
        }
        if (pressed & PSP_CTRL_CROSS) {
            msg[0] = 0;
            menu_draw(&su, field, "Loading ...");
            if (load_race(&su, msg, sizeof(msg)) == 0) {
                if (su.me && !me_active()) {
                    int r = me_start();
                    if (r <= 0) { su.me = 0; snprintf(msg, sizeof(msg), "Media Engine not available (%d)", r); }
                }
                at.mode = 0;
                run_race(&su, &at, NULL);
                msg[0] = 0;
            }
            old = 0xFFFFFFFF;
        }
    }
    sceKernelExitGame();
    return 0;
}
