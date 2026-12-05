/* Options screens: Audio.* (levels 0..127 as the original's accessors at 0x4ba310, Mode/Quality string lists
 * 0x5b6c1c / 0x5b6c08), CDPlayer.* (the music player on the game's own tracks), Graphics.* (the PSP's view
 * distance; the PC-only settings are shown fixed). Values are kept in save/options.cfg (own text format,
 * together with the Display.* HUD options). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pspiofilemgr.h>
#include "fe.h"
#include "fe_game.h"
#include "game.h"

typedef struct { const char *acc; int v; } Level;
static Level s_lvl[5] = {{"Audio.MusicLevel", 0x7f}, {"Audio.SfxLevel", 0x7f}, {"Audio.EngineLevel", 0x7f},
                         {"Audio.SpeechLevel", 0x7f}, {"Audio.AmbientLevel", 0x7f}};
static int s_mode, s_quality, s_cd_opt, s_cd_view;
int g_opt_view = 1;
/* cameras page (cameras.lay, FECameraSelect 0x4bf2a0 / FECameraPicture 0x4bf730): a select makes its slot the
   current one (Camera.Current); a picture puts its view into the current slot (0x4bf920) and is highlighted
   while any slot uses it. Defaults as config key 0x148: views 0, 1, 2, 3. */
int g_cam_slots[4] = {0, 1, 2, 3};
static int s_cam_cur;   /* Graphics.ViewDistance: index into the race's view distance list (300/500/800/1200 m) */
static char s_path[320];

static int acc_eq(const char *acc, const char *name) {
    int l = strlen(name);
    return !strncmp(acc, name, l) && (acc[l] == 0 || acc[l] == '(');
}

void options_apply(void) {
    music_set_volume(0.55f * s_lvl[0].v / 127.0f);
    g_audio_sfx = s_lvl[1].v / 127.0f;
    g_audio_engine = s_lvl[2].v / 127.0f;
}

void options_save(void) {
    char d[320];
    snprintf(d, sizeof(d), "%.*s", (int)(strrchr(s_path, '/') - s_path), s_path);
    sceIoMkdir(d, 0777);
    FILE *f = fopen(s_path, "w");
    if (!f) return;
    for (int i = 0; i < 5; i++) fprintf(f, "%s %d\n", s_lvl[i].acc, s_lvl[i].v);
    fprintf(f, "Audio.Mode %d\nAudio.Quality %d\nCDPlayer.Options %d\nCDPlayer.View %d\nGraphics.ViewDistance %d\n", s_mode,
            s_quality, s_cd_opt, s_cd_view, g_opt_view);
    for (int i = 0; i < DISP_N; i++) fprintf(f, "Display %d %d\n", i, g_disp[i]);
    for (int i = 0; i < 4; i++) fprintf(f, "Camera.%d %d\n", i + 1, g_cam_slots[i]);
    fclose(f);
}

void options_init(const char *base) {
    snprintf(s_path, sizeof(s_path), "%ssave/options.cfg", base);
    FILE *f = fopen(s_path, "r");
    if (f) {
        char k[48];
        int a, b;
        char line[96];
        while (fgets(line, sizeof(line), f)) {
            if (sscanf(line, "Display %d %d", &a, &b) == 2) { if (a >= 0 && a < DISP_N) g_disp[a] = b; continue; }
            if (sscanf(line, "%47s %d", k, &a) != 2) continue;
            for (int i = 0; i < 5; i++) if (!strcmp(k, s_lvl[i].acc)) s_lvl[i].v = a < 0 ? 0 : a > 127 ? 127 : a;
            if (!strcmp(k, "Audio.Mode")) s_mode = a & 1;
            if (!strcmp(k, "Audio.Quality")) s_quality = a % 3;
            if (!strcmp(k, "CDPlayer.Options")) s_cd_opt = a & 1;
            if (!strcmp(k, "CDPlayer.View")) s_cd_view = a & 1;
            if (!strcmp(k, "Graphics.ViewDistance")) g_opt_view = a & 3;
            if (!strncmp(k, "Camera.", 7) && k[7] >= '1' && k[7] <= '4') g_cam_slots[k[7] - '1'] = a & 3;
        }
        fclose(f);
    }
    options_apply();
}

int options_text(const char *acc, char *o, int n) {
    for (int i = 0; i < 5; i++)
        if (acc_eq(acc, s_lvl[i].acc)) { snprintf(o, n, "%d%%", (s_lvl[i].v * 100 + 63) / 127); return 1; }
    if (acc_eq(acc, "Audio.Mode")) { snprintf(o, n, "%s", fe_str(1500 + s_mode)); return 1; }
    if (acc_eq(acc, "Audio.Quality")) { static const int q[3] = {1504, 1503, 1502}; snprintf(o, n, "%s", fe_str(q[s_quality])); return 1; }
    if (acc_eq(acc, "CDPlayer.Options")) { snprintf(o, n, "%s", fe_str(s_cd_opt ? 1855 : 1856)); return 1; }
    if (acc_eq(acc, "CDPlayer.View")) { snprintf(o, n, "%s", fe_str(s_cd_view ? 1850 : 1851)); return 1; }
    if (!strcmp(acc, "CDPlayer.Title(STATUS)")) { snprintf(o, n, "%s", fe_str(10317)); return 1; }
    if (acc_eq(acc, "CDPlayer.Title")) {
        if (strstr(acc, "(")) { o[0] = 0; return 1; }
        snprintf(o, n, "%s", music_track() ? music_track() : "");
        return 1;
    }
    if (acc_eq(acc, "CDPlayer.SelectedList")) { o[0] = 0; return 1; }
    if (acc_eq(acc, "Graphics.ViewDistance")) {
        static const char *vd[4] = {"300 m", "500 m", "800 m", "1200 m"};
        snprintf(o, n, "%s", vd[g_opt_view & 3]);
        return 1;
    }
    /* controls: the PSP's fixed button layout (the PC remapping does not apply) */
    if (!strncmp(acc, "Controller.", 11)) {
        static const char *map[][2] = {
            {"Accel", "CROSS"}, {"Brake", "SQUARE"}, {"HandBrake", "CIRCLE"}, {"SteerLeft", "ANALOG LEFT"},
            {"SteerRight", "ANALOG RIGHT"}, {"ShiftUp", "R"}, {"ShiftDown", "L"}, {"CameraView", "TRIANGLE"},
            {"ResetCar", "RIGHT"}, {"LookBehind", "-"}, {"LookForward", "-"}, {"LookLeft", "-"}, {"LookRight", "-"},
            {"Horn", "-"}, {"Lights", "-"}, {"Hazards", "-"}, {"LeftTurnSignal", "-"}, {"RightTurnSignal", "-"},
            {"AllControllers", "PSP"}, {"AllPads", "PSP"}};
        for (unsigned i = 0; i < sizeof(map) / sizeof(map[0]); i++)
            if (acc_eq(acc + 11, map[i][0])) { snprintf(o, n, "%s", map[i][1]); return 1; }
        o[0] = 0;
        return 1;
    }
    if (!strncmp(acc, "FF.", 3)) { snprintf(o, n, "-"); return 1; }   /* no force feedback */
    if (acc_eq(acc, "Graphics.GammaCorrection")) { snprintf(o, n, "50%%"); return 1; }
    if (acc_eq(acc, "Graphics.Headlights") || acc_eq(acc, "Graphics.SkyRendering")) { snprintf(o, n, "%s", fe_str(1501)); return 1; }
    if (acc_eq(acc, "Graphics.LensFlare")) { snprintf(o, n, "%s", fe_str(1500)); return 1; }
    if (acc_eq(acc, "Graphics.Resolutions")) { snprintf(o, n, "480 x 272"); return 1; }
    if (acc_eq(acc, "Graphics.WideScreen")) { snprintf(o, n, "%s", fe_str(1501)); return 1; }
    if (!strncmp(acc, "Graphics.", 9)) { snprintf(o, n, "%s", fe_str(1504)); return 1; }   /* PC settings: fixed */
    return 0;
}

int options_step(const char *acc, int d) {
    for (int i = 0; i < 5; i++)
        if (acc_eq(acc, s_lvl[i].acc)) {
            int v = s_lvl[i].v + d * 8;
            s_lvl[i].v = v < 0 ? 0 : v > 127 ? 127 : v;
            options_apply();
            options_save();
            return 1;
        }
    int *p = acc_eq(acc, "Audio.Mode") ? &s_mode : acc_eq(acc, "CDPlayer.Options") ? &s_cd_opt
           : acc_eq(acc, "CDPlayer.View") ? &s_cd_view : NULL;
    if (p) { *p ^= 1; options_save(); return 1; }
    if (acc_eq(acc, "Audio.Quality")) { s_quality = (s_quality + d + 3) % 3; options_save(); return 1; }
    if (acc_eq(acc, "Graphics.ViewDistance")) { g_opt_view = (g_opt_view + d + 4) & 3; options_save(); return 1; }
    if (acc_eq(acc, "CDPlayer.Title")) { music_play("menu"); return 1; }
    if (!strncmp(acc, "CamSel(", 7)) { s_cam_cur = atoi(acc + 7) & 3; return 1; }
    if (!strncmp(acc, "CamPic(", 7)) { g_cam_slots[s_cam_cur] = atoi(acc + 7) & 3; options_save(); return 1; }
    return 0;
}

int options_draw_ctl(const FeCtl *c, int focused) {
    if (c->type == CT_CAMSEL) {   /* the slot's box: highlighted while current, showing its view's number */
        int k = c->ex[0] & 3, cur = k == s_cam_cur;
        fe_rect(c->x, c->y, c->w, c->h, cur ? 0xC00090D0 : 0x80000000);
        char b[8];
        snprintf(b, sizeof(b), "%d", g_cam_slots[k] + 1);
        fe_text(4, c->x + c->w / 2, c->y + 1, b, focused ? 0xFF00BBFF : 0xFFFFFFFF, 1);
        return 1;
    }
    if (c->type == CT_CAMPIC) {   /* outline: the current slot's view bright, views of other slots dim */
        int k = c->ex[0] & 3, used = 0;
        for (int i = 0; i < 4; i++) if (g_cam_slots[i] == k) used = 1;
        uint32_t col = g_cam_slots[s_cam_cur] == k ? 0xFF00BBFF : used ? 0xFF006080 : 0;
        if (focused) col = 0xFFFFFFFF;
        if (col) {
            fe_rect(c->x - 2, c->y - 2, c->w + 4, 2, col);
            fe_rect(c->x - 2, c->y + c->h, c->w + 4, 2, col);
            fe_rect(c->x - 2, c->y, 2, c->h, col);
            fe_rect(c->x + c->w, c->y, 2, c->h, col);
        }
        return 1;
    }
    return 0;
}

float options_value(const char *acc) {
    for (int i = 0; i < 5; i++) if (acc_eq(acc, s_lvl[i].acc)) return s_lvl[i].v / 127.0f;
    return -1;
}

int options_callback(const char *cb) {
    if (!strcmp(cb, "PLAYSONG") || !strcmp(cb, "SKIPFWD") || !strcmp(cb, "SKIPBK")) { music_play("menu"); return -1; }
    if (!strcmp(cb, "STOPSONG")) { music_play(""); return -1; }
    if (!strcmp(cb, "DEFAULTCONTROLS")) return -1;
    if (!strcmp(cb, "SHOWPLAYLISTPANEL") || !strcmp(cb, "HIDEPLAYLISTPANEL")) return -1;
    return CB_UNKNOWN;
}
