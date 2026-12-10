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
int g_opt_view = 2;   /* 800 m: with mipmaps the GE has room; 500 m cut alps mountains into grey slabs */
int g_steer_sens = 5, g_steer_dz = 15, g_pedal_dz = 25;

/* the stick rows of the deadzone page (fe.c gives its DEADZONE controls the accessors Stick.Row0..2) */
static int *stick_row(const char *acc) {
    if (strncmp(acc, "Stick.Row", 9)) return NULL;
    int r = acc[9] - '0';
    return r == 0 ? &g_steer_sens : r == 1 ? &g_steer_dz : r == 2 ? &g_pedal_dz : NULL;
}
static void stick_clamp(void) {
    if (g_steer_sens < 1) g_steer_sens = 1;
    if (g_steer_sens > 10) g_steer_sens = 10;
    if (g_steer_dz < 0) g_steer_dz = 0;
    if (g_steer_dz > 50) g_steer_dz = 50;
    if (g_pedal_dz < 0) g_pedal_dz = 0;
    if (g_pedal_dz > 60) g_pedal_dz = 60;
}
/* cameras page (cameras.lay, FECameraSelect 0x4bf2a0 / FECameraPicture 0x4bf730): a select makes its slot the
   current one (Camera.Current); a picture puts its view into the current slot (0x4bf920) and is highlighted
   while any slot uses it. Defaults as config key 0x148: views 0, 1, 2, 3. */
int g_cam_slots[4] = {0, 1, 2, 3};
static int s_cam_cur;
/* CD player playlist (cdplayer.lay; config key 0x3c NUMPLAYLISTSONGS, the race music): track indices of the
   game's in-race songs ("game*"); the available list shows all of them. Default and RESETLIST: all, in order. */
#define PL_MAX 40
static int s_pl[PL_MAX], s_npl = -1, s_av[PL_MAX], s_nav, s_av_sel, s_pl_sel;   /* Graphics.ViewDistance: index into the race's view distance list (300/500/800/1200 m) */
static char s_path[320];

static int acc_eq(const char *acc, const char *name) {
    int l = strlen(name);
    return !strncmp(acc, name, l) && (acc[l] == 0 || acc[l] == '(');
}

static void pl_init(void) {
    if (s_nav) return;
    for (int i = 0; i < music_count() && s_nav < PL_MAX; i++)
        if (!strncmp(music_id(i), "game", 4)) s_av[s_nav++] = i;
    if (s_npl < 0) {
        for (int i = 0; i < s_nav; i++) s_pl[i] = s_av[i];
        s_npl = s_nav;
    }
}

static void pl_apply(void) {
    pl_init();
    music_set_playlist(s_pl, s_npl, s_cd_opt);
}

static void fmt_ms(char *o, int n, int s) { snprintf(o, n, "%02d:%02d", s / 60, s % 60); }

void options_apply(void) {
    music_set_volume(0.55f * s_lvl[0].v / 127.0f);
    g_audio_sfx = s_lvl[1].v / 127.0f;
    g_audio_engine = s_lvl[2].v / 127.0f;
    g_audio_speech = s_lvl[3].v / 127.0f;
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
    fprintf(f, "Stick.Sensitivity %d\nStick.SteerDeadZone %d\nStick.PedalDeadZone %d\n", g_steer_sens, g_steer_dz, g_pedal_dz);
    if (s_npl >= 0) {
        fprintf(f, "CDPlayer.List %d", s_npl);
        for (int i = 0; i < s_npl; i++) fprintf(f, " %s", music_id(s_pl[i]));
        fprintf(f, "\n");
    }
    fclose(f);
}

void options_init(const char *base) {
    int def[DISP_N];
    memcpy(def, g_disp, sizeof(def));
    snprintf(s_path, sizeof(s_path), "%ssave/options.cfg", base);
    FILE *f = fopen(s_path, "r");
    if (f) {
        char k[48];
        int a, b;
        char line[512];
        while (fgets(line, sizeof(line), f)) {
            if (!strncmp(line, "CDPlayer.List", 13)) {   /* count, then track ids */
                char *q = line + 13, id[16];
                int k;
                s_npl = 0;
                if (sscanf(q, "%d%n", &a, &k) != 1) continue;
                q += k;
                while (s_npl < PL_MAX && sscanf(q, "%15s%n", id, &k) == 1) {
                    q += k;
                    for (int i = 0; i < music_count(); i++) if (!strcmp(music_id(i), id)) { s_pl[s_npl++] = i; break; }
                }
                continue;
            }
            if (sscanf(line, "Display %d %d", &a, &b) == 2) { if (a >= 0 && a < DISP_N) g_disp[a] = b; continue; }
            if (sscanf(line, "%47s %d", k, &a) != 2) continue;
            for (int i = 0; i < 5; i++) if (!strcmp(k, s_lvl[i].acc)) s_lvl[i].v = a < 0 ? 0 : a > 127 ? 127 : a;
            if (!strcmp(k, "Audio.Mode")) s_mode = a & 1;
            if (!strcmp(k, "Audio.Quality")) s_quality = a % 3;
            if (!strcmp(k, "CDPlayer.Options")) s_cd_opt = a & 1;
            if (!strcmp(k, "CDPlayer.View")) s_cd_view = a >= 0 && a < 3 ? a : 0;
            if (!strcmp(k, "Graphics.ViewDistance")) g_opt_view = a & 3;
            if (!strncmp(k, "Camera.", 7) && k[7] >= '1' && k[7] <= '4') g_cam_slots[k[7] - '1'] = a & 3;
            if (!strcmp(k, "Stick.Sensitivity")) g_steer_sens = a;
            if (!strcmp(k, "Stick.SteerDeadZone")) g_steer_dz = a;
            if (!strcmp(k, "Stick.PedalDeadZone")) g_pedal_dz = a;
        }
        fclose(f);
    }
    stick_clamp();
    for (int i = 0; i < DISP_N; i++)   /* hidden HUD settings: always the PSP defaults */
        if (i != DISP_UNITS && i != DISP_REARVIEW) g_disp[i] = def[i];
    options_apply();
    pl_apply();
}

int options_text(const char *acc, char *o, int n) {
    for (int i = 0; i < 5; i++)
        if (acc_eq(acc, s_lvl[i].acc)) { snprintf(o, n, "%d%%", (s_lvl[i].v * 100 + 63) / 127); return 1; }
    if (acc_eq(acc, "Audio.Mode")) { snprintf(o, n, "%s", fe_str(1500 + s_mode)); return 1; }
    if (acc_eq(acc, "Audio.Quality")) { static const int q[3] = {1504, 1503, 1502}; snprintf(o, n, "%s", fe_str(q[s_quality])); return 1; }
    if (acc_eq(acc, "CDPlayer.Options")) { snprintf(o, n, "%s", fe_str(s_cd_opt ? 1855 : 1856)); return 1; }
    if (acc_eq(acc, "CDPlayer.View")) { snprintf(o, n, "%s", fe_str(1850 + s_cd_view)); return 1; }
    if (acc_eq(acc, "CDPlayer.Title") || acc_eq(acc, "CDPlayer.SelectedList")) {
        int t = music_current();
        char a[8];
        if (!strcmp(acc, "CDPlayer.Title(STATUS)")) snprintf(o, n, "%s", fe_str(t >= 0 ? 10327 : 10328));
        else if (!strcmp(acc, "CDPlayer.Title(TRACKPLAY)")) {   /* "(playlist number) length", as 10318 "(03) 03:15" */
            if (t < 0) { o[0] = 0; return 1; }
            int k = 0;
            pl_init();
            for (int i = 0; i < s_npl; i++) if (s_pl[i] == t) { k = i + 1; break; }
            fmt_ms(a, sizeof(a), music_seconds(t));
            if (k) snprintf(o, n, "(%02d) %s", k, a); else snprintf(o, n, "%s", a);
        } else if (!strcmp(acc, "CDPlayer.Title(SONGTIMEREMAIN)")) {   /* per CDPlayer.View: 1850 track time elapsed,
                                                                         1851 track remaining, 1852 total remaining */
            if (t < 0) { o[0] = 0; return 1; }
            int len = music_seconds(t), e = music_elapsed(), v = len > e ? len - e : 0;
            if (s_cd_view == 0) v = e;
            if (s_cd_view == 2) {
                int k = -1;
                for (int i = 0; i < s_npl; i++) if (s_pl[i] == t) { k = i; break; }
                if (k >= 0) for (int i = k + 1; i < s_npl; i++) v += music_seconds(s_pl[i]);
            }
            fmt_ms(o, n, v);
        } else if (!strcmp(acc, "CDPlayer.SelectedList(TOTALPLAY)")) {   /* playlist length ("total time: .. m:s") */
            pl_init();
            int tot = 0;
            for (int i = 0; i < s_npl; i++) tot += music_seconds(s_pl[i]);
            fmt_ms(o, n, tot);
        } else if (acc_eq(acc, "CDPlayer.Title")) snprintf(o, n, "%s", t >= 0 ? music_title(t) : "");
        else o[0] = 0;
        return 1;
    }
    { int *p = stick_row(acc); if (p) { snprintf(o, n, p == &g_steer_sens ? "%d" : "%d%%", *p); return 1; } }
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
    { int *p = stick_row(acc); if (p) { *p += p == &g_steer_sens ? d : d * 5; stick_clamp(); options_save(); return 1; } }
    for (int i = 0; i < 5; i++)
        if (acc_eq(acc, s_lvl[i].acc)) {
            int v = s_lvl[i].v + d * 8;
            s_lvl[i].v = v < 0 ? 0 : v > 127 ? 127 : v;
            options_apply();
            options_save();
            return 1;
        }
    if (acc_eq(acc, "CDPlayer.View")) { s_cd_view = (s_cd_view + d + 3) % 3; options_save(); return 1; }
    int *p = acc_eq(acc, "Audio.Mode") ? &s_mode : acc_eq(acc, "CDPlayer.Options") ? &s_cd_opt : NULL;
    if (p) { *p ^= 1; options_save(); pl_apply(); return 1; }
    if (acc_eq(acc, "Audio.Quality")) { s_quality = (s_quality + d + 3) % 3; options_save(); return 1; }
    if (acc_eq(acc, "Graphics.ViewDistance")) { g_opt_view = (g_opt_view + d + 4) & 3; options_save(); return 1; }
    if (acc_eq(acc, "CDPlayer.Title")) { pl_apply(); music_play("list"); return 1; }
    if (!strncmp(acc, "CamSel(", 7)) { s_cam_cur = atoi(acc + 7) & 3; return 1; }
    if (!strncmp(acc, "CamPic(", 7)) { g_cam_slots[s_cam_cur] = atoi(acc + 7) & 3; options_save(); return 1; }
    return 0;
}

/* ---- option pages trimmed for the PSP (port decision) ----
   Hidden: force feedback, predefined keys and advanced controls (horn, lights, turn signals, look keys: no buttons
   for them), look behind and default controls; the PC graphics settings (resolution, wide screen, car detail,
   lighting, world quality, gamma, lens flare, sky, headlights: fixed on the PSP) with their sub tabs, the top
   graphics tab opens the page with the view distance; audio speech / ambient levels, 3D audio and quality (no
   speech or ambience in the port, fixed 44.1 kHz stereo); the HUD settings except speed units and rear view mirror
   (their values stay at the defaults, see options_init). A hidden control takes the controls of its row along
   (labels, percent readouts: same y within 2 pixels, tabs excepted). */
static int opt_hide(const char *screen, const FeCtl *c) {
    static const char *acc[] = {"Graphics.Resolutions", "Graphics.WideScreen", "Graphics.CarDetail", "Graphics.CarChrome",
                                "Graphics.SpecialFX", "Audio.AmbientLevel", "Audio.Mode", "Audio.Quality",
                                "Controller.LookBehind"};
    static const char *dest[] = {"opt_forcefeedback", "opt_funckeys", "opt_fluffctrl", "opt_graphicsettings"};
    (void)screen;
    if (c->type == CT_TAB) {
        for (unsigned i = 0; i < sizeof(dest) / sizeof(dest[0]); i++) if (!strcmp(c->dest, dest[i])) return 1;
        return !strcmp(c->dest, "opt_advgraphics") && c->y > 20;   /* the graphics sub tab (the top tab stays) */
    }
    if (!strcmp(c->cb, "DEFAULTCONTROLS")) return 1;
    /* HUD: the PSP layout is fixed; only the speed units and the rear view mirror stay selectable */
    if (!strncmp(c->acc, "Display.", 8)) return !acc_eq(c->acc, "Display.SpeedUnits") && !acc_eq(c->acc, "Display.RearView");
    for (unsigned i = 0; i < sizeof(acc) / sizeof(acc[0]); i++) if (acc_eq(c->acc, acc[i])) return 1;
    return 0;
}

void options_filter(const char *screen, FeCtl *c, int n) {
    if (strncmp(screen, "opt_", 4)) return;
    /* the rows of the setting column (combos), top down, before hiding: the kept ones move up into the first slots */
    int slot[24], ns = 0, col = -1;
    for (int i = 0; i < n; i++)
        if (c[i].type == CT_COMBO && (col < 0 || c[i].x == col) && ns < 24) { col = c[i].x; slot[ns++] = c[i].y; }
    for (int a = 1; a < ns; a++) for (int b = a; b > 0 && slot[b] < slot[b - 1]; b--) { int t = slot[b]; slot[b] = slot[b - 1]; slot[b - 1] = t; }
    for (int i = 0; i < n; i++) {
        if (!c[i].type || !opt_hide(screen, &c[i])) continue;
        if (c[i].type != CT_TAB) {
            for (int j = 0; j < n; j++)
                if (j != i && c[j].type && c[j].type != CT_TAB && c[j].y >= c[i].y - 2 && c[j].y <= c[i].y + 2)
                    c[j].type = 0;
        }
        c[i].type = 0;
    }
    for (int i = 0; i < n; i++)
        if (c[i].type == CT_TAB && !strcmp(c[i].dest, "opt_advgraphics")) snprintf(c[i].dest, sizeof(c[i].dest), "opt_graphicsettings");
    if (strcmp(screen, "opt_graphicsettings") && strcmp(screen, "opt_display")) return;
    int k = 0;
    for (int s = 0; s < ns; s++) {
        int y = slot[s], ctl = -1;
        for (int i = 0; i < n; i++) if (c[i].type == CT_COMBO && c[i].x == col && c[i].y == y) ctl = i;
        if (ctl < 0) continue;   /* hidden */
        int to = slot[k++];
        if (to == y) continue;
        for (int j = 0; j < n; j++)
            if (c[j].type && c[j].type != CT_TAB && c[j].x <= col && c[j].y >= y - 2 && c[j].y <= y + 2) c[j].y += to - y;
    }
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

/* the CD player's lists: song titles (the lists are narrow; artist and length are shown for the selection by
   CDPlayer.SelectedList(TOTALPLAY)) */
int options_list(const char *acc, int i, char *o, int n) {
    int av = acc_eq(acc, "CDPlayer.AvailableList");
    if (!av && !acc_eq(acc, "CDPlayer.SelectedList")) return -1;
    pl_init();
    int cnt = av ? s_nav : s_npl;
    if (i >= 0 && i < cnt) {
        const char *t = music_title(av ? s_av[i] : s_pl[i]), *e = strstr(t, " / ");
        snprintf(o, n, "%.*s", e ? (int)(e - t) : (int)strlen(t), t);
    }
    return cnt;
}

int options_list_sel(const char *acc, int set) {
    int av = acc_eq(acc, "CDPlayer.AvailableList");
    if (!av && !acc_eq(acc, "CDPlayer.SelectedList")) return -2;
    pl_init();
    int *p = av ? &s_av_sel : &s_pl_sel, cnt = av ? s_nav : s_npl;
    if (set >= 0 && set < cnt) *p = set;
    return *p < cnt ? *p : 0;
}

float options_value(const char *acc) {
    for (int i = 0; i < 5; i++) if (acc_eq(acc, s_lvl[i].acc)) return s_lvl[i].v / 127.0f;
    { int *p = stick_row(acc); if (p) return p == &g_steer_sens ? (*p - 1) / 9.0f : *p / (p == &g_steer_dz ? 50.0f : 60.0f); }
    return -1;
}

int options_callback(const char *cb) {
    /* the player plays the playlist (the race music) */
    if (!strcmp(cb, "PLAYSONG")) { pl_apply(); music_play("list"); return -1; }
    if (!strcmp(cb, "SKIPFWD") || !strcmp(cb, "SKIPBK")) {
        if (music_current() < 0) { pl_apply(); music_play("list"); }
        else music_skip(cb[4] == 'F' ? 1 : -1);
        return -1;
    }
    if (!strcmp(cb, "STOPSONG")) { music_play(""); return -1; }
    if (!strcmp(cb, "DEFAULTCONTROLS")) return -1;
    if (!strcmp(cb, "SHOWPLAYLISTPANEL")) { fe_goto("opt_cdplayer"); return -1; }
    if (!strcmp(cb, "HIDEPLAYLISTPANEL")) { fe_back(1); return -1; }
    pl_init();
    if (!strcmp(cb, "ADDSONG") && s_nav && s_npl < PL_MAX) {
        s_pl[s_npl++] = s_av[s_av_sel < s_nav ? s_av_sel : 0];
        s_pl_sel = s_npl - 1;
    } else if (!strcmp(cb, "REMOVESONG") && s_npl > 0) {
        int k = s_pl_sel < s_npl ? s_pl_sel : s_npl - 1;
        memmove(s_pl + k, s_pl + k + 1, (s_npl - k - 1) * sizeof(int));
        s_npl--;
        if (s_pl_sel >= s_npl && s_pl_sel > 0) s_pl_sel--;
    } else if (!strcmp(cb, "CLEARALL")) {
        s_npl = s_pl_sel = 0;
    } else if (!strcmp(cb, "RESETLIST")) {
        for (int i = 0; i < s_nav; i++) s_pl[i] = s_av[i];
        s_npl = s_nav;
        s_pl_sel = 0;
    } else return CB_UNKNOWN;
    pl_apply();
    options_save();
    return -1;
    return CB_UNKNOWN;
}
