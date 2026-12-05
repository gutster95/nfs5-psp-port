/* Car setup (carsetup.lay): the FEFloatAccessors of 0x4f29a0 with their ranges and steps. The values reach the
 * original vehicle derivation (orig.c ospecs_derive, Sim_DeriveFields 0x49cb50) as the res+0x114.. tuning
 * words. They are kept per owned car in the profile; races without a profile car use the defaults. */
#include <stdio.h>
#include <string.h>
#include "fe.h"
#include "fe_game.h"

typedef struct { const char *acc; float lo, hi, step, def; } TuneDef;
static const TuneDef T[TUNE_N] = {
    {"FDownForce", 0, 100, 1, 50},       {"RDownForce", 0, 100, 1, 50},     {"BrakeBias", 30, 70, 1, 50},
    {"RideHeight", -20, 20, 1, 0},       {"Suspension", -30, 30, 1, 0},     {"SteeringToe", -5, 5, 0.1f, 0},
    {"ShockRate", 0.7f, 1.5f, 0.01f, 1}, {"FTirePressure", 25, 45, 1, 30}, {"RTirePressure", 25, 45, 1, 30},
    /* gearratio.lay: offsets added to the .sim ratios; Gear0 reverse, Gear1..6 first..sixth, Gear7 final drive */
    {"Gear0", -0.5f, 0.5f, 0.05f, 0},    {"Gear1", -0.5f, 0.5f, 0.05f, 0},  {"Gear2", -0.45f, 0.45f, 0.05f, 0},
    {"Gear3", -0.4f, 0.405f, 0.05f, 0},  {"Gear4", -0.35f, 0.35f, 0.05f, 0}, {"Gear5", -0.3f, 0.3f, 0.05f, 0},
    {"Gear6", -0.25f, 0.25f, 0.05f, 0},  {"Gear7", -0.5f, 0.5f, 0.05f, 0},
};

void tune_default(float *t) { for (int i = 0; i < TUNE_N; i++) t[i] = T[i].def; }

/* carsetup.lay buttons: SAVESETTINGS / LOADSETTINGS copy the setup to / from the record's second set (0x4ef4e0 /
   0x4ef4c0), DEFAULTSETTINGS resets it (0x4ef500), TESTDRIVECHECK drives it (testdrivecarsetup, 0x4f1a90) */
int tune_callback(const char *cb) {
    float *t = career_tune();
    int save = !strcmp(cb, "SAVESETTINGS"), load = !strcmp(cb, "LOADSETTINGS"), def = !strcmp(cb, "DEFAULTSETTINGS");
    if (!save && !load && !def) {
        if (!strcmp(cb, "TESTDRIVECHECK")) { if (t) fe_goto("testdrivecarsetup"); return -1; }
        return CB_UNKNOWN;
    }
    if (!t) return -1;
    if (save) memcpy(t + TUNE_N, t, TUNE_N * sizeof(float));
    if (load) memcpy(t, t + TUNE_N, TUNE_N * sizeof(float));
    if (def) tune_default(t);
    career_save();
    return -1;
}

static int tune_idx(const char *acc) {
    for (int i = 0; i < TUNE_N; i++) {
        int l = strlen(T[i].acc);
        if (!strncmp(acc, T[i].acc, l) && (acc[l] == 0 || acc[l] == '(')) return i;
    }
    return -1;
}

int tune_text(const char *acc, char *o, int n) {
    int i = tune_idx(acc);
    float *t = career_tune();
    if (i < 0 || !t) return 0;
    int dec = T[i].step >= 1 ? 0 : T[i].step >= 0.1f ? 1 : 2;
    float v = t[i];
    if (v > -0.005f && v < 0.005f) v = 0;   /* no "-0.00" */
    snprintf(o, n, i >= 9 && v > 0 ? "+%.*f" : "%.*f", dec, v);
    return 1;
}

float tune_value(const char *acc) {
    int i = tune_idx(acc);
    float *t = career_tune();
    if (i < 0 || !t) return -1;
    return (t[i] - T[i].lo) / (T[i].hi - T[i].lo);
}

int tune_step(const char *acc, int d) {
    int i = tune_idx(acc);
    float *t = career_tune();
    if (i < 0) return 0;
    if (!t) return 1;
    float v = t[i] + d * T[i].step;
    if (v < T[i].lo) v = T[i].lo;
    if (v > T[i].hi) v = T[i].hi;
    /* keep the steps exact (0.1 / 0.01 accumulate errors): snap to the default's step grid */
    float q = (v - T[i].def) / T[i].step;
    v = T[i].def + (int)(q + (q < 0 ? -0.5f : 0.5f)) * T[i].step;
    t[i] = v < T[i].lo ? T[i].lo : v > T[i].hi ? T[i].hi : v;
    career_save();
    return 1;
}
