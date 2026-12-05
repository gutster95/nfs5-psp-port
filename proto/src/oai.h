/* The original NFS5 AI drivers (Porsche.exe), ported to C for the PSP.
 *
 * Source: the prsche-disasm recovery (MIT, iteration 012 `race/original_ai`): the track node graph [0x628bc0]
 * (TrackNodes_Step 0x4817d0, _JunctionAhead 0x4816f0, _Locate 0x481400, TrackLocator_Update 0x474440), the
 * racing line, the AI car data (Ais_Load 0x49ca30) and the planners AI_TargetSpeed 0x40b650 and
 * AI_Drive 0x40bfe0, called from Car_ReadInputs for AI cars. The graph and the per-model tables are built by
 * the converter (tools/ai_data.py -> tracks/<name>.ai). Original world coordinates (unmirrored). */
#ifndef OAI_H
#define OAI_H
#include "orig.h"

typedef struct {
    float pos[3], up[3], fwd[3], lat[3];
    uint32_t flags;
    int32_t lanes[2];
    float half_width[2], lane_width[2];
} OaNode;
typedef struct { int32_t node, section; float weight; int32_t end; } OaEnd;
typedef struct { OaEnd ends[2]; int32_t jstart, jend; } OaSection;
typedef struct {
    int nends;
    int16_t slot[8][2];          /* (section, end) or -1 */
    float centre[3], progress;
    int nnear;
    const int32_t *near;         /* pairs (node, f32 bits of the distance^2) */
} OaJunction;
typedef struct {
    char name[12];
    float look, width_ref;
    int32_t ranges[10][2];
    float factors[10];
    float look_ahead[24], corner_speed[40];   /* .ais +0x20, +0x80 after Ais_Load */
} OaModel;
typedef struct {
    int nnodes, nsections, njunctions, nmodels;
    int start, finish, lap_nodes, lap_end, has_start;
    OaNode *node;
    uint8_t *near_j, *end_j;
    int16_t *section_of;         /* per node: first section containing it */
    OaSection *section;
    OaJunction *junction;
    float (*line)[2];
    OaModel *model;
    void *blob;
} OaTrack;
int oai_load(OaTrack *t, const char *path);   /* 0 = ok */
void oai_free(OaTrack *t);
const OaModel *oai_model(const OaTrack *t, const char *name);   /* falls back to "default" */

int oai_step(const OaTrack *t, int node, int delta, int branch);   /* TrackNodes_Step */
int oai_locate(const OaTrack *t, const float pos[3], int hint);    /* TrackNodes_Locate */
float oai_fraction(const OaTrack *t, int node);                   /* lap fraction (0x481b70) */

/* the AI fields of one car */
typedef struct {
    int node, section;           /* locator car+8: node, branch section +0xc */
    int junction, branch;        /* +0xe94 (-1 none), +0xe98 */
    int klass;                   /* +0xe9c */
    float skill, target;         /* +0xea0, +0xeb8 */
    int stuck;                   /* +0xea4 */
    float pull;                  /* +0x1078 */
    int order;                   /* +0x528 */
    float progress;              /* +0xaf8 */
    int laps; float last_fraction;
    float skill154[8];           /* res+0x154: driver skill values, then ranges */
    float look_140;              /* carSpecs +0x140 times the track look factor */
    const OaModel *m;
    int event;                   /* +0xd8b: 5 = reset request */
    int racer;                   /* flags_52c bit 0 */
} OaCar;

/* global AI options */
extern int g_oai_skill;          /* SKILL [0x6573f4]: 0 beginner, 1 advanced, 2 expert */
extern int g_oai_reverse;        /* [0x657430] backward direction */
extern int g_oai_mode;           /* [0x6573e8]: 3 disables the catch-up */

void oai_car_init(OaCar *a, const OaTrack *t, const OSpecs *s, const OaModel *m, const float pos[3], int racer);
/* the locate step for car c (prio 6) and its lap progress */
void oai_track_locate(OaCar *a, const OaTrack *t, const OCar *c);
/* AI_TargetSpeed + AI_Drive for car `me` of n (order: all cars by progress); writes in_gas/in_brake/in_steer and
   may set the gear (the first gear at the green light). player: index of the player car (catch-up) */
void oai_plan(OaCar **ai, OCar **cars, int n, int me, int player, const OaTrack *t);

/* start grid (FUN_00410580 + Car_PlaceOnNode 0x49b090) ahead of node `start` (the race: t->start):
   grid value g of `racers` (player = racers) */
void oai_grid_slot(const OaTrack *t, int start, int racers, int g, float pos[3], float ax[3][3], int *node);
#endif
