/* The original NFS5 AI drivers (see oai.h). Single precision; the original's x87 intermediates are not kept. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "oai.h"
#include "load.h"

int g_oai_skill;
int g_oai_mode;
int g_oai_reverse;   /* [0x657430]: backward direction (set by oai_load from the .ai flags) */
#define NO_J 0xff
#define NEAR_R2 (90.0f * 90.0f)
#define DEG 57.290000915527344f
#define K16 (1.0f / 65536.0f)

uint32_t orig_rand(void);   /* orig.c: the shared LCG */

static float bitsf(int32_t b) { union { int32_t i; float f; } u; u.i = b; return u.f; }
static inline float dot3(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static inline void normalize3(float *v) {
    float l = sqrtf(dot3(v, v));
    if (l > 0) { float k = 1.0f / l; v[0] *= k; v[1] *= k; v[2] *= k; }
}
static inline int fistp(float v) { return (int)rintf(v); }

/* ------------------------------------------------------------------------------------------------ load -- */
int oai_load(OaTrack *t, const char *path) {
    memset(t, 0, sizeof(*t));
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc(len);
    if (!b) { fclose(f); return LOAD_NOMEM; }
    if (fread(b, 1, len, f) != (size_t)len) { fclose(f); free(b); return -3; }
    fclose(f);
    int32_t h[11];
    memcpy(h, b, sizeof(h));
    if (memcmp(b, "NF5A", 4) || h[1] != 1) { free(b); return -4; }
    t->blob = b;
    t->nnodes = h[2]; t->nsections = h[3]; t->njunctions = h[4]; t->nmodels = h[5];
    t->start = h[6]; t->finish = h[7]; t->lap_nodes = h[8]; t->lap_end = h[9]; t->has_start = h[10] & 1;
    g_oai_reverse = (h[10] & 2) != 0;
    size_t o = 64;
    t->node = (OaNode *)(b + o); o += sizeof(OaNode) * t->nnodes;
    t->near_j = b + o; t->end_j = b + o + t->nnodes; o += (2 * t->nnodes + 3) & ~3;
    t->section = (OaSection *)(b + o); o += sizeof(OaSection) * t->nsections;
    t->junction = calloc(t->njunctions ? t->njunctions : 1, sizeof(OaJunction));
    t->section_of = malloc(sizeof(int16_t) * (t->nnodes ? t->nnodes : 1));
    t->model = calloc(t->nmodels ? t->nmodels : 1, sizeof(OaModel));
    if (!t->junction || !t->section_of || !t->model) { oai_free(t); return LOAD_NOMEM; }
    for (int j = 0; j < t->njunctions; j++) {
        OaJunction *J = &t->junction[j];
        int32_t n; memcpy(&n, b + o, 4); o += 4;
        J->nends = n;
        memcpy(J->slot, b + o, 32); o += 32;
        memcpy(J->centre, b + o, 12); memcpy(&J->progress, b + o + 12, 4); o += 16;
        memcpy(&n, b + o, 4); o += 4;
        J->nnear = n;
        J->near = (const int32_t *)(b + o); o += 8 * n;
    }
    t->line = (float (*)[2])(b + o); o += 8 * t->nnodes;
    for (int m = 0; m < t->nmodels; m++) {
        OaModel *M = &t->model[m];
        memcpy(M->name, b + o, 12); M->name[11] = 0;
        memcpy(&M->look, b + o + 12, 4); memcpy(&M->width_ref, b + o + 16, 4);
        memcpy(M->ranges, b + o + 20, 80); memcpy(M->factors, b + o + 100, 40);
        o += 140;
        memcpy(M->look_ahead, b + o + 0x20, 96);
        memcpy(M->corner_speed, b + o + 0x80, 160);
        o += 0x130;
    }
    if (o > (size_t)len) { oai_free(t); return -6; }
    for (int i = 0; i < t->nnodes; i++) t->section_of[i] = -1;
    for (int s = t->nsections - 1; s >= 0; s--)
        for (int k = t->section[s].ends[0].node; k <= t->section[s].ends[1].node && k < t->nnodes; k++)
            if (k >= 0) t->section_of[k] = (int16_t)s;
    /* first match wins: rerun in order for overlapping sections */
    for (int i = 0; i < t->nnodes; i++) t->section_of[i] = -1;
    for (int s = 0; s < t->nsections; s++)
        for (int k = t->section[s].ends[0].node; k <= t->section[s].ends[1].node && k < t->nnodes; k++)
            if (k >= 0 && t->section_of[k] < 0) t->section_of[k] = (int16_t)s;
    /* backward circuits (no start scene): the grid starts `start` nodes behind node 0 (0x410580) */
    if (g_oai_reverse && !t->has_start) t->start = oai_step(t, 0, -t->start, -1);
    return 0;
}
void oai_free(OaTrack *t) {
    free(t->junction); free(t->section_of); free(t->model); free(t->blob);
    memset(t, 0, sizeof(*t));
}
static int ieq(const char *a, const char *b) {
    for (; *a && *b; a++, b++) {
        char x = *a, y = *b;
        if (x >= 'a' && x <= 'z') x -= 32;
        if (y >= 'a' && y <= 'z') y -= 32;
        if (x != y) return 0;
    }
    return *a == *b;
}
const OaModel *oai_model(const OaTrack *t, const char *name) {
    const OaModel *def = NULL;
    for (int i = 0; i < t->nmodels; i++) {
        if (ieq(t->model[i].name, name)) return &t->model[i];
        if (ieq(t->model[i].name, "default")) def = &t->model[i];
    }
    return def ? def : (t->nmodels ? &t->model[0] : NULL);
}

/* ---------------------------------------------------------------------------------------------- queries -- */
static int section_of(const OaTrack *t, int node) {
    return node >= 0 && node < t->nnodes ? t->section_of[node] : -1;
}
static float dist2(const OaTrack *t, int node, const float *pos) {
    const float *p = t->node[node].pos;
    float dz = p[2] - pos[2], dx = p[0] - pos[0];
    return dz * dz + dx * dx;
}
int oai_step(const OaTrack *t, int node, int delta, int branch) {   /* 0x4817d0 */
    int sec = section_of(t, node);
    if (sec < 0) return node;
    int target = delta + node;
    for (int guard = 0; guard < 64; guard++) {
        const OaSection *s = &t->section[sec];
        int first = s->ends[0].node, last = s->ends[1].node;
        if (first <= target && target <= last) {
            if (t->nnodes <= target) target = t->nnodes - 1;
            return target < 0 ? 0 : target;
        }
        int boundary = last < target ? last : first;
        int j = (int8_t)t->end_j[boundary];
        if (j < 0) return boundary;
        const OaJunction *J = &t->junction[j];
        if (branch < 0) {
            int dir = delta < 1;
            for (int k = 0; k < J->nends; k++) {
                int si = J->slot[k][0], e = J->slot[k][1];
                if (si >= 0 && t->section[si].ends[e].end == dir) branch = k;
            }
            if (branch < 0) return node;
        }
        if (branch >= 8 || J->slot[branch][0] < 0) return node;
        const OaEnd *end = &t->section[J->slot[branch][0]].ends[J->slot[branch][1]];
        target = end->node + (target - boundary) - 1;
        if (end->section < 0) return node;
        sec = end->section;
        branch = -1;
    }
    return node;
}
static int junction_ahead(const OaTrack *t, int node, int delta) {   /* 0x4816f0 */
    int si = section_of(t, node);
    if (si < 0) return -1;
    const OaSection *s = &t->section[si];
    int target = delta + node;
    if (target < s->ends[0].node || s->ends[1].node < target) {
        int b = s->ends[1].node < target ? s->ends[1].node : s->ends[0].node;
        int j = t->end_j[b];
        if (j != NO_J && (int8_t)j >= 0) return j;
    }
    return -1;
}
static int walk_range(const OaTrack *t, int first, int last, const float *pos, int hint) {   /* 0x4812c0 */
    int cur = hint;
    if (hint < first || last < hint) cur = dist2(t, last, pos) <= dist2(t, first, pos) ? last : first;
    if (cur == -1) return -1;
    for (;;) {
        float d = dist2(t, cur, pos);
        if (cur < last && dist2(t, cur + 1, pos) < d) { cur++; continue; }
        if (cur <= first) return cur;
        if (dist2(t, cur - 1, pos) < d) cur--;
        else return cur;
    }
}
static int near_junction_node(const OaTrack *t, const float *pos, int j) {   /* 0x481190 */
    const OaJunction *J = &t->junction[j];
    const int32_t *l = J->near;
    int n = J->nnear;
    if (n <= 0) return 0;
    float dz = J->centre[2] - pos[2], dx = J->centre[0] - pos[0], d = dz * dz + dx * dx;
    float k = NEAR_R2 - 7056.0f, hi = k + d, lo = d - k;
    if (lo < 0) lo = 0;
    int i = 0;
    if (bitsf(l[1]) < lo) {
        while (i < n) {
            float next = i + 1 < n ? bitsf(l[2 * (i + 1) + 1]) : INFINITY;
            i++;
            if (!(next < lo)) break;
        }
    }
    if (i == n) return l[2 * (i - 1)];
    float best = bitsf(0x7e967699);
    int res = 0;
    for (; i < n; i++) {
        if (!(bitsf(l[2 * i + 1]) < hi)) return res;
        float d2 = dist2(t, l[2 * i], pos);
        if (d2 < best) { best = d2; res = l[2 * i]; }
    }
    return res;
}
int oai_locate(const OaTrack *t, const float pos[3], int hint) {   /* 0x481400 */
    int n = t->nnodes;
    if (n <= 0) return 0;
    int h = hint < 0 || hint >= n ? 0 : hint;
    if (16384.0f < dist2(t, h, pos)) {
        float best = 1.9e38f;
        h = 0;
        for (int i = 0; i < n; i += 8) {
            float d = dist2(t, i, pos);
            if (d < best) { best = d; h = i; }
        }
    }
    int j = t->near_j[h];
    if (j != NO_J) h = near_junction_node(t, pos, (int8_t)j < 0 ? j : j);
    int prev = -1, cur = h, it = 0;
    for (;;) {
        if (prev == cur) return cur;
        it++;
        float d = cur < n - 1 ? dist2(t, cur, pos) : dist2(t, cur % n, pos);
        int next, fwd;
        if (cur < n - 2) { next = cur + 1; fwd = dist2(t, cur + 1, pos) < d; }
        else { next = (cur + 1) % n; fwd = dist2(t, next, pos) < d; }
        if (!fwd) {
            if (cur < 1) {
                int c2 = cur + n - 1;
                int v = dist2(t, c2 % n, pos) < d ? c2 : cur + n;
                next = (n + v) % n;
            } else next = dist2(t, cur - 1, pos) < d ? cur - 1 : cur;
        }
        if (999 < it) return next;
        prev = cur;
        cur = next;
    }
}
static int locator_update(const OaTrack *t, int old, int section, const float *pos) {   /* 0x474440 */
    int own = section_of(t, old);
    if (own >= 0 && section >= 0 && section < t->nsections && t->nsections > 1) {
        const OaSection *a = &t->section[own], *b = &t->section[section];
        int na = walk_range(t, a->ends[0].node, a->ends[1].node, pos, old);
        int nb = walk_range(t, b->ends[0].node, b->ends[1].node, pos, old);
        return dist2(t, na, pos) < dist2(t, nb, pos) ? na : nb;
    }
    return oai_locate(t, pos, old);
}
float oai_fraction(const OaTrack *t, int node) {   /* 0x481b70 interpolation */
    int si = section_of(t, node);
    if (si < 0) return 0;
    const OaSection *s = &t->section[si];
    float start = s->jstart >= 0 ? t->junction[s->jstart].progress : 0;
    float end = s->jend >= 0 ? t->junction[s->jend].progress : 0;
    if (end <= 0.01f) end = 1.0f;
    int len = s->ends[1].node - s->ends[0].node + 1;
    return (end - start) * ((float)(node - s->ends[0].node) / (float)len) + start;
}

/* --------------------------------------------------------------------------------------------- planner -- */
/* the lap fraction in the race direction (0x416310: reverse = 1 - f; on circuits exactly 1 -> 0) */
static float race_fraction(const OaTrack *t, int node) {
    float f = oai_fraction(t, node);
    if (g_oai_reverse) { f = 1.0f - f; if (!t->has_start && f == 1.0f) f = 0.0f; }   /* circuits (not LINEAR_TRACK) */
    return f;
}
void oai_car_init(OaCar *a, const OaTrack *t, const OSpecs *s, const OaModel *m, const float pos[3], int racer) {
    float sk[8];
    memcpy(sk, a->skill154, sizeof(sk));
    memset(a, 0, sizeof(*a));
    memcpy(a->skill154, sk, sizeof(sk));
    a->skill = 1.0f;
    a->junction = -1;
    a->section = -1;
    a->m = m;
    a->racer = racer;
    a->look_140 = OS_F(s, 0x140) * (m ? m->look : 1.0f);
    a->node = t->nnodes ? oai_locate(t, pos, 0) : 0;
    a->last_fraction = race_fraction(t, a->node);
}
void oai_track_locate(OaCar *a, const OaTrack *t, const OCar *c) {
    if (!t->nnodes) return;
    a->node = locator_update(t, a->node, a->section, c->pos);
    float f = race_fraction(t, a->node);
    if (f < a->last_fraction - 0.5f) a->laps++;
    else if (f > a->last_fraction + 0.5f) a->laps--;
    a->last_fraction = f;
    a->progress = (float)a->laps + f;
}

static float rand_unit(void) { return (float)orig_rand() * K16; }
static float rand_around(float value, float range) {
    float two = range + range, base = value - range;
    return base + (float)orig_rand() * two * K16;
}
static float width_factor(const OaTrack *t, int node, const OaModel *m) {
    const OaNode *n = &t->node[node];
    float w = (n->half_width[1] + n->half_width[0]) / (m ? m->width_ref : 12.0f);
    return !(1.0f > w) ? 1.0f : w;
}
static const float BRANCH2[2] = {0.55f, 0.7f};
static const float BRANCH3[2][2] = {{0.4f, 0.7f}, {0.5f, 0.8f}};
static const float CATCHUP_LEAD[3] = {1.0f, 0.07f, 0.03f};
static const float CATCHUP_FACTOR[3] = {1.0f, 0.98f, 0.95f};
extern const uint32_t ORIG_GRIP_TABLE[48], ORIG_GRIP_TABLE_AUTOBAHN[48];

static void target_speed(OaCar *a, const OCar *c, const OaTrack *t, float player_af8) {   /* 0x40b650 */
    const OSpecs *s = c->s;
    const OaModel *m = a->m;
    int node = a->node;
    const float *f0 = t->node[node].fwd;
    float wf = width_factor(t, node, m);
    float look = c->speed_35c * 0.2f * OS_F(s, 0x13c);
    if (!(23.0f > look)) look = 23.0f;
    int li = fistp(look);
    if (li < 0) li = 0;
    if (li > 23) li = 23;
    int ahead = fistp(m->look_ahead[li]);
    /* junction choice */
    int j = junction_ahead(t, node, g_oai_reverse ? -ahead : ahead);
    if (j >= 0 && a->junction != j) {
        float r = rand_unit();
        const OaJunction *J = &t->junction[j];
        int dir = g_oai_reverse, skill = g_oai_skill, matching = 0;
        if (skill < 2)
            for (int k = 0; k < J->nends; k++) {
                const OaEnd *e = &t->section[J->slot[k][0]].ends[J->slot[k][1]];
                if (e->end == dir) matching++;
            }
        a->junction = j;
        float cum = 0;
        for (int k = 0; k < J->nends; k++) {
            const OaEnd *e = &t->section[J->slot[k][0]].ends[J->slot[k][1]];
            if (e->end != dir) continue;
            float w = e->weight;
            int take = 0;
            if (skill >= 2) { cum += w; take = r <= cum; }
            else if (skill == 0 || skill == 1) {
                if (matching == 1) take = 1;
                else if (matching == 2) take = (r <= BRANCH2[skill]) == !(w < 0.5f);
                else if (matching == 3) {
                    float lo = BRANCH3[skill][0], hi = BRANCH3[skill][1];
                    take = (r <= lo && !(w < 0.4f)) || (lo < r && r <= hi && w < 0.4f && !(w < 0.3f)) || (hi < r && w < 0.3f);
                }
            }
            if (take) { a->branch = k; a->section = e->section; break; }
        }
    }
    /* corner angle within the look-ahead */
    float left = 0, right = 0;
    for (int k = 2; k <= ahead; k++) {
        int n = oai_step(t, node, g_oai_reverse ? -k : k, a->branch);
        if (n < 0) n = 0;
        if (n > t->nnodes - 1) n = t->nnodes - 1;
        const OaNode *rec = &t->node[n];
        float d = dot3(rec->fwd, f0);
        if (d > 1) d = 1;
        if (d < -1) d = -1;
        float ang = acosf(d) * DEG;
        if (0 <= dot3(rec->lat, f0)) { if (ang > right) right = ang; }
        else if (ang > left) left = ang;
    }
    float seg = 1.0f;
    for (int i = 0; i < 10; i++)
        if (m->ranges[i][0] < node && node < m->ranges[i][1]) seg = m->factors[i];
    float ang = (left + right) * OS_F(s, 0x144) * seg;
    if (!(115.0f > ang)) ang = 115.0f;
    float a3 = ang * 0.33333334f;
    int ci = fistp(a3);
    if (ci < 0) ci = 0;
    if (ci > 39) ci = 39;
    a->target = m->corner_speed[ci];
    float damage = (c->damage[2] + c->damage[0]) * 0.5f;
    a->target = a->target / (damage * 0.006666667f + 1.0f);
    /* surface grip */
    int alt = 0;   /* autobahn alternate table: where 0x473330 finds no overhead support (not ported: 0) */
    int surface = c->surface_464 & 15, tyre = OS_I(s, 0x1c0);
    const uint32_t *table = alt ? ORIG_GRIP_TABLE_AUTOBAHN : ORIG_GRIP_TABLE;
    float mn = alt ? (tyre == 2 ? 0.5f : 0.7f) : (tyre == 2 ? 0.6f : 0.8f);
    int col = tyre == 2 ? 2 : (tyre < 0 ? 0 : tyre > 2 ? 2 : tyre);
    float g = bitsf((int32_t)table[surface * 3 + col]);
    if (!(1.0f > g)) g = 1.0f;
    else if (!(mn <= g)) g = mn;
    a->target = g * a->target;
    /* skill factor by speed class */
    const float *rs = a->skill154;
    float def = rand_around(rs[3], rs[7]);
    int klass = !(a3 <= 20.0f) ? 0 : (!(a3 <= 10.0f) ? 1 : 2);
    if (a->klass != klass) {
        float value = rs[klass], range = rs[4 + klass];
        a->skill = value < rand_unit() ? rand_around(value, range) : def;
    }
    a->klass = klass;
    float v = a->skill * a->target * wf;
    a->target = v;
    /* catch-up: slower when leading the player */
    if (g_oai_mode != 3 && g_osched > 0) {
        int sk = g_oai_skill < 0 ? 0 : g_oai_skill > 2 ? 2 : g_oai_skill;
        float lead = a->progress - player_af8;
        float avg = player_af8 * 640000.0f / (float)g_osched;
        if (CATCHUP_LEAD[sk] < fabsf(lead) && 35.0f < avg && 0 < lead) a->target = v * CATCHUP_FACTOR[sk];
    }
}

static void drive(OaCar *a, OCar *c, OaCar **ai, OCar **cars, int n, const OaTrack *t) {   /* 0x40bfe0 */
    const OSpecs *s = c->s;
    int gear = c->gear_d82;
    int gi = gear > 1 ? gear : 2;
    float ratio = OS_F(s, 0x60 + 4 * gi);
    float av = ratio * a->target;
    float e = av - ratio * c->vel_g[2];
    int gas = (int)(av / OS_F(s, 0x94) * 256.0f);
    uint8_t gas_b = 0xfd < gas ? 0xfe : (uint8_t)(gas < 0 ? 0 : gas), brake_b = 0;
    if (gear < 2 && 0x1c0 < g_osched) {
        uint32_t p = orig_rand();
        c->shift_timer_d84 = (int8_t)(((int32_t)(p << 3) >> 16) + 4);
        c->gear_req_d7e = 2;
        c->gear_d82 = 2;
    }
    if (e < 0) {
        int b = (int)(fabsf(e + e) / OS_F(s, 0x94) * 256.0f);
        brake_b = 0xfd < b ? 0xfe : (uint8_t)b;
        if (brake_b) gas_b = 0;
    }
    /* look-ahead distance in nodes */
    int node = a->node;
    float wf = width_factor(t, node, a->m);
    float d = fabsf(a->look_140 * c->vel_g[2]) * 0.1904762f;
    if (wf < 1.0f) { d *= wf; if (!(2.0f <= d)) d = 2.0f; }
    else if (!(4.0f <= d)) d = 4.0f;
    if (c->speed_35c < 16.0f && 0x380 < g_osched) d *= c->speed_35c * 0.0625f;
    int look = (int)d;
    /* target: mean of four racing-line points */
    int last = t->nnodes - 1;
    const float *pos = c->pos;
    float sum[3] = {0, 0, 0};
    for (int i = 0; i < 4; i++) {
        int nn = oai_step(t, node, g_oai_reverse ? -(i + look) : i + look, a->branch);
        if (nn < 0) nn = 0;
        if (nn > last) nn = last;
        sum[0] += t->line[nn][0];
        sum[1] += t->node[nn].pos[1] + 1.0f;
        sum[2] += t->line[nn][1];
    }
    float target[3] = {sum[0] * 0.25f, sum[1] * 0.25f, sum[2] * 0.25f};
    /* the cars just ahead in the race order */
    int k = a->order + 2 < n - 1 ? a->order + 2 : n - 1;
    for (; a->order < k && k < n; k--) {
        int oi = -1;
        for (int q = 0; q < n; q++) if (ai[q]->order == k) { oi = q; break; }
        if (oi < 0 || cars[oi] == c) continue;
        const OCar *o = cars[oi];
        const OaCar *oa = ai[oi];
        float rel[3] = {o->pos[0] - pos[0], o->pos[1] - pos[1], o->pos[2] - pos[2]};
        float aim[3] = {target[0] - pos[0], target[1] - pos[1], target[2] - pos[2]};
        normalize3(aim);
        float dd = dot3(rel, aim);
        int racer = a->racer;
        if (racer || !(6.0f < dd) || !(dd < 100.0f)) {
            if (-1.0f < dd && (dd < 11.0f || (dd < 20.0f && c->vel_g[2] - 3.0f > o->vel_g[2]))) {
                float off[3] = {aim[0] * dd - rel[0], aim[1] * dd - rel[1], aim[2] * dd - rel[2]};
                float f = dd * 0.05f + (racer ? 1.15f : 2.0f), cap = racer ? 2.0f : 3.0f;
                if (!(cap > f)) f = cap;
                float need = (o->half[0] + c->half[0]) * f;
                if (sqrtf(dot3(off, off)) < need) {
                    normalize3(off);
                    for (int q = 0; q < 3; q++) target[q] = o->pos[q] + off[q] * need;
                }
            }
        } else {
            int on = oa->node;
            float lp[3] = {t->line[on][0], o->pos[1], t->line[on][1]};
            float tl[3] = {lp[0] - o->pos[0], lp[1] - o->pos[1], lp[2] - o->pos[2]};
            const float *lat = t->node[on].lat;
            float d2 = dot3(tl, lat);
            float f = d2 * 0.05f + 4.0f;
            if (!(8.0f > f)) f = 8.0f;
            float need = (o->half[0] + c->half[0]) * f;
            if (d2 < need) {
                float off[3] = {lat[0], lat[1], lat[2]};
                normalize3(off);
                for (int q = 0; q < 3; q++) off[q] *= need - d2;
                if ((float)(look * 6) <= d2) for (int q = 0; q < 3; q++) target[q] += off[q];
                else for (int q = 0; q < 3; q++) target[q] = lp[q] + off[q];
            }
        }
    }
    /* race state: finished (b50 == 2) brakes to a stop */
    if (c->field_b50 == 2) { gas_b = 0; brake_b = 0xff; }
    /* steering */
    float aim[3] = {target[0] - pos[0], target[1] - pos[1], target[2] - pos[2]};
    normalize3(aim);
    int steer = fistp(dot3(aim, c->ax[0]) * 256.0f);
    if (steer < -0x7e) steer = -0x7e;
    if (steer > 0x7e) steer = 0x7e;
    if (c->spin_rear_db8 == 1 && abs(steer) > 0x78) gas_b = (uint8_t)((int8_t)gas_b / 2);
    c->in_gas = gas_b;
    c->in_brake = brake_b;
    c->in_steer = steer;
    /* slow-step counter and reset requests */
    if (c->vel_g[2] < 2.0f && g_osched >= 0x1c0 && !(a->racer && c->field_b50 >= 2)) a->stuck++;
    else a->stuck = 0;
    if (a->event == 5) a->event = 0;
    if (c->start_db0 == 0) { a->event = 5; return; }   /* hit_1100 < 0x40: no other hit timer here */
    float along = dot3(c->ax[2], t->node[node].fwd);
    if ((g_oai_reverse ? along > 0.707f : along < -0.707f) && c->speed_35c < 10.0f) { a->event = 5; return; }   /* wrong way */
    if (a->stuck >= 0xa0) { a->stuck = 0; a->event = 5; }
}

void oai_plan(OaCar **ai, OCar **cars, int n, int me, int player, const OaTrack *t) {
    if (!t->nnodes || !ai[me]->m) return;
    float pf = player >= 0 ? ai[player]->progress : 0;
    target_speed(ai[me], cars[me], t, pf);
    drive(ai[me], cars[me], ai, cars, n, t);
}

/* ------------------------------------------------------------------------------------------ start grid -- */
void oai_grid_slot(const OaTrack *t, int start, int racers, int g, float pos[3], float ax[3][3], int *node_out) {
    int ahead = racers > 2 ? (racers - g) * 3 + 1 : 1;
    int node = oai_step(t, start, g_oai_reverse ? -ahead : ahead, -1);
    if (node < 0) node = 0;
    if (node >= t->nnodes) node = t->nnodes - 1;
    const OaNode *n = &t->node[node];
    int right = g & 1;
    if (g_oai_reverse) right = 1 - right;   /* car direction (0xeac = -1) x track side: the other lane */
    float lateral;
    if (t->nnodes > 1 && t->node[1].lanes[0] == 0) {
        float l = (float)n->lanes[0], r = (float)n->lanes[1], wl = n->lane_width[0], wr = n->lane_width[1];
        float total = wr * r + wl * l, centre = total * 0.5f - wl * l;
        float lane = r + l > 0 ? total / (r + l) : 2.5f;
        lateral = right ? centre + lane : centre - lane;
    } else lateral = right ? n->lane_width[1] * 0.5f : n->lane_width[0] * -0.5f;
    for (int k = 0; k < 3; k++) pos[k] = n->pos[k] + n->lat[k] * lateral + n->up[k] * 0.5f;
    /* Car_PlaceOnNode: up = node up (flat when not upright), lateral = up x forward, forward = lateral x up */
    float up[3] = {n->up[0], n->up[1], n->up[2]};
    if (!(up[1] > 0.05f)) { up[0] = 0; up[1] = 1; up[2] = 0; }
    normalize3(up);
    const float *f = n->fwd;
    float la[3] = {up[1] * f[2] - up[2] * f[1], up[2] * f[0] - up[0] * f[2], up[0] * f[1] - up[1] * f[0]};
    normalize3(la);
    float fw[3] = {la[1] * up[2] - la[2] * up[1], la[2] * up[0] - la[0] * up[2], la[0] * up[1] - la[1] * up[0]};
    normalize3(fw);
    if (g_oai_reverse) for (int k = 0; k < 3; k++) { la[k] = -la[k]; fw[k] = -fw[k]; }   /* 0x417260/0x417310 */
    for (int k = 0; k < 3; k++) { ax[0][k] = la[k]; ax[1][k] = up[k]; ax[2][k] = fw[k]; }
    if (node_out) *node_out = node;
}
