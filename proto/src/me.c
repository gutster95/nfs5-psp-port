/* Media Engine offload of the scene builder.
 *
 * The ME (second 333 MHz Allegrex, booted with mcidclan's psp-media-engine-custom-core, MIT; same use as in the
 * NFS3 port) runs scene_build(): culling, texture sort, software clipping and the GE call list. The main CPU only
 * posts a job and later waits for it, so its time is free for the game simulation.
 *
 * Coherency: the ME's data cache is separate. Before a job the ME writes back and invalidates its whole cache (it
 * then sees what the main CPU wrote back: scene input, track/car data); after the job it writes back again, so the
 * GE reads the finished list from RAM. The main CPU never writes the list/vertex buffers or scene.c's work arrays
 * while the ME is active (they are written back + invalidated once when the ME takes over). The mailbox is
 * accessed uncached by both sides. While idle the ME polls with a delay loop on its local stack, so it does not
 * flood the bus.
 */
#include <pspkernel.h>
#include <string.h>
#include <stdint.h>
#include "engine.h"
#include "me.h"

typedef struct {
    uint32_t req, done, ready, exit, alive;
    uint32_t in, list, list_words, vbuf, vbuf_verts;
    SceneStats st;
} __attribute__((aligned(64))) MeMail;

static MeMail g_mail __attribute__((aligned(64)));
#define MB ((volatile MeMail *)((uintptr_t)&g_mail | 0x40000000u))

static inline void sync_(void) { __asm__ volatile("sync" ::: "memory"); }

/* write back + invalidate the whole 16 KB data cache of the CPU this runs on (ME side) */
static void me_dcache_wbinv_all(void) {
    sync_();
    for (uint32_t i = 0; i < 16384; i += 64) __asm__ volatile("cache 0x14, 0(%0)\n\tcache 0x14, 0(%0)" ::"r"(i));
    sync_();
}

/* ---- ME side ---- */
void meLibOnProcess(void);
__attribute__((noinline, aligned(4))) void meLibOnProcess(void) {
    me_dcache_wbinv_all();
    MB->ready = 1;
    sync_();
    uint32_t done = MB->done;
    for (;;) {
        MB->alive = MB->alive + 1;
        if (MB->req == done) {
            if (MB->exit) break;
            for (volatile int i = 0; i < 64; i++) {}
            continue;
        }
        uint32_t req = MB->req;
        me_dcache_wbinv_all();
        SceneStats st;
        scene_build((const SceneIn *)MB->in, (uint32_t *)MB->list, (int)MB->list_words, (Vert *)MB->vbuf,
                    (int)MB->vbuf_verts, &st);
        me_dcache_wbinv_all();
        MB->st.tris = st.tris;
        MB->st.groups = st.groups;
        MB->st.clipped_groups = st.clipped_groups;
        MB->st.clipped_tris = st.clipped_tris;
        MB->st.car_tris = st.car_tris;
        MB->st.tex_binds = st.tex_binds;
        MB->st.words = st.words;
        MB->st.overflow = st.overflow;
        sync_();
        done = req;
        MB->done = done;
        sync_();
    }
    MB->exit = 2;
    for (;;) __asm__ volatile(".word 0x70000000");   /* halt */
}

/* ---- main CPU side ---- */
#include <me-core-mapper/me-core.h>   /* ME boot code (meLibHandler, meLibOnPreProcess); included once */

#define ME_TIMEOUT_US 300000
static int g_active;
static uint32_t g_seq;

int me_start(void) {
    if (g_active) return 1;
    memset(&g_mail, 0, sizeof(g_mail));
    sceKernelDcacheWritebackInvalidateAll();
    int table = meLibDefaultInit();
    if (table != ME_CORE_T2_IMG_TABLE && table != ME_CORE_IMG_TABLE) return -table - 100;
    for (int i = 0; i < 200 && !MB->ready; i++) sceKernelDelayThread(5000);
    if (!MB->ready) return -1;
    g_seq = MB->done;
    g_active = 1;
    return 1;
}

int me_active(void) { return g_active; }

void me_post(const SceneIn *in, uint32_t *list, int list_words, Vert *vbuf, int vbuf_verts) {
    MB->in = (uint32_t)in;
    MB->list = (uint32_t)list;
    MB->list_words = (uint32_t)list_words;
    MB->vbuf = (uint32_t)vbuf;
    MB->vbuf_verts = (uint32_t)vbuf_verts;
    sync_();
    g_seq++;
    MB->req = g_seq;
    sync_();
}

static float g_wait_ms;
int me_wait(SceneStats *st) {
    uint32_t t0 = sceKernelGetSystemTimeLow();
    /* watchdog: a job takes < 10 ms; if the ME does not answer, give up on it instead of spinning forever (the
       spin starves every lower-priority thread, PSPLink included, so a dead ME looked like a frozen PSP) */
    while (MB->done != g_seq) {
        if (sceKernelGetSystemTimeLow() - t0 > ME_TIMEOUT_US) {
            g_wait_ms = (sceKernelGetSystemTimeLow() - t0) * 1e-3f;
            g_active = 0;
            return -1;
        }
    }
    g_wait_ms = (sceKernelGetSystemTimeLow() - t0) * 1e-3f;
    st->tris = MB->st.tris;
    st->groups = MB->st.groups;
    st->clipped_groups = MB->st.clipped_groups;
    st->clipped_tris = MB->st.clipped_tris;
    st->car_tris = MB->st.car_tris;
    st->tex_binds = MB->st.tex_binds;
    st->words = MB->st.words;
    st->overflow = MB->st.overflow;
    return 0;
}

uint32_t me_alive(void) { return MB->alive; }
uint32_t me_seq(void) { return g_seq; }
uint32_t me_done(void) { return MB->done; }
float me_wait_ms(void) { return g_wait_ms; }
