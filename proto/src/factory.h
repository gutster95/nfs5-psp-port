/* Factory Driver mode: the 34 missions of FEData/Data/nfs5.fac (240-byte records), its front-end screens and the
 * mission result (0x429390). Progress (record +0xe8) lives in the player profile (career.c). */
#ifndef FACTORY_H
#define FACTORY_H
#include <stdint.h>
#include "fe.h"
#include "fe_game.h"

void factory_init(void);
int factory_text(const char *acc, char *o, int n);       /* Factory.Data(...), FactoryDriver.Car, Factory.ProfileNum */
int factory_callback(const char *cb);                    /* CB_UNKNOWN if not ours */
void factory_enter(const char *screen);
int factory_can_race(const char *screen);
const char *factory_car3d(const char *acc);
int factory_car3d_cat(const char *acc, uint32_t *paint);   /* -2 = not this control */
int factory_draw_ctl(const FeCtl *c);                    /* 1 = drawn */

/* the current mission as a race: track (nfs5.trk index), laps, scenario number (0 = plain race), the player's
   car/paint/parts and the opponents; returns the mission index or -1 */
int factory_race_setup(CareerRace *cr, int *scene, int *night, int *cops);   /* cops: nfs5.fac +0x26 */
/* time / cone limits of the running mission for the HUD (0 = none) */
void factory_limits(int *time_limit_s, int *cone_limit, int *cone_penalty_s);
/* the mission is over: finished = the player reached the end (or the finish line), place 1.., time in s,
   cones knocked, zone damage (0..100) */
void factory_race_done(int finished, int place, float t, int cones, const float zone[10]);
const char *factory_last_result(void);
#endif
