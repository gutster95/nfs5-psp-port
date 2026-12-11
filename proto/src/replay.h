/* Race replays and the replay TV cameras.
 *
 * The original records the race setup plus an input event log (replay.rpl, 0x1ce28 bytes: config block 0x6573e8
 * and up to 0x19000 bytes of 8-byte events, 0x413fd0 / 0x414060) and simulates the race again. Our game step
 * is not deterministic across frames (traffic, damage and audio run per frame), so the replay keeps the cars'
 * poses instead: 20 samples per second of every car (render pose, wheels, engine, damage zones), played back
 * with interpolation. Moved track objects (signs, cones, smashed boxes) are kept as an event stream.
 *
 * TV cameras: GameData/Track/<track>_cameras.scn (CAMERA_ELEMENT v4 + TRIGGER_ELEMENT type 6). A camera
 * trigger passed by the watched car switches to the camera it links (trigger field 11 = element index),
 * as 0x413b80 / 0x413960 do: the camera's position, the fixed orientation (+0x88 == 0) or tracking the car,
 * and the field of view (+0x98 flag, +0x9c degrees). */
#ifndef REPLAY_H
#define REPLAY_H
#include "game.h"

#define REPLAY_HZ 20

/* recording: begin with the number of cars (racers + traffic) */
int replay_begin(int ncars);
void replay_free(void);
/* one frame of the running race: race time in seconds (only advances while the race runs) */
void replay_record(const Vehicle *v, const CarDamage *d, float t);
float replay_length(void);
int replay_ncars(void);
/* playback: writes the poses at time t into the vehicles (render fields only) and the damage zones */
void replay_apply(Vehicle *v, CarDamage *d, float t);

/* track objects (port addition; the original re-simulates them): smackables that moved (pose at most every
   1 / REPLAY_HZ s) and boxes that smashed, as a time-ordered event stream next to the car samples */
void replay_record_world(const OWorld *w, float t);
/* playback: the objects' poses at time t (interpolated), smashed boxes; going back in time resets them first */
void replay_apply_world(OWorld *w, float t);
int replay_world_events(void);

/* save/load: an info block (shown in the load list), a caller header (race setup), the samples */
typedef struct {
    char track[32];          /* track title */
    char desc[48];           /* e.g. the player's car */
    float len;               /* seconds */
} ReplayInfo;
int replay_save(const char *path, const ReplayInfo *info, const void *hdr, int hdr_len);
int replay_load(const char *path, void *hdr, int hdr_len);   /* 0 = ok */
int replay_peek(const char *path, ReplayInfo *info);         /* 0 = ok */
/* the *.rpl files of a folder (names without the extension, sorted); returns the count */
int replay_list(const char *dir, char names[][16], int max);

/* TV cameras */
int tvcam_load(const char *scn_path);   /* number of cameras */
void tvcam_reset(void);
/* the watched car moved from p0 to p1 (render space): returns 1 and the view when a camera is active */
int tvcam_update(const float p0[3], const float p1[3], const float car_up[3], float eye[3], float at[3], float *fov_deg);
#endif
