/* Front end: the original game's layouts (FEData/Layouts, compiled by tools/fe_data.py into data/fe/lay/<name>.lyt +
 * <name>.bg), strings, Univers fonts and art, drawn by the GE. fe.c is the engine (screens, controls, navigation);
 * fe_game.c binds the layouts' accessors and callbacks to the game. */
#ifndef FE_H
#define FE_H
#include <stdint.h>

/* actions returned to the main loop */
enum { FE_NONE = 0, FE_RACE, FE_QUIT, FE_TESTDRIVE, FE_REPLAY };

/* compiled control types (tools/fe_data.py CT) */
enum {
    CT_LABEL = 1, CT_HEADER, CT_SUBHEADER, CT_GOTO, CT_COMBO, CT_COLORBOX, CT_WATCH, CT_WRAPWATCH, CT_WRAPTEXT,
    CT_LIST, CT_CAR3D, CT_CARLOGO, CT_BAR, CT_BOTTOMBTN, CT_CHECK, CT_TAB, CT_SETBTN, CT_SETSLIDER, CT_INPUT,
    CT_RADIO, CT_BEVELBOX, CT_DRIVERPIC, CT_FACTORYPIC, CT_SHOWPIC, CT_CHRONPIC, CT_CHRONICON, CT_CHRONSLIDER,
    CT_FACTORYMAP, CT_BADGE, CT_PRIZEMAP, CT_TRACKSPLINE, CT_KOLIST, CT_CAMPIC, CT_CAMSEL, CT_CTRLSETUP,
    CT_DEADZONE, CT_MOVIE, CT_POPUP, CT_EXTRACIRCLE, CT_ANIMPIC, CT_HUD, CT_CHRONBOX
};

typedef struct {
    uint8_t type, font, align, flags;
    int16_t x, y, w, h;
    int32_t sid, help;
    uint32_t c0, c1, c2;
    int16_t ex[4];
    char acc[48], cb[32], dest[24];
} FeCtl;

int fe_init(const char *base);                 /* strings and fonts; 0 = ok */
void fe_goto(const char *screen);              /* push a screen */
void fe_back(int n);                           /* pop n screens */
void fe_reset(const char *screen);             /* clear the stack, show screen */
const char *fe_screen(void);                   /* current screen name */
int fe_update(unsigned buttons, unsigned pressed);   /* input, returns an FE_ action */
void fe_draw(void);                            /* GE commands, between sceGuStart and sceGuFinish */
const char *fe_str(int id);                    /* festrings text ("" if missing) */
void fe_message(const char *text);             /* a popup message, closed with X */
void fe_confirm(const char *text, const char *cb);   /* yes/no popup: X runs the callback cb */
const char *fe_music(void);
const char *fe_focus_info(void);               /* the focused control, for the autotest log */                    /* music file pattern of the current screen ("menu*") */

/* images (`NF5I`, tools/fe_data.write_image) under data/fe/ */
typedef struct { uint16_t w, h, bw, flags; uint32_t *pal; uint8_t *px; void *blob; } FeImg;
void *fe_load_file(const char *rel, int *size);   /* data/fe/<rel>, 0-terminated, free() it */
int fe_img_load(FeImg *im, const char *rel);   /* 0 = ok */
void fe_img_free(FeImg *im);
void fe_img_draw(const FeImg *im, int x, int y, int w, int h, uint32_t abgr);
void fe_img_tris(const FeImg *im, const float *v4, int n, uint32_t abgr);   /* n vertices x, y, u, v */
void fe_img_quad(const FeImg *im, const float p[8], uint32_t abgr);

/* 2D drawing helpers (also used by fe_game.c, race.c); fe_begin2d/fe_end2d wrap 2D drawing inside a 3D frame */
void fe_begin2d(void);
void fe_end2d(void);
void fe_rect(int x, int y, int w, int h, uint32_t abgr);
void fe_line(int x0, int y0, int x1, int y1, uint32_t abgr);
int fe_text(int font, int x, int y, const char *s, uint32_t abgr, int align);   /* returns width */
int fe_text_width(int font, const char *s);
int fe_wrap(int font, int x, int y, int w, int h, const char *s, uint32_t abgr); /* word wrap, returns lines */
int fe_font_line(int font);

/* option pages: hide what has no meaning on the PSP (options.c), called when a screen is loaded */
void options_filter(const char *screen, FeCtl *c, int n);

/* bindings, implemented by fe_game.c */
int fg_text(const char *acc, char *out, int n);
float fg_list_col(const char *acc, int k);              /* centre of column k of a tab-separated list row (0..1) */         /* accessor value as text; 0 if unknown */
int fg_step(const char *acc, int d);                    /* change a value; 1 if handled */
int fg_list(const char *acc, int i, char *out, int n);  /* list item text; returns the item count */
int fg_list_sel(const char *acc, int set);              /* selected list item (set >= 0 sets it) */
float fg_value(const char *acc);                        /* 0..1 for bars, < 0 unknown */
int fg_callback(const char *cb, const char *dest);      /* button pressed: returns an FE_ action;
                                                           -1 = stay (don't follow the destination) */
int fg_enabled(const FeCtl *c);                         /* 0 = drawn disabled */
int fg_visible(const FeCtl *c);                         /* 0 = not drawn, not focusable (controls sharing a place) */
void fg_enter(const char *screen, const char *cblist);  /* a screen becomes current */
int fg_can_race(const char *screen);                    /* START may start the race here */
void fg_draw_ctl(const FeCtl *c, int focused);
void fg_draw_movie(const FeCtl *c);                     /* film box / circle */          /* game-drawn controls (3D car, pictures ...) */
int fg_draw_room(const char *room, const FeCtl *ctl, int n);    /* 3D room behind the layout (1 = drawn) */
void fg_draw_screen(const char *screen);                /* game-drawn content of a screen, after its controls */
#endif
