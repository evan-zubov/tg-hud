/*
 * evan_zubov_hud — a pitch ladder in the goggles' picture, referenced to the aircraft.
 *
 * The attitude comes from the aircraft, not from the head. On an O4 Air Unit flown by a
 * Betaflight/INAV controller the goggles receive no aircraft attitude from DJI (no gimbal push, no
 * flight-controller messages: verified on the bus), but the flight controller prints its exact
 * pitch and roll into the OSD it sends to the goggles, next to its horizon rulers. This mod is
 * preloaded into dji_glasses (the process that receives those OSD messages), interposes
 * DisplayPortProcess, keeps a copy of the canvas and reads the two numbers out of it; DJI's own
 * handler then draws the OSD as before. Nothing is sent on the bus and the head IMU is not touched,
 * so DJI's head tracking keeps working.
 *
 * Head mode keeps the original source, the goggles' own IMU from the hub (TG_HUB_TOPIC_IMU,
 * 100 Hz), for aircraft whose OSD has no such readout. The renderer is the same either way: pitch
 * moves the horizon up or down, roll turns it the other way, so it is level with the world. Yaw is
 * ignored.
 *
 * The ladder is rendered in a worker thread into a premultiplied BGRA frame and published
 * through core.display's overlay-card file (run/display/overlay, tg_popup.h), kept visible by
 * holding flock(LOCK_EX) on run/display/overlay.lock; core.display hides the card while DJI's
 * menus, panels or an app's own picture take the screen. The card is the picture only: the
 * buttons stay DJI's.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "tg.h"
#include "tg_hub.h"
#include "tg_popup.h"
#include "tg_status.h"
#include "tg_evan_zubov_hud_contract.h"
#include "tint_ew.h"

TG_MOD("evan_zubov_hud");

#define CARD_W TG_PITCH_LADDER_OVERLAY_W
#define CARD_H TG_PITCH_LADDER_OVERLAY_H
#define CARD_X ((TG_SCREEN_W - CARD_W) / 2)
#define CARD_Y ((TG_SCREEN_H - CARD_H) / 2)
#define FRAME_MS TG_PITCH_LADDER_FRAME_MS
#define STALL_MS 250                     /* UI idle this long: publish one card anyway */
#define OE_MIN_CUTOFF ((float)TG_PITCH_LADDER_MIN_CUTOFF)   /* Hz: cutoff at rest */
#define OE_BETA ((float)TG_PITCH_LADDER_BETA)               /* cutoff gain per deg/s */
#define OE_D_CUTOFF ((float)TG_PITCH_LADDER_D_CUTOFF)       /* Hz: cutoff of the speed estimate */
#define STALE_US ((uint64_t)TG_PITCH_LADDER_STALE_MS * 1000u)
#define OSD_STALE_US 3000000u                /* no OSD message for this long: no attitude */
#define RETRY_MS TG_PITCH_LADDER_HUB_RETRY_MS

static const tg_host *H;
static const tg_display_api *D;

static char g_status_path[512];

/* Where the attitude comes from. AIRCRAFT: the flight controller's OSD readout, the only aircraft
 * attitude that reaches the goggles on an air unit driven by a Betaflight/INAV controller. HEAD:
 * the goggles' own IMU (no aircraft data at all). */
enum { SRC_AIRCRAFT, SRC_HEAD };

/* The settings, written by tg_mod_changed (the loader's watcher thread), read by the worker. */
static int g_enabled = 1, g_span = 30, g_width = 50, g_opacity = 100, g_gauges = 1, g_labels = 1, g_source = SRC_AIRCRAFT;
static int g_flip_pitch = 0, g_flip_roll = 0, g_angle = 0;

/* Projection presets: camera model x live-view aspect ratio.
 *
 * The 16:9 entries are the same vertical FOV presets as DJI's Flight Path Vector. A 4:3 view
 * uses the full sensor height at the same horizontal FOV: in a rectilinear camera the vertical
 * tangent grows by 4/3, so tan(v43/2) = 4/3 * tan(v169/2). The horizontal FOV is unchanged. */
enum { CAM_O4 = 0, CAM_O4_PRO = 1, CAM_COUNT = 2 };
enum { ASPECT_16_9 = 0, ASPECT_4_3 = 1, ASPECT_COUNT = 2 };
enum { PROJ_O4_169 = 0, PROJ_O4_43, PROJ_O4P_169, PROJ_O4P_43, PROJ_FALLBACK, PROJ_COUNT };

typedef struct {
    const char *camera;
    const char *aspect;
    float hfov, vfov;               /* degrees */
} projection;

static const projection PROJECTIONS[PROJ_COUNT] = {
    [PROJ_O4_169]  = { "O4", "16:9",      110.4f,  78.0f },
    [PROJ_O4_43]   = { "O4", "4:3",       110.4f,  94.4f },
    [PROJ_O4P_169] = { "O4 Pro", "16:9",  151.5f, 131.3f },
    [PROJ_O4P_43]  = { "O4 Pro", "4:3",   151.5f, 142.5f },
    [PROJ_FALLBACK] = { "O4", "16:9",     110.4f,  78.0f },   /* unknown camera/aspect */
};
static const int PROJ_TABLE[CAM_COUNT][ASPECT_COUNT] = {
    [CAM_O4]     = { [ASPECT_16_9] = PROJ_O4_169,  [ASPECT_4_3] = PROJ_O4_43 },
    [CAM_O4_PRO] = { [ASPECT_16_9] = PROJ_O4P_169, [ASPECT_4_3] = PROJ_O4P_43 },
};
static volatile int g_proj = PROJ_FALLBACK;   /* index into PROJECTIONS, detected at run time */

/* Raw camera/aspect values detected on the UI thread, for the log and the selection. */
static volatile int g_det_product = -1, g_det_aircraft = -1, g_det_connected = -1;
static volatile int g_det_vt_aspect = -1, g_det_video_ratio = -1, g_det_hdvt_aspect = -1, g_det_cam_ratio = -1;
static volatile int g_det_cam = -1, g_det_aspect = -1;
static volatile int g_det_queued;
static void ui_detect(void *arg);
static int g_worker_source = SRC_AIRCRAFT;

/* Start and stop are ordered by this mutex: tg_mod_changed is the only writer. */
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_thread;
static int g_running;
static volatile int g_stop;

/* ---- status file (Home and the mod's page) --------------------------------- */

enum {
    LADDER_OFF, LADDER_NO_HUB, LADDER_WAITING, LADDER_BUSY,
    LADDER_ACTIVE_AIRCRAFT, LADDER_ACTIVE_HEAD, LADDER_NO_DISPLAY
};
static const struct {
    const char *tone, *value, *detail;
} STATUS_LINES[] = {
    [LADDER_OFF] = { "grey", "Off", "Switch it on in Mods" },
    [LADDER_NO_HUB] = { "amber", "No hub", "Waiting for the hub" },
    [LADDER_WAITING] = { "amber", "Waiting", "Waiting for the OSD" },
    [LADDER_BUSY] = { "amber", "Head busy", "DJI is using the head tracker" },
    [LADDER_ACTIVE_AIRCRAFT] = { "green", "On", "Aircraft attitude" },
    [LADDER_ACTIVE_HEAD] = { "green", "On", "Head-referenced horizon" },
    [LADDER_NO_DISPLAY] = { "amber", "No overlay", "core.display is not loaded" },
};
static pthread_mutex_t g_status_mu = PTHREAD_MUTEX_INITIALIZER;
static int g_status_now = -1;

static void status_set(int st) {
    if (!g_status_path[0] || st < 0 || st >= (int)(sizeof STATUS_LINES / sizeof STATUS_LINES[0])) return;
    pthread_mutex_lock(&g_status_mu);
    if (st != g_status_now) {
        g_status_now = st;
        char text[512];
        int n = tg_status_self(text, sizeof text);
        if (n > 0 && (size_t)n < sizeof text - 128) {
            snprintf(text + n, sizeof text - (size_t)n, "tone=%s\nvalue=%s\ndetail=%s\n", STATUS_LINES[st].tone,
                     STATUS_LINES[st].value, STATUS_LINES[st].detail);
            if (tg_status_store(g_status_path, text) < 0) TG_LOG(H, TG_WARN, "cannot write %s", g_status_path);
        }
    }
    pthread_mutex_unlock(&g_status_mu);
}

/* ---- the picture ----------------------------------------------------------- */

typedef struct {
    uint32_t *px;
    int w, h;
} canvas;

typedef struct {
    float r, g, b, a;             /* 0..1 */
} ink;

static const ink SHADOW = { 0, 0, 0, 0.42f };
static ink HUD = { 1.f, 1.f, 1.f, 1.f };             /* selected OSD colour */

/* The menu selects one tint for both the original flight-controller OSD and our HUD. */
enum { TINT_GREEN = 0, TINT_ORANGE = 1, TINT_WHITE = 2, TINT_COUNT = 3 };
static const struct {
    unsigned char r, g, b;
    const char *name;
} TINTS[TINT_COUNT] = {
    { 56, 255, 122, "green" },     /* #38FF7A */
    { 255, 154, 40, "orange" },    /* #FF9A28 */
    { 255, 255, 255, "white" },    /* DJI's white */
};
static volatile int g_tint = TINT_WHITE;

static float g_alpha = 1.f;                            /* the Opacity setting, 0..1 */

/* premultiplied BGRA, source-over */
static inline void plot(canvas *c, int x, int y, const ink *in, float cov) {
    if ((unsigned)x >= (unsigned)c->w || (unsigned)y >= (unsigned)c->h || cov <= 0.f) return;
    if (cov > 1.f) cov = 1.f;
    float a = in->a * cov * g_alpha;
    uint32_t *p = &c->px[(size_t)y * (size_t)c->w + (size_t)x];
    float db = (float)(*p & 0xffu), dg = (float)((*p >> 8) & 0xffu);
    float dr = (float)((*p >> 16) & 0xffu), da = (float)(*p >> 24);
    float nb = in->b * 255.f * a + db * (1.f - a);
    float ng = in->g * 255.f * a + dg * (1.f - a);
    float nr = in->r * 255.f * a + dr * (1.f - a);
    float na = 255.f * a + da * (1.f - a);
    unsigned ub = nb <= 0.f ? 0u : nb >= 255.f ? 255u : (unsigned)(nb + 0.5f);
    unsigned ug = ng <= 0.f ? 0u : ng >= 255.f ? 255u : (unsigned)(ng + 0.5f);
    unsigned ur = nr <= 0.f ? 0u : nr >= 255.f ? 255u : (unsigned)(nr + 0.5f);
    unsigned ua = na <= 0.f ? 0u : na >= 255.f ? 255u : (unsigned)(na + 0.5f);
    *p = ub | (ug << 8) | (ur << 16) | (ua << 24);
}

/* A thick line with a one-pixel-wide edge, so it stays readable over bright video. Walked along
 * its longer axis: a few rows per column instead of the whole bounding box. */
static void segment(canvas *c, float x0, float y0, float x1, float y1, float th, const ink *in) {
    float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
    float r = th * 0.5f;
    if (len2 < 1e-6f) {                      /* a dot */
        int xa = (int)floorf(x0 - r - 1.f), xb = (int)ceilf(x0 + r + 1.f);
        int ya = (int)floorf(y0 - r - 1.f), yb = (int)ceilf(y0 + r + 1.f);
        if (xa < 0) xa = 0;
        if (ya < 0) ya = 0;
        if (xb >= c->w) xb = c->w - 1;
        if (yb >= c->h) yb = c->h - 1;
        for (int y = ya; y <= yb; y++)
            for (int x = xa; x <= xb; x++) {
                float qx = (float)x + 0.5f - x0, qy = (float)y + 0.5f - y0;
                float cov = r + 0.5f - sqrtf(qx * qx + qy * qy);
                if (cov > 0.f) plot(c, x, y, in, cov);
            }
        return;
    }
    int along_x = fabsf(dx) >= fabsf(dy);
    int a = (int)floorf((along_x ? fminf(x0, x1) : fminf(y0, y1)) - r - 1.f);
    int b = (int)ceilf((along_x ? fmaxf(x0, x1) : fmaxf(y0, y1)) + r + 1.f);
    int lo = 0, hi = (along_x ? c->w : c->h) - 1;
    if (a < lo) a = lo;
    if (b > hi) b = hi;
    for (int i = a; i <= b; i++) {
        float u = (float)i + 0.5f;
        float v = along_x ? y0 + (u - x0) / dx * dy : x0 + (u - y0) / dy * dx;
        int va = (int)floorf(v - r - 1.f), vb = (int)ceilf(v + r + 1.f);
        int vlo = 0, vhi = (along_x ? c->h : c->w) - 1;
        if (va < vlo) va = vlo;
        if (vb > vhi) vb = vhi;
        for (int k = va; k <= vb; k++) {
            float w = (float)k + 0.5f;
            float px = along_x ? u : w, py = along_x ? w : u;
            float t = ((px - x0) * dx + (py - y0) * dy) / len2;
            if (t < 0.f) t = 0.f;
            else if (t > 1.f) t = 1.f;
            float qx = px - (x0 + t * dx), qy = py - (y0 + t * dy);
            float cov = r + 0.5f - sqrtf(qx * qx + qy * qy);
            if (cov > 0.f) plot(c, along_x ? i : k, along_x ? k : i, in, cov);
        }
    }
}

static void stroke(canvas *c, float x0, float y0, float x1, float y1, float th) {
    segment(c, x0, y0, x1, y1, th, &HUD);
}

/* The ladder's own coordinates: x along a rung, y down it, rotated by the roll. */
typedef struct {
    float cx, cy, sin, cos;
} frame;

static void project(const frame *f, float lx, float ly, float *x, float *y) {
    *x = f->cx + lx * f->cos - ly * f->sin;
    *y = f->cy + lx * f->sin + ly * f->cos;
}

static void rung(canvas *c, const frame *f, float lx0, float lx1, float ly, float th) {
    float x0, y0, x1, y1;
    project(f, lx0, ly, &x0, &y0);
    project(f, lx1, ly, &x1, &y1);
    stroke(c, x0, y0, x1, y1, th);
}

/* Below the horizon a HUD dashes its rungs. The pattern is anchored at the inner end (the
 * centre line) and runs outwards, so the two halves of a rung mirror each other. */
static void rung_dashed(canvas *c, const frame *f, float inner, float outer, float ly, float th) {
    const float dash = 40.f, step = 62.f;
    float dir = outer > inner ? 1.f : -1.f;
    float span = fabsf(outer - inner);
    for (float s = 0.f; s < span; s += step) {
        float a = inner + dir * s;
        float b = a + dir * dash;
        if (dir > 0.f ? b > outer : b < outer) b = outer;
        rung(c, f, a, b, ly, th);
    }
}

/* Seven-segment digits, turned with the ladder: a picture, not a font asset. */
#define SEG_A (1u << 0)
#define SEG_B (1u << 1)
#define SEG_C (1u << 2)
#define SEG_D (1u << 3)
#define SEG_E (1u << 4)
#define SEG_F (1u << 5)
#define SEG_G (1u << 6)
static const unsigned char DIGIT[10] = {
    SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F,             /* 0 */
    SEG_B | SEG_C,                                             /* 1 */
    SEG_A | SEG_B | SEG_G | SEG_E | SEG_D,                     /* 2 */
    SEG_A | SEG_B | SEG_G | SEG_C | SEG_D,                     /* 3 */
    SEG_F | SEG_G | SEG_B | SEG_C,                             /* 4 */
    SEG_A | SEG_F | SEG_G | SEG_C | SEG_D,                     /* 5 */
    SEG_A | SEG_F | SEG_G | SEG_E | SEG_C | SEG_D,             /* 6 */
    SEG_A | SEG_B | SEG_C,                                     /* 7 */
    SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G,     /* 8 */
    SEG_A | SEG_B | SEG_C | SEG_D | SEG_F | SEG_G,             /* 9 */
};
static const float SEG[7][4] = {
    { 0.18f, 0.00f, 0.82f, 0.00f },     /* a */
    { 1.00f, 0.08f, 1.00f, 0.44f },     /* b */
    { 1.00f, 0.56f, 1.00f, 0.92f },     /* c */
    { 0.18f, 1.00f, 0.82f, 1.00f },     /* d */
    { 0.00f, 0.56f, 0.00f, 0.92f },     /* e */
    { 0.00f, 0.08f, 0.00f, 0.44f },     /* f */
    { 0.18f, 0.50f, 0.82f, 0.50f },     /* g */
};

static void glyph(canvas *c, const frame *f, char ch, float x, float y, float gw, float gh) {
    if (ch == '-') {
        float a, b, u, v;
        project(f, x + 0.12f * gw, y + 0.50f * gh, &a, &b);
        project(f, x + 0.88f * gw, y + 0.50f * gh, &u, &v);
        stroke(c, a, b, u, v, 2.5f);
        return;
    }
    if (ch == '%') {                       /* a slash and two dots, in the same stroke */
        float a, b, u, v;
        project(f, x + 0.78f * gw, y + 0.10f * gh, &a, &b);
        project(f, x + 0.22f * gw, y + 0.90f * gh, &u, &v);
        stroke(c, a, b, u, v, 2.2f);
        project(f, x + 0.28f * gw, y + 0.24f * gh, &a, &b);
        segment(c, a, b, a, b, 4.4f, &HUD);
        project(f, x + 0.72f * gw, y + 0.76f * gh, &a, &b);
        segment(c, a, b, a, b, 4.4f, &HUD);
        return;
    }
    if (ch < '0' || ch > '9') return;
    unsigned char m = DIGIT[ch - '0'];
    for (int s = 0; s < 7; s++) {
        if (!(m & (1u << s))) continue;
        float a, b, u, v;
        project(f, x + SEG[s][0] * gw, y + SEG[s][1] * gh, &a, &b);
        project(f, x + SEG[s][2] * gw, y + SEG[s][3] * gh, &u, &v);
        stroke(c, a, b, u, v, 2.5f);
    }
}

/* ---- the labels' typeface --------------------------------------------------- */

static uint64_t now_us(void);            /* defined with the overlay card, below */

/* The labels use the goggles' own OSD face (DuFontOSDFontSize32) read through Embedded Wizard
 * once on the UI thread; if that face is unavailable, they fall back to the built-in
 * seven-segment vector digits. */
typedef struct {
    int w, h, ox, oy, adv;
    unsigned char *cov;
} fglyph;
typedef struct {
    fglyph g[128];
    int dig_h;                          /* the '0' ink height, for scaling the labels */
} fface;
typedef struct {                        /* the EW font's glyph destination */
    void *pixel1;
    int pitch1x, pitch1y;
    void *pixel2;
    int pitch2x, pitch2y;
    const unsigned *clut;
} fsurf;

static fface *g_face;                   /* the published set, NULL -> seven-segment */

static const fglyph *fglyph_get(const fface *f, char ch) {
    unsigned u = (unsigned char)ch;
    if (u >= 'a' && u <= 'z' && !f->g[u].cov) u -= 32;   /* the OSD atlases are uppercase only */
    return f->g[u].cov ? &f->g[u] : NULL;
}

/* The goggles' own OSD face (DuFontOSDFontSize32), through EW; UI thread only. */
static int face_load_ew(fface *f) {
    void *res = dlsym(RTLD_DEFAULT, "DuFontOSDFontSize32");
    unsigned long (*fo)(const void *) = (unsigned long (*)(const void *))dlsym(RTLD_DEFAULT, "EwFntOpen");
    int (*fm)(void *, unsigned short, int *, int *, int *, int *, int *) =
        (int (*)(void *, unsigned short, int *, int *, int *, int *, int *))dlsym(RTLD_DEFAULT, "EwFntGetGlyphMetrics");
    int (*fl)(void *, unsigned short, void *) = (int (*)(void *, unsigned short, void *))dlsym(RTLD_DEFAULT, "EwFntLoadGlyph");
    if (!res || !fo || !fm || !fl) return 0;
    /* DuFontOSDFontSize32 is the XVariant; the engine wants the font resource behind its entry */
    const void *entries = *(const void *const *)res;
    const void *block = entries ? *(const void *const *)((const char *)entries + 8) : NULL;
    if (!block || *(const unsigned *)block != 0x666e7464u) return 0;
    void *h = (void *)fo(block);
    if (!h) return 0;
    int have = 0;
    for (int c = 32; c < 127; c++) {
        int ox = 0, oy = 0, w = 0, hh = 0, adv = 0;
        if (!fm(h, (unsigned short)c, &ox, &oy, &w, &hh, &adv)) continue;
        if (w <= 0 || hh <= 0) continue;
        unsigned char *cov = calloc((size_t)w * (size_t)hh, 1);
        if (!cov) continue;
        fsurf m = { 0 };
        m.pixel1 = cov;
        m.pitch1x = 1;
        m.pitch1y = w;
        if (!fl(h, (unsigned short)c, &m)) { free(cov); continue; }
        f->g[c].w = w;
        f->g[c].h = hh;
        f->g[c].ox = ox;
        f->g[c].oy = oy;
        f->g[c].adv = adv;
        f->g[c].cov = cov;
        have++;
        if (c == '0') f->dig_h = hh;
    }
    if (f->dig_h <= 0) f->dig_h = 22;
    return have;
}

/* UI thread: load the goggles' own OSD font (DuFontOSDFontSize32) through EW. */
static void font_load(void *arg) {
    (void)arg;
    fface *f = calloc(1, sizeof *f);
    if (!f) return;
    int have = face_load_ew(f);
    if (have > 0) {
        if (H) TG_LOG(H, TG_INFO, "labels: %d glyphs from DJI's own OSD font", have);
        __atomic_store_n(&g_face, f, __ATOMIC_RELEASE);
    } else {
        free(f);
        __atomic_store_n(&g_face, NULL, __ATOMIC_RELEASE);
        if (H) TG_LOG(H, TG_WARN, "labels: no OSD font; seven-segment digits");
    }
}

/* Text centred at (lx, ly) in ladder coordinates, from the font bitmaps. */
static void text_draw(canvas *c, const frame *f, const char *text, float lx, float ly, float gh) {
    const fface *face = __atomic_load_n(&g_face, __ATOMIC_ACQUIRE);
    if (!face) return;
    const float scale = gh / (float)(face->dig_h > 0 ? face->dig_h : 22);
    float w = 0.f, top = 0.f, bottom = 0.f;
    int first = 1;
    for (const char *p = text; *p; p++) {
        const fglyph *g = fglyph_get(face, *p);
        if (!g) { w += 10.f * scale; continue; }
        w += (float)g->adv * scale;
        float t = (float)g->oy * scale, b = (float)(g->oy + g->h) * scale;
        if (first) { top = t; bottom = b; first = 0; }
        else { if (t < top) top = t; if (b > bottom) bottom = b; }
    }
    float baseline = ly - (top + bottom) * 0.5f;
    float pen = lx - w * 0.5f;
    for (const char *p = text; *p; p++) {
        const fglyph *g = fglyph_get(face, *p);
        if (!g) { pen += 10.f * scale; continue; }
        for (int j = 0; j < g->h; j++) {
            for (int i = 0; i < g->w; i++) {
                unsigned a = g->cov[(size_t)j * (size_t)g->w + (size_t)i];
                if (!a) continue;
                float cov = (float)a / 255.f;
                float px = pen + (float)(g->ox + i) * scale;
                float py = baseline + (float)(g->oy + j) * scale;
                float x, y;
                project(f, px + 1.4f, py + 1.4f, &x, &y);
                plot(c, (int)floorf(x), (int)floorf(y), &SHADOW, cov * 0.9f);
                project(f, px, py, &x, &y);
                plot(c, (int)floorf(x), (int)floorf(y), &HUD, cov);
            }
        }
        pen += (float)g->adv * scale;
    }
}

/* One label, centred at (lx, ly) in ladder coordinates. */
static void label(canvas *c, const frame *f, const char *text, float lx, float ly, float gw, float gh) {
    if (__atomic_load_n(&g_face, __ATOMIC_ACQUIRE)) {
        text_draw(c, f, text, lx, ly, gh);
        return;
    }
    int n = (int)strlen(text);
    float adv = gw * 1.30f;
    float w = (float)n * gw + (float)(n - 1) * (adv - gw);
    float x = lx - w * 0.5f, y = ly - gh * 0.5f;
    for (; *text; text++, x += adv) glyph(c, f, *text, x, y, gw, gh);
}

/* The labels are drawn at the face's own digit height - the size the OSD they match has on screen. */
static float label_height(void) {
    const fface *f = __atomic_load_n(&g_face, __ATOMIC_ACQUIRE);
    return f && f->dig_h > 0 ? (float)f->dig_h : 22.f;
}

/* The drawn width of a label, so its outer edge stays clear of the rung it belongs to. */
static float label_width(const char *text, float gh) {
    const fface *f = __atomic_load_n(&g_face, __ATOMIC_ACQUIRE);
    if (!f) {
        int n = (int)strlen(text);
        return (float)n * 13.f + (float)(n - 1) * 13.f * 0.30f;
    }
    float scale = gh / (float)(f->dig_h > 0 ? f->dig_h : 22);
    float w = 0.f;
    for (const char *p = text; *p; p++) {
        const fglyph *g = fglyph_get(f, *p);
        w += g ? (float)g->adv * scale : 10.f * scale;
    }
    return w;
}

/* The gauge fill keeps the OSD white through its safe half, then moves smoothly to red: the
 * battery as it falls towards empty, the throttle as it climbs towards full. */
static ink gauge_ink(int pct, int red_high) {
    ink in = HUD;
    float t = red_high ? ((float)pct - 50.f) / 50.f : (50.f - (float)pct) / 50.f;
    if (t <= 0.f) return in;
    if (t > 1.f) t = 1.f;
    const ink red = { 1.f, 0.19f, 0.14f, 1.f };
    in.r += (red.r - in.r) * t;
    in.g += (red.g - in.g) * t;
    in.b += (red.b - in.b) * t;
    return in;
}

/* A vertical bar gauge, as on the reference HUD: an outline, quarter ticks and a fill from the
 * bottom, with the percentage just above it. `red_high`: the fill reddens towards 100% (throttle)
 * instead of towards 0% (battery). */
static void gauge(canvas *c, float x, float y0, float y1, int pct, int red_high) {
    const float w = 11.f, th = 2.5f;
    frame id = { 0.f, 0.f, 0.f, 1.f };     /* screen-aligned text */
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    if (pct > 0) {
        /* The fill spans the whole frame and is drawn first; the frame goes over its edges, so
         * there is no bright gap between the bar and the outline. Whole pixels, once each:
         * overlapping anti-aliased rows would make the bar's alpha depend on where its top edge
         * falls, i.e. on the value itself. */
        const ink fill = gauge_ink(pct, red_high);
        float top = y1 - (y1 - y0) * (float)pct / 100.f;
        int xa = (int)ceilf(x - w * 0.5f), xb = (int)floorf(x + w * 0.5f);
        int ya = (int)ceilf(top), yb = (int)floorf(y1);
        for (int y = ya; y <= yb; y++)
            for (int xx = xa; xx <= xb; xx++) plot(c, xx, y, &fill, 1.f);
    }
    stroke(c, x - w * 0.5f, y0, x + w * 0.5f, y0, th);
    stroke(c, x - w * 0.5f, y1, x + w * 0.5f, y1, th);
    stroke(c, x - w * 0.5f, y0, x - w * 0.5f, y1, th);
    stroke(c, x + w * 0.5f, y0, x + w * 0.5f, y1, th);
    for (int i = 1; i < 4; i++) {
        float y = y1 - (y1 - y0) * (float)i * 0.25f;
        stroke(c, x - w * 0.5f - 5.f, y, x - w * 0.5f, y, th);
        stroke(c, x + w * 0.5f, y, x + w * 0.5f + 5.f, y, th);
    }
    char text[8];
    snprintf(text, sizeof text, "%d%%", pct);
    const float lh = label_height();
    label(c, &id, text, x, y0 - (lh * 0.5f + 8.f), 13.f, lh);
}

/* HUD style: thin white lines, rungs that reach towards the edges with a small tick at their
 * inner end pointing at the horizon, small numbers just outside the outer ends, and the fixed
 * waterline symbol (a circle on a line, with a tick above it) in the middle. */
static void render(uint32_t *px, float pitch, float roll, int proj_idx, int angle, int span, int width, int opacity, int labels,
                   int gauges, int batt, int thr) {
    canvas c = { px, CARD_W, CARD_H };
    memset(px, 0, (size_t)CARD_W * (size_t)CARD_H * 4u);
    g_alpha = (float)(opacity < 10 ? 10 : opacity > 100 ? 100 : opacity) / 100.f;
    int tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    if (tint < 0 || tint >= TINT_COUNT) tint = TINT_WHITE;
    HUD.r = (float)TINTS[tint].r / 255.f;
    HUD.g = (float)TINTS[tint].g / 255.f;
    HUD.b = (float)TINTS[tint].b / 255.f;
    if (proj_idx < 0 || proj_idx >= PROJ_COUNT) proj_idx = PROJ_FALLBACK;

    const float k_rad = 0.01745329252f;
    const float vhalf = PROJECTIONS[proj_idx].vfov * 0.5f * k_rad;
    const float tanv = tanf(vhalf);
    const float rad = -roll * k_rad;
    frame f = { (float)CARD_W * 0.5f, (float)CARD_H * 0.5f, sinf(rad), cosf(rad) };
    const float half_w = (float)CARD_W * 0.5f;
    const float half_h = (float)CARD_H * 0.5f;
    const float gw = 13.f;                     /* seven-segment fallback digits */
    const float lh = label_height();           /* the OSD's own text size */
    const float gap = 62.f;                    /* the 0 line's hole around the W symbol */
    const float rung_gap = gap * 2.f;          /* the rungs leave twice that space */
    const float widest = half_w - 56.f;        /* room for the numbers outside */
    float len = widest * (float)(width < 10 ? 10 : width > 100 ? 100 : width) / 100.f;
    if (len < rung_gap + 40.f) len = rung_gap + 40.f;
    const float tick = 15.f;                   /* the claw at each rung's inner end */
    const float th = 5.f;

    /* The aircraft's pitch is positive nose-up; the camera uptilt lifts the optical axis, so
     * both the ladder's horizon and its rungs move by (pitch + uptilt) on screen. */
    const float eff = pitch + (float)angle;
    /* the labelled rungs only: every 10 degrees */
    int p0 = (int)ceilf((eff - (float)span) / 10.f) * 10;
    int p1 = (int)floorf((eff + (float)span) / 10.f) * 10;
    for (int p = p0; p <= p1; p += 10) {
        if (p == 0) continue;
        float ly = tanf((eff - (float)p) * k_rad) / tanv * half_h;
        if (!isfinite(ly) || fabsf(ly) > half_h - (lh * 0.5f + 4.f)) continue;
        if (p < 0) {
            rung_dashed(&c, &f, -rung_gap, -len, ly, th);
            rung_dashed(&c, &f, rung_gap, len, ly, th);
        } else {
            rung(&c, &f, -len, -rung_gap, ly, th);
            rung(&c, &f, rung_gap, len, ly, th);
        }
        /* the claw points at the horizon: down for rungs above it, up for those below */
        float d = p > 0 ? tick : -tick;
        float ax, ay, bx, by;
        project(&f, -rung_gap, ly, &ax, &ay);
        project(&f, -rung_gap, ly + d, &bx, &by);
        stroke(&c, ax, ay, bx, by, th);
        project(&f, rung_gap, ly, &ax, &ay);
        project(&f, rung_gap, ly + d, &bx, &by);
        stroke(&c, ax, ay, bx, by, th);
        if (labels) {
            char text[8];
            snprintf(text, sizeof text, "%d", p);
            float tw = label_width(text, lh);
            float at = len + 10.f + tw * 0.5f;
            float ty = ly;                     /* centred on the rung itself */
            label(&c, &f, text, at, ty, gw, lh);
            label(&c, &f, text, -at, ty, gw, lh);
        }
    }

    /* the 0° line: it is the ladder's own horizon, so it scrolls with the pitch (the flight-path
     * symbol stays at the centre). Its middle gap is half the rungs' (closer in than they are),
     * it reaches another 10% further out, and each outer end carries a downward tick */
    const float hly = tanf(eff * k_rad) / tanv * half_h;
    if (isfinite(hly) && fabsf(hly) <= half_h - 4.f) {
        float hlen = len * 1.10f * 1.10f * 0.95f;   /* the rungs' span +10%, +10%, now -5% */
        if (hlen > half_w - 6.f) hlen = half_w - 6.f;
        const float hgap = rung_gap * 0.5f;
        rung(&c, &f, -hlen, -hgap, hly, th);
        rung(&c, &f, hgap, hlen, hly, th);
        for (int side = -1; side <= 1; side += 2) {
            float ax, ay, bx, by;
            project(&f, (float)side * hlen, hly, &ax, &ay);
            project(&f, (float)side * hlen, hly + tick, &bx, &by);
            stroke(&c, ax, ay, bx, by, th);
        }
    }

    /* the fixed flight-path symbol: a line with a W-shaped wiggle in it, as on the HUD */
    float cx = half_w, cy = half_h;
    const float w = 12.f, dip = 10.f, tail = 23.f;
    float pts[7][2] = {
        { cx - tail, cy }, { cx - w, cy }, { cx - w * 0.5f, cy + dip }, { cx, cy },
        { cx + w * 0.5f, cy + dip }, { cx + w, cy }, { cx + tail, cy }
    };
    for (int i = 1; i < 7; i++)
        stroke(&c, pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1], th);

    /* battery on the left, throttle on the right */
    if (gauges) {
        /* The side bars keep their height but are centred vertically on the full-height card. */
        const float gx = 58.f, gy0 = (float)CARD_H * 0.5f - 140.f, gy1 = (float)CARD_H * 0.5f + 140.f;
        gauge(&c, gx, gy0, gy1, batt, 0);
        gauge(&c, (float)CARD_W - gx, gy0, gy1, thr, 1);
    }
}

/* ---- the overlay card (core.display's overlay file) ------------------------ */

/* core.display watches run/display/overlay (a tg_popup_hdr followed by CARD_W*CARD_H
 * premultiplied BGRA pixels) and shows it while this process holds flock(LOCK_EX) on
 * run/display/overlay.lock. A new placement is a new file renamed over the old one. */
static struct {
    int lock_fd;
    int fd;
    tg_popup_hdr *map;
    size_t len;
    char path[256];
    char lock_path[256];
    char tmp_path[256];
} g_ov = { .lock_fd = -1, .fd = -1 };

static uint32_t *g_frame;

static void overlay_init_paths(void) {
    if (g_ov.path[0]) return;
    snprintf(g_ov.path, sizeof g_ov.path, "%s/%s", TG_PATH_RUN, TG_FILE_OVERLAY);
    snprintf(g_ov.lock_path, sizeof g_ov.lock_path, "%s/%s", TG_PATH_RUN, TG_FILE_OVERLAY_LOCK);
    snprintf(g_ov.tmp_path, sizeof g_ov.tmp_path, "%s.%d.tmp", g_ov.path, (int)getpid());
}

static int overlay_begin(void) {
    overlay_init_paths();
    if (g_ov.map) return 0;
    int lock_fd = open(g_ov.lock_path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (lock_fd < 0) return -1;
    if (flock(lock_fd, LOCK_EX | LOCK_NB) < 0) {
        close(lock_fd);
        return -1;
    }
    unlink(g_ov.tmp_path);
    int fd = open(g_ov.tmp_path, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    size_t len = sizeof(tg_popup_hdr) + (size_t)CARD_W * (size_t)CARD_H * 4u;
    if (fd < 0 || ftruncate(fd, (off_t)len) < 0) {
        if (fd >= 0) close(fd);
        unlink(g_ov.tmp_path);
        close(lock_fd);
        return -1;
    }
    tg_popup_hdr *map = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        close(fd);
        unlink(g_ov.tmp_path);
        close(lock_fd);
        return -1;
    }
    memset(map, 0, sizeof *map);
    map->magic = TG_POPUP_MAGIC;
    map->x = CARD_X;
    map->y = CARD_Y;
    map->w = CARD_W;
    map->h = CARD_H;
    if (rename(g_ov.tmp_path, g_ov.path) < 0) {
        munmap(map, len);
        close(fd);
        unlink(g_ov.tmp_path);
        close(lock_fd);
        return -1;
    }
    g_ov.lock_fd = lock_fd;
    g_ov.fd = fd;
    g_ov.map = map;
    g_ov.len = len;
    return 0;
}

static void overlay_write(const uint32_t *px) {
    if (g_ov.map) tg_popup_write_card(g_ov.map, px, CARD_W, 1);
}

static void overlay_end(void) {
    if (g_ov.map) {
        munmap(g_ov.map, g_ov.len);
        g_ov.map = NULL;
    }
    if (g_ov.fd >= 0) {
        close(g_ov.fd);
        g_ov.fd = -1;
    }
    if (g_ov.path[0]) unlink(g_ov.path);
    if (g_ov.lock_fd >= 0) {
        close(g_ov.lock_fd);
        g_ov.lock_fd = -1;
    }
}

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static long long now_ms(void) { return (long long)(now_us() / 1000u); }

static void sleep_ms(int ms) {
    struct timespec ts = { ms / 1000, (long)(ms % 1000) * 1000000L };
    while (nanosleep(&ts, &ts) < 0 && errno == EINTR) {}
}

/* ---- the aircraft: the flight controller's OSD readout ---------------------- */

/* The message as dji_glasses' client receives it: 0x14 bytes of header, then the payload. */
typedef struct __attribute__((packed)) {
    uint32_t msg_id;
    uint16_t dst_machine, dst_host;
    uint16_t attrib, pad0;
    uint16_t seq, pad1;
    uint32_t len;
    uint8_t data[];
} duss_ev;

/* dji_glasses hands every display-port message (the FC's OSD canvas, command set 0x4e id 0x12) to
 * DisplayPortProcess. This library is preloaded before libapp_util.so, so this definition wins in
 * its PLT: we keep a copy of the canvas on the side and let DJI's function draw it. The FC prints
 * its attitude into that canvas - a signed decimal for pitch and one for roll, each after a label
 * glyph - which is the only aircraft attitude that reaches the goggles on an air unit driven by a
 * Betaflight/INAV flight controller. */
#define OSD_ROWS 24
#define OSD_COLS 64
#define OSD_CMD_WRITE 3                /* [3][row][col][attribute][text...] */
#define OSD_CMD_CLEAR 2
#define OSD_PITCH_LABEL 0x15           /* the glyph the FC puts before the pitch value */
#define OSD_ROLL_LABEL 0x14            /* ... and before the roll value */
#define DP_SYM "DisplayPortProcess"
typedef int (*dp_fn)(void *, duss_ev *, void *);

static pthread_mutex_t g_osd_mu = PTHREAD_MUTEX_INITIALIZER;
static uint8_t g_osd[OSD_ROWS][OSD_COLS];
static uint64_t g_osd_us;              /* the last canvas message (the OSD is alive) */
static uint32_t g_osd_count;
static struct {
    int valid;
    float pitch, roll;                 /* degrees, aircraft-referenced, positive pitch nose-up */
    uint64_t t_us;
} g_att;
static int g_batt_pct;                 /* pack voltage -> 2.5..4.2 V -> 0..100 % */
static int g_thr_pct = -1;             /* the FC's throttle readout, -1 until it is seen */
static void *g_rc;                     /* DeviceRCgChannelValue (the sticks) */
#define BATT_EMPTY 2.5f
#define BATT_FULL 4.2f

/* The throttle stick, in percent, from the same RC channel object DJI's own stick gauge uses. */
static int rc_throttle(void) {
    if (!g_rc) return 0;
    int v = *(const int *)((const char *)g_rc + 0x30);   /* CH2 */
    return v < 0 ? 0 : v > 100 ? 100 : v;
}
static uint64_t g_att_missing_us;      /* when the readout was first missing (0: present) */
static dp_fn g_real_dp;

/* " 02.2" or "-10.1": the FC prints a signed decimal in five cells. */
static int osd_number(int row, int col, float *out) {
    char b[12];
    int n = 0;
    for (int i = 0; i < (int)sizeof b - 1 && col + i < OSD_COLS; i++) {
        uint8_t ch = g_osd[row][col + i];
        if (ch < 0x20 || ch > 0x7e) break;
        b[n++] = (char)ch;
    }
    b[n] = 0;
    char *end;
    float v = strtof(b, &end);
    if (end == b) return 0;
    *out = v;
    return 1;
}

/* g_osd_mu held: pull the two values out of the canvas we just updated. */
static void osd_parse(void) {
    int have_pitch = 0, have_roll = 0;
    float p = 0.f, r = 0.f;
    for (int row = 0; row < OSD_ROWS; row++) {
        for (int col = 0; col + 1 < OSD_COLS; col++) {
            uint8_t ch = g_osd[row][col];
            if (ch == OSD_PITCH_LABEL && !have_pitch) {
                if (osd_number(row, col + 1, &p) && p >= -90.f && p <= 90.f) have_pitch = 1;
            } else if (ch == OSD_ROLL_LABEL && !have_roll) {
                if (osd_number(row, col + 1, &r) && r >= -180.f && r <= 180.f) have_roll = 1;
            }
        }
        if (have_pitch && have_roll) break;
    }
    /* the pack voltage: the number just before the 'V' unit glyph */
    for (int row = 0; row < OSD_ROWS; row++) {
        for (int col = 1; col < OSD_COLS; col++) {
            if (g_osd[row][col] != 0x06) continue;
            int e = col, b = col;
            while (b > 0) {
                uint8_t ch = g_osd[row][b - 1];
                if ((ch >= '0' && ch <= '9') || ch == '.') b--;
                else break;
            }
            char t[12];
            int n = e - b;
            if (n > 0 && n < (int)sizeof t) {
                memcpy(t, &g_osd[row][b], (size_t)n);
                t[n] = 0;
                float v = strtof(t, NULL);
                if (v >= 1.f && v <= 6.f) {
                    int pct = (int)((v - BATT_EMPTY) / (BATT_FULL - BATT_EMPTY) * 100.f + 0.5f);
                    g_batt_pct = pct < 0 ? 0 : pct > 100 ? 100 : pct;
                }
            }
        }
    }
    /* the throttle: its icon glyph followed by a right-aligned number */
    for (int row = 0; row < OSD_ROWS; row++) {
        for (int col = 0; col + 1 < OSD_COLS; col++) {
            if (g_osd[row][col] != 0x04) continue;
            char t[8];
            int n = 0;
            for (int i = 1; i < 6 && col + i < OSD_COLS && n < (int)sizeof t - 1; i++) {
                uint8_t ch = g_osd[row][col + i];
                if (ch != ' ' && (ch < '0' || ch > '9')) break;
                t[n++] = (char)ch;
            }
            t[n] = 0;
            char *end = t;
            long v = strtol(t, &end, 10);
            if (end != t && v >= 0 && v <= 100) g_thr_pct = (int)v;
        }
    }
    if (have_pitch && have_roll) {
        /* Betaflight prints pitch positive nose-down; keep the renderer's aircraft-referenced
         * pitch positive nose-up, so a nose-up pitch puts the horizon lower in the picture. */
        g_att.pitch = -p;
        g_att.roll = r;
        g_att.t_us = now_us();
        g_att.valid = 1;
        g_att_missing_us = 0;
    } else if (g_att_missing_us) {
        if (now_us() - g_att_missing_us > 2000000u) g_att.valid = 0;
    } else {
        g_att_missing_us = now_us();   /* the OSD repaints empty the cells for a moment */
    }
}

static void osd_feed(duss_ev *ev) {
    if (!ev || ev->len < 4) return;
    const uint8_t *d = ev->data;
    pthread_mutex_lock(&g_osd_mu);
    if (d[0] == OSD_CMD_CLEAR) {
        /* The FC clears the whole canvas a few times a second and repaints it: the cells go,
         * the last pitch and roll stay (osd_parse starts the missing watchdog). */
        memset(g_osd, ' ', sizeof g_osd);
    } else if (d[0] == OSD_CMD_WRITE) {
        int row = d[1], col = d[2];
        if (row < OSD_ROWS) {
            for (uint32_t i = 4; i < ev->len; i++) {
                int c = col + (int)(i - 4);
                if (c >= 0 && c < OSD_COLS) g_osd[row][c] = d[i];
            }
        }
        osd_parse();
    }
    g_osd_us = now_us();
    __atomic_add_fetch(&g_osd_count, 1, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&g_osd_mu);
}

/* Exported, and named after DJI's function: preloaded before libapp_util.so, this definition wins
 * in its PLT, so every display-port message lands here first. */
__attribute__((visibility("default")))
int tg_dp_process(void *client, duss_ev *ev, void *user) __asm__(DP_SYM);

__attribute__((visibility("default")))
int tg_dp_process(void *client, duss_ev *ev, void *user) {
    osd_feed(ev);
    dp_fn real = __atomic_load_n(&g_real_dp, __ATOMIC_RELAXED);
    if (!real) {
        real = (dp_fn)dlsym(RTLD_NEXT, DP_SYM);
        __atomic_store_n(&g_real_dp, real, __ATOMIC_RELAXED);
    }
    return real ? real(client, ev, user) : 0;
}

/* The aircraft's pitch and roll in degrees, and when the OSD was last heard from. 0: no readout
 * has been seen yet. */
static int aircraft_latest(float *pitch, float *roll, uint64_t *t_us, uint64_t *osd_us, uint32_t *count) {
    pthread_mutex_lock(&g_osd_mu);
    int ok = g_att.valid;
    if (ok) {
        *pitch = g_att.pitch;
        *roll = g_att.roll;
        *t_us = g_att.t_us;
    }
    *osd_us = g_osd_us;
    *count = g_osd_count;
    pthread_mutex_unlock(&g_osd_mu);
    return ok;
}

/* ---- attitude interpolation ------------------------------------------------- */

/* Attitude updates arrive at the source's rate (the FC OSD readout or the 100 Hz head IMU),
 * while the overlay is rendered every FRAME_MS. Keep the last two samples and linearly
 * interpolate between them (with a roll wrap across +/-180 deg), delayed by one sample interval
 * so the ladder position changes on every rendered frame without overshooting. */
typedef struct {
    int valid;
    uint64_t t0, t1;
    float p0, r0, p1, r1;
} attitude_interp;

static void attitude_push(attitude_interp *s, float pitch, float roll, uint64_t t_us) {
    if (!s->valid) {
        s->valid = 1;
        s->t0 = s->t1 = t_us;
        s->p0 = s->p1 = pitch;
        s->r0 = s->r1 = roll;
        return;
    }
    if (t_us <= s->t1) {
        s->p1 = pitch;
        s->r1 = roll;
        return;
    }
    s->t0 = s->t1;
    s->p0 = s->p1;
    s->r0 = s->r1;
    s->t1 = t_us;
    s->p1 = pitch;
    s->r1 = roll;
    if (s->t1 - s->t0 > 500000u) {      /* a long gap: snap instead of sweeping */
        s->t0 = s->t1;
        s->p0 = s->p1;
        s->r0 = s->r1;
    }
}

static void attitude_sample(const attitude_interp *s, uint64_t t_us, float *pitch, float *roll) {
    if (!s->valid) {
        *pitch = 0.f;
        *roll = 0.f;
        return;
    }
    const uint64_t span = s->t1 - s->t0;
    if (!span) {
        *pitch = s->p1;
        *roll = s->r1;
        return;
    }
    float alpha = (float)((double)((int64_t)(t_us - s->t1)) / (double)span);
    if (alpha < 0.f) alpha = 0.f;
    if (alpha > 1.f) alpha = 1.f;
    *pitch = s->p0 + (s->p1 - s->p0) * alpha;
    float dr = s->r1 - s->r0;
    while (dr > 180.f) dr -= 360.f;
    while (dr < -180.f) dr += 360.f;
    float r = s->r0 + dr * alpha;
    while (r > 180.f) r -= 360.f;
    while (r < -180.f) r += 360.f;
    *roll = r;
}

/* One Euro filter on the interpolated attitude: at rest the cutoff is OE_MIN_CUTOFF
 * (strong noise suppression); as the angular rate grows the cutoff rises by OE_BETA * |rate|,
 * so fast maneuvers pass with little lag. Roll uses shortest-arc differences so a wrap across
 * +/-180 deg does not swing the ladder around. */
typedef struct {
    int valid;
    uint64_t t_us;
    float pitch, roll;              /* filtered angle, degrees */
    float prev_pitch, prev_roll;    /* last input, for the derivative */
    float d_pitch, d_roll;          /* filtered derivative, deg/s */
} attitude_smooth;

static float oe_alpha(float cutoff_hz, float dt) {
    if (cutoff_hz <= 0.f) return 1.f;
    const float tau = 1.f / (2.f * 3.14159265f * cutoff_hz);
    return dt / (dt + tau);
}

static float oe_wrap(float d) {
    while (d > 180.f) d -= 360.f;
    while (d < -180.f) d += 360.f;
    return d;
}

static void attitude_smooth_reset(attitude_smooth *s) { s->valid = 0; }

static void attitude_smooth_step(attitude_smooth *s, float pitch, float roll, uint64_t t_us) {
    if (!s->valid) {
        s->valid = 1;
        s->t_us = t_us;
        s->pitch = s->prev_pitch = pitch;
        s->roll = s->prev_roll = roll;
        s->d_pitch = s->d_roll = 0.f;
        return;
    }
    if (t_us <= s->t_us) return;
    float dt = (float)(t_us - s->t_us) / 1000000.f;
    s->t_us = t_us;
    if (dt > 0.5f) {                    /* a long gap: snap instead of sweeping */
        s->pitch = s->prev_pitch = pitch;
        s->roll = s->prev_roll = roll;
        s->d_pitch = s->d_roll = 0.f;
        return;
    }
    const float ad = oe_alpha(OE_D_CUTOFF, dt);
    s->d_pitch += ((pitch - s->prev_pitch) / dt - s->d_pitch) * ad;
    s->d_roll += (oe_wrap(roll - s->prev_roll) / dt - s->d_roll) * ad;
    const float ap = oe_alpha(OE_MIN_CUTOFF + OE_BETA * fabsf(s->d_pitch), dt);
    const float ar = oe_alpha(OE_MIN_CUTOFF + OE_BETA * fabsf(s->d_roll), dt);
    s->pitch += (pitch - s->pitch) * ap;
    s->roll += oe_wrap(roll - s->roll) * ar;
    while (s->roll > 180.f) s->roll -= 360.f;
    while (s->roll < -180.f) s->roll += 360.f;
    s->prev_pitch = pitch;
    s->prev_roll = roll;
}

/* The goggles' panel refresh from /proc/display/timing (VOP 0, the active line). Returns 0
 * when the file or the active mode is not available; the caller then keeps 60 Hz. */
static double panel_refresh_hz(void) {
    FILE *fp = fopen("/proc/display/timing", "r");
    if (!fp) return 0.0;
    char line[512];
    double hz = 0.0;
    while (fgets(line, sizeof line, fp)) {
        if (strncmp(line, "VOP 0:", 6) != 0 || !strstr(line, "active")) continue;
        const char *p = strchr(line, ':');
        unsigned long long clk = 0;
        double fps = 0.0;
        if (p && sscanf(p + 1, "%llu %lf", &clk, &fps) == 2 && fps > 20.0 && fps < 240.0) hz = fps;
        break;
    }
    fclose(fp);
    return hz;
}

/* Advance the One Euro filter on the panel's fixed tick grid, sampling the interpolated source
 * at every tick. This makes the filter and its velocity estimate run at the panel rate (60 or
 * 100 Hz) instead of only when the UI publishes a card (~15-20 Hz). `t_us` is the latest time
 * the caller has data for; ticks are generated at exact multiples of `period_us` from the last
 * filter time, so the cadence does not drift with loop wakeups. */
static void attitude_clock(attitude_interp *att, attitude_smooth *sm, uint64_t period_us, uint64_t t_us) {
    if (!att->valid || period_us < 1000u) return;
    float p, r;
    if (!sm->valid) {
        attitude_sample(att, t_us, &p, &r);
        attitude_smooth_step(sm, p, r, t_us);
        return;
    }
    if (t_us <= sm->t_us) return;
    if (t_us - sm->t_us > 500000u) {       /* a long gap: snap instead of sweeping */
        attitude_sample(att, t_us, &p, &r);
        attitude_smooth_step(sm, p, r, t_us);
        return;
    }
    while (t_us >= sm->t_us + period_us) {
        const uint64_t tick = sm->t_us + period_us;
        attitude_sample(att, tick, &p, &r);
        attitude_smooth_step(sm, p, r, tick);
    }
}

/* The filtered attitude at an arbitrary render time: bring the canonical filter up to the
 * panel grid, then advance a copy over the remainder of the current tick. */
static void attitude_at(attitude_interp *att, attitude_smooth *sm, uint64_t period_us, uint64_t t_us,
                        float *pitch, float *roll) {
    attitude_clock(att, sm, period_us, t_us);
    float p, r;
    attitude_sample(att, t_us, &p, &r);
    attitude_smooth view = *sm;
    attitude_smooth_step(&view, p, r, t_us);
    *pitch = view.pitch;
    *roll = view.roll;
}

/* ---- the worker: attitude source and renderer ------------------------------ */

static void *worker(void *arg) {
    (void)arg;
    int fd = -1, last_open = TG_HUB_OK, last_event = TG_HUB_OK, logged_overlay = 0;
    long long next_try = 0, next_frame = 0;
    uint64_t last_sample = 0;
    attitude_interp att;
    attitude_smooth sm;
    memset(&att, 0, sizeof att);
    memset(&sm, 0, sizeof sm);
    float raw_pitch = 0.f, raw_roll = 0.f, pitch = 0.f, roll = 0.f;
    int raw_valid = 0, have = 0, seen_push = 0;
    uint64_t last_debug = 0, lost_since = 0;
    unsigned long last_ui_frames = 0;
    long long last_due_ms = 0, last_detect_ms = 0, last_panel_ms = 0;
    double panel_hz = 60.0, panel_logged = -1.0;
    uint64_t panel_us = 16667u;
    int seen_sync = 0;
    unsigned long render_count = 0;

    status_set(LADDER_WAITING);
    while (!__atomic_load_n(&g_stop, __ATOMIC_RELAXED)) {
        int src = __atomic_load_n(&g_source, __ATOMIC_RELAXED);
        uint64_t now = now_us();

        if (src != SRC_HEAD) {
            /* The aircraft is here: its OSD arrives in this very process (the interposer above),
             * so the hub is not used and DJI keeps its head tracking. */
            if (fd >= 0) {
                tg_hub_close(fd);
                fd = -1;
                have = 0;
                attitude_smooth_reset(&sm);
                next_try = 0;
                last_open = TG_HUB_OK;
            }
            float p, r;
            uint64_t at, osd_at;
            uint32_t osd_n;
            if (aircraft_latest(&p, &r, &at, &osd_at, &osd_n) && now - osd_at < OSD_STALE_US) {
                if (__atomic_load_n(&g_flip_pitch, __ATOMIC_RELAXED)) p = -p;
                if (__atomic_load_n(&g_flip_roll, __ATOMIC_RELAXED)) r = -r;
                if (!seen_push) {
                    seen_push = 1;
                    TG_LOG(H, TG_INFO, "aircraft attitude: reading the flight controller's OSD");
                }
                uint64_t t_sample = now_us();
                if (!raw_valid || p != raw_pitch || r != raw_roll) {
                    raw_pitch = p;
                    raw_roll = r;
                    raw_valid = 1;
                    attitude_push(&att, p, r, t_sample);
                }
                last_sample = t_sample;
                have = 1;
                status_set(LADDER_ACTIVE_AIRCRAFT);
                if (now - last_debug >= 1000000) {
                    last_debug = now;
                    TG_LOG(H, TG_DEBUG, "aircraft attitude: pitch %+.1f roll %+.1f (OSD %+.1f/%+.1f, rate %+.0f/%+.0f deg/s, %u messages, batt %d%% thr %d%%, %lu renders, %lu UI frames)",
                           (double)sm.pitch, (double)sm.roll, (double)p, (double)r,
                           (double)sm.d_pitch, (double)sm.d_roll, osd_n,
                           __atomic_load_n(&g_batt_pct, __ATOMIC_RELAXED),
                           __atomic_load_n(&g_thr_pct, __ATOMIC_RELAXED) >= 0
                               ? __atomic_load_n(&g_thr_pct, __ATOMIC_RELAXED) : rc_throttle(),
                           render_count, D ? D->frames() : 0ul);
                }
            } else {
                have = 0;
                raw_valid = 0;
                att.valid = 0;
                attitude_smooth_reset(&sm);
                status_set(LADDER_WAITING);
                sleep_ms(10);
            }
        } else {
            if (fd < 0) {
                long long t = now_ms();
                if (t >= next_try) {
                    int st = TG_HUB_OK;
                    fd = tg_hub_open("evan_zubov_hud", NULL, &st);
                    if (fd < 0) {
                        next_try = t + RETRY_MS;
                        if (st != last_open) {
                            TG_LOG(H, st == TG_HUB_E_NOHUB ? TG_DEBUG : TG_WARN, "hub: %s", tg_hub_strerror(st));
                            last_open = st;
                        }
                        status_set(LADDER_NO_HUB);
                    } else {
                        int r = tg_hub_subscribe(fd, TG_HUB_TOPIC_IMU);
                        if (r != TG_HUB_OK) {
                            TG_LOG(H, TG_WARN, "cannot subscribe to the head IMU: %s", tg_hub_strerror(r));
                            tg_hub_close(fd);
                            fd = -1;
                            next_try = t + RETRY_MS;
                            status_set(LADDER_NO_HUB);
                        } else {
                            TG_LOG(H, TG_INFO, "subscribed to the head IMU");
                            last_open = TG_HUB_OK;
                            last_event = TG_HUB_OK;
                            status_set(LADDER_WAITING);
                        }
                    }
                } else {
                    sleep_ms(20);
                }
            }

            tg_hub_msg m;
            int got = 0;
            if (fd >= 0) {
                got = tg_hub_recv(fd, &m, 10);
                if (got < 0) {
                    TG_LOG(H, TG_WARN, "hub connection lost");
                    tg_hub_close(fd);
                    fd = -1;
                    have = 0;
                    raw_valid = 0;
                    att.valid = 0;
                    attitude_smooth_reset(&sm);
                    next_try = now_ms() + RETRY_MS;
                    status_set(LADDER_WAITING);
                }
            }

            if (got > 0 && m.hdr.type == TG_HUB_SAMPLE && m.hdr.topic == TG_HUB_TOPIC_IMU) {
                float yaw, p, r;
                tg_hub_imu_ypr(&m.u.imu, &yaw, &p, &r);
                if (!isfinite(p) || !isfinite(r)) continue;
                if (__atomic_load_n(&g_flip_roll, __ATOMIC_RELAXED)) r = -r;
                uint64_t t = now_us();
                attitude_push(&att, p, r, t);
                last_sample = t;
                have = 1;
                status_set(LADDER_ACTIVE_HEAD);
            } else if (got > 0 && m.hdr.type == TG_HUB_EVENT && m.hdr.topic == TG_HUB_TOPIC_IMU) {
                if (m.hdr.status != last_event) {
                    TG_LOG(H, m.hdr.status == TG_HUB_E_UNAVAILABLE ? TG_INFO : TG_WARN, "head IMU: %s",
                           tg_hub_strerror(m.hdr.status));
                    last_event = m.hdr.status;
                }
                if (m.hdr.status == TG_HUB_E_UNAVAILABLE) status_set(LADDER_BUSY);
                else if (m.hdr.status == TG_HUB_E_FAILED) status_set(LADDER_WAITING);
                have = 0;
                raw_valid = 0;
                att.valid = 0;
                attitude_smooth_reset(&sm);
            }
        }

        /* Render one overlay frame per new UI frame (D->frames() counts the GUI's pushed
         * frames), so the card advances in step with the panel instead of beating against it
         * with a free-running timer. If the UI goes completely idle (no frame for STALL_MS),
         * write one card anyway so the next redraw picks it up; without core.display's
         * frame counter, fall back to the free-running FRAME_MS timer. */
        if (have && att.valid) attitude_clock(&att, &sm, panel_us, now_us());

        long long t = now_ms();
        if (t - last_panel_ms >= 2000) {
            last_panel_ms = t;
            double hz = panel_refresh_hz();
            if (hz <= 0.0) hz = 60.0;       /* no timing file: keep the 60 Hz default */
            if (fabs(hz - panel_logged) > 0.01) {
                panel_logged = hz;
                panel_hz = hz;
                panel_us = (uint64_t)(1000000.0 / panel_hz + 0.5);
                TG_LOG(H, TG_INFO, "panel clock: %.2f Hz, filter tick %llu us", panel_hz,
                       (unsigned long long)panel_us);
            }
        }
        if (D && t - last_detect_ms >= 500) {
            last_detect_ms = t;
            if (!__atomic_exchange_n(&g_det_queued, 1, __ATOMIC_ACQ_REL)) {
                if (D->ui_post(ui_detect, NULL) < 0) __atomic_store_n(&g_det_queued, 0, __ATOMIC_RELEASE);
            }
        }
        int due = 0, from_frame = 0;
        if (D) {
            unsigned long uf = D->frames();
            if (uf != last_ui_frames) {
                last_ui_frames = uf;
                due = 1;
                from_frame = 1;
            } else if (t - last_due_ms >= STALL_MS) {
                due = 1;
            }
        } else if (t >= next_frame) {
            due = 1;
        }
        if (!due) {
            sleep_ms(1);
            continue;
        }
        last_due_ms = t;
        next_frame = t + FRAME_MS;
        if (from_frame && !seen_sync && g_ov.map) {
            seen_sync = 1;
            TG_LOG(H, TG_INFO, "frame sync: following the UI's frames");
        }

        uint64_t render_us = now_us();
        if (have && render_us - last_sample <= STALE_US) {
            lost_since = 0;
            attitude_at(&att, &sm, panel_us, render_us, &pitch, &roll);
            if (!g_ov.map) {
                if (overlay_begin() == 0) {
                    logged_overlay = 0;
                    TG_LOG(H, TG_INFO, "overlay card %dx%d at %d,%d", CARD_W, CARD_H, CARD_X, CARD_Y);
                } else if (!logged_overlay++) {
                    TG_LOG(H, TG_WARN, "overlay is busy or unavailable; retrying");
                }
            }
            if (g_ov.map) {
                int angle = src == SRC_AIRCRAFT ? __atomic_load_n(&g_angle, __ATOMIC_RELAXED) : 0;
                render(g_frame, pitch, roll, __atomic_load_n(&g_proj, __ATOMIC_RELAXED), angle,
                       __atomic_load_n(&g_span, __ATOMIC_RELAXED),
                       __atomic_load_n(&g_width, __ATOMIC_RELAXED), __atomic_load_n(&g_opacity, __ATOMIC_RELAXED),
                       __atomic_load_n(&g_labels, __ATOMIC_RELAXED),
                       __atomic_load_n(&g_gauges, __ATOMIC_RELAXED), __atomic_load_n(&g_batt_pct, __ATOMIC_RELAXED),
                       __atomic_load_n(&g_thr_pct, __ATOMIC_RELAXED) >= 0
                           ? __atomic_load_n(&g_thr_pct, __ATOMIC_RELAXED) : rc_throttle());
                overlay_write(g_frame);
                render_count++;
            }
        } else if (g_ov.map) {
            /* no attitude for a moment (e.g. an OSD repaint): keep the last frame, hide only
             * when it is really gone, so a brief gap does not blink the ladder */
            uint64_t tnow = now_us();
            if (!lost_since) lost_since = tnow;
            if (tnow - lost_since > 300000u) overlay_end();
        }
    }

    overlay_end();
    if (fd >= 0) tg_hub_close(fd);
    status_set(LADDER_OFF);
    return NULL;
}

/* ---- OSD colour: tint the original FC OSD atlases on the plugin level ------- */

/* Embedded Wizard fetches the four flight-controller OSD atlases through
 * EwLoadResource(descriptor, vmt_ResourcesBitmap). For a non-white colour we decode DJI's
 * stock XBmpRes stream, scale its RGBA channels to the selected tint, re-encode it and hand
 * the engine our variant; white passes DJI's own resource through untouched. When the colour
 * changes, the live DisplayPort view is asked to reload its atlas. */

typedef struct {                        /* ewextbmp.h XBmpFrameRes, 24 B */
    int opq_x, opq_y, opq_w, opq_h;
    unsigned int pixel1, pixel2;
} tint_frame;

typedef struct {                        /* ewextbmp.h XBmpRes, 80 B */
    unsigned int magic;
    int format;                         /* 1 = RGBA8888, straight alpha */
    int frame_w, frame_h;
    int delay, frames;
    const unsigned short *mapping;
    const tint_frame *frame_res;
    const void *pixel1, *pixel2;
    const unsigned int *clut;
    int compressed;
    const char *name;
} tint_bmp;

typedef struct {                        /* the 24-byte XVariant the UI passes to EwLoadResource */
    const void *entries;
    long count;
    long reserved;
} tint_variant;

typedef struct {                        /* one entry of that variant, 16 B */
    int lang, style;
    const void *block;
    int reserved;
} tint_entry;

#define TINT_ATLASES 4
static const char *const TINT_ATLAS_NAMES[TINT_ATLASES] = {
    "MxDisplayPortBFHDFont", "MxDisplayPortBFAutoFont",
    "MxDisplayPortINAVHDFont", "MxDisplayPortINAVAutoFont",
};

typedef struct {
    tint_entry entry;
    tint_variant variant;
    tint_bmp bmp;
    tint_frame frame;
    unsigned short mapping[2];
    unsigned int clut[1];
    unsigned char *stream;
    int built;
    int color;
} tinted_atlas;

static tinted_atlas g_tat[TINT_ATLASES];
static const void *g_tint_stock[TINT_ATLASES];
static int g_tint_stock_ready;
static void *g_tint_view;               /* the live DisplayPort view, NULL once destroyed */
static unsigned g_tint_served;

static void tint_stock_resolve(void) {
    if (g_tint_stock_ready) return;
    g_tint_stock_ready = 1;
    for (int k = 0; k < TINT_ATLASES; k++) {
        g_tint_stock[k] = dlsym(RTLD_NEXT, TINT_ATLAS_NAMES[k]);
        if (!g_tint_stock[k] && H) TG_LOG(H, TG_WARN, "%s not found; that OSD atlas stays untinted", TINT_ATLAS_NAMES[k]);
    }
}

static int tint_build_atlas(int i, int color) {
    tinted_atlas *a = &g_tat[i];
    if (a->built && a->color == color) return a->stream != NULL;
    free(a->stream);
    memset(a, 0, sizeof *a);
    a->built = 1;
    a->color = color;
    const void *desc = g_tint_stock[i];
    if (!desc) return 0;
    const tint_variant *v = desc;
    const tint_entry *e = v->entries;
    const tint_bmp *b = e ? e->block : NULL;
    if (!b || !b->pixel1 || b->frames < 1 || !b->frame_res || b->frame_w <= 0 || b->frame_h <= 0) return 0;
    const int fw = b->frame_w, fh = b->frame_h;
    const size_t bytes = (size_t)fw * (size_t)fh * 4u;
    unsigned char *px = malloc(bytes);
    if (!px) return 0;
    const unsigned char *src = (const unsigned char *)b->pixel1 + b->frame_res[0].pixel1;
    if (tint_ew_unpack(src, bytes, px, bytes) != 0) {
        free(px);
        return 0;
    }
    const unsigned tr = TINTS[color].r, tg = TINTS[color].g, tb = TINTS[color].b;
    for (size_t p = 0; p + 3 < bytes; p += 4) {
        px[p + 0] = (unsigned char)((unsigned)px[p + 0] * tr / 255u);
        px[p + 1] = (unsigned char)((unsigned)px[p + 1] * tg / 255u);
        px[p + 2] = (unsigned char)((unsigned)px[p + 2] * tb / 255u);
    }
    size_t stream_len = 0;
    unsigned char *stream = tint_ew_pack(px, bytes, &stream_len);
    free(px);
    if (!stream) return 0;
    a->stream = stream;
    a->mapping[0] = a->mapping[1] = 0xFFFF;
    a->clut[0] = 0;
    memset(&a->frame, 0, sizeof a->frame);
    a->bmp.magic = 0x626D7064u;
    a->bmp.format = 1;
    a->bmp.frame_w = fw;
    a->bmp.frame_h = fh;
    a->bmp.frames = 1;
    a->bmp.mapping = a->mapping;
    a->bmp.frame_res = &a->frame;
    a->bmp.pixel1 = stream;
    a->bmp.pixel2 = stream;
    a->bmp.clut = a->clut;
    a->bmp.compressed = 1;
    a->bmp.name = TINT_ATLAS_NAMES[i];
    a->entry.lang = 0;
    a->entry.style = 0;
    a->entry.block = &a->bmp;
    a->entry.reserved = 0;
    a->variant.entries = &a->entry;
    a->variant.count = 1;
    a->variant.reserved = 0;
    if (H) TG_LOG(H, TG_INFO, "%s tinted %s (%u B stream)", TINT_ATLAS_NAMES[i], TINTS[color].name, (unsigned)stream_len);
    return 1;
}

__attribute__((visibility("default"))) void *EwLoadResource(const void *res, const void *vmt) {
    static void *(*real)(const void *, const void *);
    if (!real) real = (void *(*)(const void *, const void *))dlsym(RTLD_NEXT, "EwLoadResource");
    if (!real) return 0;
    int tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    if (tint != TINT_WHITE && res) {
        tint_stock_resolve();
        for (int i = 0; i < TINT_ATLASES; i++) {
            if (g_tint_stock[i] != res) continue;
            if (tint_build_atlas(i, tint)) {
                g_tint_served++;
                return real(&g_tat[i].variant, vmt);
            }
            break;
        }
    }
    return real(res, vmt);
}

__attribute__((visibility("default"))) void DuDisplayPortView_onConfigChanged(void *view) {
    static void (*real)(void *);
    if (!real) real = (void (*)(void *))dlsym(RTLD_NEXT, "DuDisplayPortView_onConfigChanged");
    __atomic_store_n(&g_tint_view, view, __ATOMIC_RELEASE);
    if (real) real(view);
}

__attribute__((visibility("default"))) void DuDisplayPortView__Done(void *view) {
    static void (*real)(void *);
    if (!real) real = (void (*)(void *))dlsym(RTLD_NEXT, "DuDisplayPortView__Done");
    void *expected = view;
    __atomic_compare_exchange_n(&g_tint_view, &expected, NULL, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    if (real) real(view);
}

static void tint_reload_view_ui(void *arg) {
    (void)arg;
    void *view = __atomic_load_n(&g_tint_view, __ATOMIC_ACQUIRE);
    void (*real)(void *) = (void (*)(void *))dlsym(RTLD_NEXT, "DuDisplayPortView_onConfigChanged");
    if (view && real) real(view);
}



/* ---- camera and aspect ratio: detected from DJI's own UI objects ------------- */

/* DJI's stock UI holds the linked aircraft's product type and the live view's aspect ratio as
 * Embedded Wizard value bindings. They are read on the UI thread (EW objects are not
 * thread-safe) and turned into a projection index. Product types 140 and 141 are the O4 Air
 * Unit and the O4 Air Unit Pro (the same table the goggles' Select Aircraft list uses); any
 * other aircraft, or an aspect value we do not recognise, selects the fallback projection. */

typedef struct {
    void *(*auto_object)(void *, void *);
    int (*product_get)(void *);
    int (*aircraft_get)(void *);
    int (*vt_aspect_get)(void *);
    int (*video_ratio_get)(void *);
    int (*connected_get)(void *);
    int (*hdvt_aspect)(void);
    int (*cam_ratio)(void);
    void *product_ref, *product_vmt;
    void *aircraft_ref, *aircraft_vmt;
    void *vt_aspect_ref, *vt_aspect_vmt;
    void *video_ref, *video_vmt;
    void *status_ref, *status_vmt;
    int resolved;
} detector;
static detector g_det;
static int g_det_logged_prod = -2, g_det_logged_aircraft = -2, g_det_logged_conn = -2;
static int g_det_logged_vt = -2, g_det_logged_video = -2, g_det_logged_hdvt = -2, g_det_logged_cr = -2;
static int g_proj_logged = -1;

static void *det_sym(const char *name, void *fallback_lib) {
    void *p = dlsym(RTLD_DEFAULT, name);
    if (!p && fallback_lib) p = dlsym(fallback_lib, name);
    return p;
}

static void detect_resolve(void) {
    if (g_det.resolved) return;
    void *ew = NULL, *au = NULL;
    if (!(g_det.auto_object = dlsym(RTLD_DEFAULT, "EwGetAutoObject"))) {
        ew = dlopen("libew_gls.so", RTLD_NOW | RTLD_LOCAL);
        if (ew) g_det.auto_object = dlsym(ew, "EwGetAutoObject");
    }
    if (!g_det.auto_object) return;                 /* EW not loaded yet: try again later */
    if (!ew) ew = dlopen("libew_gls.so", RTLD_NOW | RTLD_LOCAL);
    au = dlopen("libapp_util.so", RTLD_NOW | RTLD_LOCAL);

    g_det.product_ref = det_sym("DeviceMiscgProductType", ew);
    g_det.product_vmt = det_sym("__vmt_DeviceMiscProductType", ew);
    g_det.product_get = (int (*)(void *))det_sym("DeviceMiscProductType_OnGetValue", ew);
    if (!g_det.product_get)
        g_det.product_get = (int (*)(void *))det_sym("DeviceMiscProductType__OnGetValue", ew);

    g_det.aircraft_ref = det_sym("DeviceSYSModegAircraftType", ew);
    g_det.aircraft_vmt = det_sym("__vmt_DeviceSYSModeAircraftType", ew);
    g_det.aircraft_get = (int (*)(void *))det_sym("DeviceSYSModeAircraftType_OnGetValue", ew);
    if (!g_det.aircraft_get)
        g_det.aircraft_get = (int (*)(void *))det_sym("DeviceSYSModeAircraftType__OnGetValue", ew);

    g_det.vt_aspect_ref = det_sym("DeviceVTgAspectRatio", ew);
    g_det.vt_aspect_vmt = det_sym("__vmt_DeviceVTAspectRatio", ew);
    g_det.vt_aspect_get = (int (*)(void *))det_sym("DeviceVTAspectRatio_OnGetValue", ew);
    if (!g_det.vt_aspect_get)
        g_det.vt_aspect_get = (int (*)(void *))det_sym("DeviceVTAspectRatio__OnGetValue", ew);

    g_det.video_ref = det_sym("DeviceCameragCameraVideo", ew);
    g_det.video_vmt = det_sym("__vmt_DeviceCameraCameraVideo", ew);
    g_det.video_ratio_get = (int (*)(void *))det_sym("DeviceCameraCameraVideo_OnGetVideoRatioIndex", ew);
    if (!g_det.video_ratio_get)
        g_det.video_ratio_get = (int (*)(void *))det_sym("DeviceCameraCameraVideo__OnGetVideoRatioIndex", ew);

    g_det.status_ref = det_sym("DuOSDgCommonStatus", ew);
    g_det.status_vmt = det_sym("__vmt_DuOSDCommonStatus", ew);
    g_det.connected_get = (int (*)(void *))det_sym("DuOSDCommonStatus_OnGetIsUavConnectedProp", ew);
    if (!g_det.connected_get)
        g_det.connected_get = (int (*)(void *))det_sym("DuOSDCommonStatus__OnGetIsUavConnectedProp", ew);

    g_det.hdvt_aspect = (int (*)(void))det_sym("hdvt_get_aspect_ratio", au);
    g_det.cam_ratio = (int (*)(void))det_sym("camctrl_get_video_ratio_wrap", au);
    g_det.resolved = 1;
}

static int det_obj_int(void *(*ao)(void *, void *), void *ref, void *vmt, int (*get)(void *)) {
    if (!ao || !ref || !vmt || !get) return -1;
    void *o = ao(ref, vmt);
    return o ? get(o) : -1;
}

/* Map the raw aspect values seen in the UI to ASPECT_*. On fw 01.00.1600 the camera's Video
 * Ratio index (DeviceCameraCameraVideo, mirrored by camctrl_get_video_ratio_wrap) is 2 for
 * 16:9 and 1 for 4:3; DeviceVTAspectRatio / hdvt_get_aspect_ratio stayed 0 in both modes. */
static int aspect_decode(int vt_aspect, int video_ratio, int hdvt_aspect, int cam_ratio) {
    (void)vt_aspect; (void)hdvt_aspect;
    int v = video_ratio >= 0 ? video_ratio : cam_ratio;
    if (v == 1) return ASPECT_4_3;
    if (v == 2) return ASPECT_16_9;
    return -1;
}

static int projection_pick(int cam, int aspect) {
    if (cam >= 0 && cam < CAM_COUNT && aspect >= 0 && aspect < ASPECT_COUNT)
        return PROJ_TABLE[cam][aspect];
    if (cam >= 0 && cam < CAM_COUNT) return PROJ_TABLE[cam][ASPECT_16_9];
    if (aspect >= 0 && aspect < ASPECT_COUNT) return PROJ_TABLE[CAM_O4][aspect];
    return PROJ_FALLBACK;
}

static const char *aspect_name(int aspect) {
    return aspect == ASPECT_4_3 ? "4:3" : aspect == ASPECT_16_9 ? "16:9" : "unknown";
}

static void ui_detect(void *arg) {
    (void)arg;
    detect_resolve();
    int prod = -1, aircraft = -1, conn = -1, vt = -1, video = -1, hdvt = -1, cr = -1;
    if (g_det.auto_object) {
        prod = det_obj_int(g_det.auto_object, g_det.product_ref, g_det.product_vmt, g_det.product_get);
        aircraft = det_obj_int(g_det.auto_object, g_det.aircraft_ref, g_det.aircraft_vmt, g_det.aircraft_get);
        conn = det_obj_int(g_det.auto_object, g_det.status_ref, g_det.status_vmt, g_det.connected_get);
        vt = det_obj_int(g_det.auto_object, g_det.vt_aspect_ref, g_det.vt_aspect_vmt, g_det.vt_aspect_get);
        video = det_obj_int(g_det.auto_object, g_det.video_ref, g_det.video_vmt, g_det.video_ratio_get);
    }
    if (g_det.hdvt_aspect) hdvt = g_det.hdvt_aspect();
    if (g_det.cam_ratio) cr = g_det.cam_ratio();

    int cam = -1;
    if (prod == 140) cam = CAM_O4;
    else if (prod == 141) cam = CAM_O4_PRO;
    int aspect = aspect_decode(vt, video, hdvt, cr);
    int proj = projection_pick(cam, aspect);

    __atomic_store_n(&g_det_product, prod, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_aircraft, aircraft, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_connected, conn, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_vt_aspect, vt, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_video_ratio, video, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_hdvt_aspect, hdvt, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_cam_ratio, cr, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_cam, cam, __ATOMIC_RELAXED);
    __atomic_store_n(&g_det_aspect, aspect, __ATOMIC_RELAXED);

    if (prod != g_det_logged_prod || aircraft != g_det_logged_aircraft || conn != g_det_logged_conn ||
        vt != g_det_logged_vt || video != g_det_logged_video || hdvt != g_det_logged_hdvt ||
        cr != g_det_logged_cr) {
        g_det_logged_prod = prod;
        g_det_logged_aircraft = aircraft;
        g_det_logged_conn = conn;
        g_det_logged_vt = vt;
        g_det_logged_video = video;
        g_det_logged_hdvt = hdvt;
        g_det_logged_cr = cr;
        TG_LOG(H, TG_INFO,
               "camera detect: product=%d aircraft=%d connected=%d vt_aspect=%d video_ratio=%d hdvt_aspect=%d cam_ratio=%d -> camera=%s aspect=%s",
               prod, aircraft, conn, vt, video, hdvt, cr,
               cam == CAM_O4 ? "O4" : cam == CAM_O4_PRO ? "O4 Pro" : "unknown", aspect_name(aspect));
    }
    if (proj != __atomic_load_n(&g_proj, __ATOMIC_RELAXED) || proj != g_proj_logged) {
        const int exact = cam >= 0 && cam < CAM_COUNT && aspect >= 0 && aspect < ASPECT_COUNT;
        g_proj_logged = proj;
        __atomic_store_n(&g_proj, proj, __ATOMIC_RELAXED);
        TG_LOG(H, TG_INFO, "projection: %s %s, vertical FOV %.1f deg%s", PROJECTIONS[proj].camera,
               PROJECTIONS[proj].aspect, (double)PROJECTIONS[proj].vfov, exact ? "" : " (fallback)");
    }
    __atomic_store_n(&g_det_queued, 0, __ATOMIC_RELEASE);
}

/* ---- settings and start/stop ----------------------------------------------- */

static void read_config(void) {
    char v[48];
    int on = H->cfg_get(NULL, "enabled", v, sizeof v) > 0 && v[0] == '1';
    int span = 30;
    if (H->cfg_get(NULL, "span", v, sizeof v) > 0) {
        span = atoi(v);
        if (span < 10) span = 10;
        if (span > 40) span = 40;
    }
    int width = 50;
    if (H->cfg_get(NULL, "width", v, sizeof v) > 0) {
        width = atoi(v);
        if (width < 10) width = 10;
        if (width > 100) width = 100;
    }
    int opacity = 100;
    if (H->cfg_get(NULL, "opacity", v, sizeof v) > 0) {
        opacity = atoi(v);
        if (opacity < 10) opacity = 10;
        if (opacity > 100) opacity = 100;
    }
    int gauges = H->cfg_get(NULL, "gauges", v, sizeof v) <= 0 || v[0] == '1';
    int labels = H->cfg_get(NULL, "labels", v, sizeof v) <= 0 || v[0] == '1';
    int source = SRC_AIRCRAFT;
    if (H->cfg_get(NULL, "source", v, sizeof v) > 0 && !strcmp(v, "Head")) source = SRC_HEAD;
    int angle = 0;
    if (H->cfg_get(NULL, "angle", v, sizeof v) > 0) angle = atoi(v);
    if (angle < -30) angle = -30;
    if (angle > 60) angle = 60;
    int flip_pitch = H->cfg_get(NULL, "flip_pitch", v, sizeof v) > 0 && v[0] == '1';
    int flip_roll = H->cfg_get(NULL, "flip_roll", v, sizeof v) > 0 && v[0] == '1';
    char color[16] = "white";
    if (H->cfg_get(NULL, "color", color, sizeof color) <= 0) snprintf(color, sizeof color, "white");
    int tint = TINT_WHITE;
    for (int i = 0; i < TINT_COUNT; i++)
        if (!strcmp(color, TINTS[i].name)) tint = i;
    __atomic_store_n(&g_enabled, on, __ATOMIC_RELAXED);
    __atomic_store_n(&g_tint, tint, __ATOMIC_RELAXED);
    __atomic_store_n(&g_span, span, __ATOMIC_RELAXED);
    __atomic_store_n(&g_width, width, __ATOMIC_RELAXED);
    __atomic_store_n(&g_opacity, opacity, __ATOMIC_RELAXED);
    __atomic_store_n(&g_gauges, gauges, __ATOMIC_RELAXED);
    __atomic_store_n(&g_labels, labels, __ATOMIC_RELAXED);
    __atomic_store_n(&g_source, source, __ATOMIC_RELAXED);
    __atomic_store_n(&g_angle, angle, __ATOMIC_RELAXED);
    __atomic_store_n(&g_flip_pitch, flip_pitch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_flip_roll, flip_roll, __ATOMIC_RELAXED);
}

static const char *source_name(int source) {
    return source == SRC_HEAD ? "head" : "aircraft";
}

/* g_mu held */
static int start_worker(void) {
    if (!D) return -1;
    if (!g_frame) {
        const size_t bytes = (size_t)CARD_W * (size_t)CARD_H * 4u;
        g_frame = malloc(bytes);
        if (!g_frame) {
            TG_LOG(H, TG_ERROR, "no memory for a %dx%d picture", CARD_W, CARD_H);
            return -1;
        }
    }
    __atomic_store_n(&g_stop, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_det_queued, 0, __ATOMIC_RELEASE);
    g_worker_source = __atomic_load_n(&g_source, __ATOMIC_RELAXED);
    if (pthread_create(&g_thread, NULL, worker, NULL) != 0) {
        TG_LOG(H, TG_ERROR, "cannot start the attitude thread");
        return -1;
    }
    g_running = 1;
    return 0;
}

/* g_mu held */
static void stop_worker(void) {
    if (!g_running) return;
    __atomic_store_n(&g_stop, 1, __ATOMIC_RELEASE);
    pthread_join(g_thread, NULL);
    g_running = 0;
}

__attribute__((visibility("default"))) void tg_mod_changed(int what) {
    if (what != TG_CHANGED_CONFIG) return;
    int old_tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    read_config();
    int new_tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    int source = __atomic_load_n(&g_source, __ATOMIC_RELAXED);
    pthread_mutex_lock(&g_mu);
    if (__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) {
        if (g_running && source != g_worker_source) stop_worker();   /* the hub is only for head mode */
        if (!g_running) start_worker();
    } else {
        stop_worker();
    }
    pthread_mutex_unlock(&g_mu);
    if (!__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) status_set(D ? LADDER_OFF : LADDER_NO_DISPLAY);
    if (new_tint != old_tint) {
        if (H) TG_LOG(H, TG_INFO, "OSD colour: %s", TINTS[new_tint].name);
        if (D && D->ui_post(tint_reload_view_ui, NULL) < 0)
            TG_LOG(H, TG_INFO, "OSD colour applies when the OSD view next reloads");
    }
}

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    H = host;
    char run[400];
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0)
        snprintf(g_status_path, sizeof g_status_path, "%s/" TG_HOME_STATUS, run);
    read_config();
    int tint = __atomic_load_n(&g_tint, __ATOMIC_RELAXED);
    TG_LOG(H, TG_INFO, "OSD colour: %s", TINTS[tint].name);
    D = H->service_get(TG_SERVICE_DISPLAY, TG_DISPLAY_VERSION);
    if (D) D->ui_post(font_load, NULL);
    if (!D) {
        TG_LOG(H, TG_WARN, "no display service version %d (core.display 1.1.0); nothing can be drawn", TG_DISPLAY_VERSION);
        status_set(LADDER_NO_DISPLAY);
        return 0;
    }
    if (!__atomic_load_n(&g_enabled, __ATOMIC_RELAXED)) {
        status_set(LADDER_OFF);
        return 0;
    }
    /* the sticks, as DJI's own OSD stick gauge reads them */
    {
        typedef void *(*auto_fn)(const void *, const void *);
        auto_fn ga = (auto_fn)dlsym(RTLD_DEFAULT, "EwGetAutoObject");
        void *obj = dlsym(RTLD_DEFAULT, "DeviceRCgChannelValue");
        void *vmt = dlsym(RTLD_DEFAULT, "__vmt_DeviceRCChannelValue");
        if (ga && obj && vmt) g_rc = ga(obj, vmt);
        if (!g_rc) TG_LOG(H, TG_WARN, "no RC channel object; the throttle gauge stays empty");
    }
    /* g_real_dp is resolved lazily, on the first display-port message: by then every preloaded mod
     * is in place, so the chain reaches the next interposer (the flight-path vector, if loaded
     * after this one) and only then DJI's handler. Resolving here, in tg_mod_init, would cache
     * DJI's function before a later mod is loaded and bypass its hook. */
    int source = __atomic_load_n(&g_source, __ATOMIC_RELAXED);
    pthread_mutex_lock(&g_mu);
    int rc = start_worker();
    pthread_mutex_unlock(&g_mu);
    if (rc < 0) return -1;
    TG_LOG(H, TG_INFO, "ready: %s-referenced pitch ladder, %dx%d card at %d,%d", source_name(source),
           CARD_W, CARD_H, CARD_X, CARD_Y);
    return 0;
}
