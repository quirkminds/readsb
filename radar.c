// Part of readsb, a Mode-S/ADSB/TIS message decoder.
//
// radar.c: terminal radar view (--radar)
//
// The receiver is in the center, aircraft are placed by true bearing and
// great circle distance. The furthest position received per degree is kept to
// show how far the antenna reaches.
//
// This file is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// any later version.
//
// This file is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

#include "readsb.h"
#include "radar.h"

// Antenna direction as given by the user.
// A compass shows magnetic north, bearings to aircraft use true north.
static struct {
    int set;
    int isTrue;
    double deg;
} antenna;

static double wrap360(double deg) {
    deg = fmod(deg, 360.0);
    return deg < 0 ? deg + 360.0 : deg;
}

int radarSetAntenna(const char *arg) {
    char *end;
    double deg = strtod(arg, &end);
    if (end == arg || !isfinite(deg) || deg < 0 || deg > 360) {
        return -1;
    }
    while (*end == ' ') {
        end++;
    }
    int isTrue = 0;
    // T: true, R: real (Spanish)
    if (*end && strchr("tTrR", *end)) {
        isTrue = 1;
        end++;
    }
    if (*end) {
        return -1;
    }
    antenna.set = 1;
    antenna.isTrue = isTrue;
    antenna.deg = wrap360(deg);
    return 0;
}

#ifdef DISABLE_INTERACTIVE
void radarInit() {}
void radarShow() {}
int radarWait() { return 1000; }
void radarCleanup() {}
#else

#include <curses.h>
#include <langinfo.h>
#include <locale.h>
#include <sys/ioctl.h>

#define REFRESH_MS 200 // aircraft data
#define FRAME_MS 16 // sweep, slower if the terminal doesn't keep up
#define FRAMES_AHEAD 3 // sent but not shown yet, more would add delay on a slow connection
#define KEY_SHOWN 0x7001 // the terminal has processed a frame
#define SWEEP_MS 6000 // one turn
#define SWEEP_TAIL 120.0 // degrees
#define SWEEP_LEVELS 16 // fewer levels: fewer characters to send
#define MAX_PLANES 512
#define PANEL_MIN 34
#define PANEL_MAX 46
#define RINGS 4
#define COV_BIN 5 // degrees per drawn coverage step
#define TRAIL_POINTS 40
#define TRAIL_INTERVAL (8 * SECONDS)

//
// ============================= Units ==========================
//

struct units {
    const char *name;
    const char *dist;
    double distM; // metres per unit
    const char *alt;
    double altM;
    const char *speed;
    double speedMs; // m/s per unit
    const char *vert;
    double vertMs;
};

static const struct units unitSets[] = {
    { "aviación", "NM", 1852.0, "ft", 0.3048, "kt", 1852.0 / 3600, "ft/min", 0.3048 / 60 },
    { "métrico", "km", 1000.0, "m", 1.0, "km/h", 1 / 3.6, "m/s", 1.0 },
    { "imperial", "mi", 1609.344, "ft", 0.3048, "mph", 0.44704, "ft/min", 0.3048 / 60 },
};
#define UNIT_SETS ((int) (sizeof(unitSets) / sizeof(unitSets[0])))

// distance between two rings, in the current unit
static const int ringSteps[] = { 1, 2, 5, 10, 15, 20, 25, 30, 40, 50, 75, 100, 125, 150, 200, 300, 500 };
#define RING_STEPS ((int) (sizeof(ringSteps) / sizeof(ringSteps[0])))

//
// ============================= State ==========================
//

enum { C_TEXT, C_DIM, C_RING, C_CROSS, C_COVER, C_ANTENNA, C_GOOD, C_BAD, C_PLANE };
#define PLANE_COLORS 12

enum { P_NONE, P_POSITION, P_ANTENNA, P_RESET };

struct rgb {
    uint8_t r, g, b;
};

static const struct rgb textColors[] = {
    [C_TEXT] = { 226, 232, 236 }, [C_DIM] = { 128, 142, 150 }, [C_RING] = { 58, 138, 129 }, [C_CROSS] = { 78, 145, 137 },
    [C_COVER] = { 190, 156, 255 },
    [C_ANTENNA] = { 255, 208, 80 }, [C_GOOD] = { 98, 214, 140 }, [C_BAD] = { 255, 105, 97 },
    // aircraft
    { 95, 215, 255 }, { 255, 145, 95 }, { 175, 245, 95 }, { 255, 135, 215 }, { 255, 240, 150 }, { 120, 170, 255 },
    { 60, 225, 185 }, { 255, 175, 175 }, { 210, 170, 255 }, { 230, 185, 90 }, { 150, 220, 250 }, { 130, 215, 130 } };

static const struct rgb baseColor = { 11, 15, 20 };
static const struct rgb sweepColor = { 135, 155, 175 };
static const struct rgb barColor = { 24, 32, 41 }; // header and footer
static const struct rgb selectColor = { 38, 56, 76 };

// what we remember about an aircraft while it is on screen
struct track {
    uint32_t addr;
    int color;
    int64_t seen;
    int points; // trail, newest last
    int64_t pointTime;
    struct { float dist, brg; } trail[TRAIL_POINTS];
};

struct plane {
    uint32_t addr;
    struct track *track;
    char name[12];
    int color;
    int hasPos, hasAlt, hasSpeed, hasTrack, hasVert, hasSquawk, ground;
    double dist; // metres
    double brg; // degrees true
    double alt; // metres
    double speed; // m/s
    double vert; // m/s
    float heading;
    double rssi;
    double age; // seconds
    uint32_t squawk;
};

// one character on screen
struct cell {
    char ch[5];
    uint8_t bold;
    uint8_t text; // labels must not be placed on other text
    struct rgb fg;
    struct rgb bg;
};

static struct {
    int active;
    int utf8;
    int colors; // 1 << 24, 256 or 8
    int units;
    int antennaUp;
    int hideCoverage;
    int hideSweep;
    // Private view, for photos. Hiding the coordinates is not enough: with the identity of a few aircraft
    // and where they are seen from here, the location can be calculated. Exact values would give them away.
    int private;
    int privateTurn; // the picture is mirrored and turned, 0: not chosen yet
    double sweep; // degrees on screen
    int autoZoom;
    int step; // index into ringSteps
    uint32_t selected;

    int prompt;
    char input[48];
    char notice[160];
    int64_t noticeUntil;

    // antenna reach, reset by the user or when the receiver location changes
    int64_t covSince;
    double covLat, covLon;
    float cov[360]; // metres
    double recDist, recBrg;
    char recName[12];

    struct plane planes[MAX_PLANES];
    int count;
    int withPos;
} R;

//
// ============================= Canvas ==========================
//
// Rings, reach, antenna direction and sweep are drawn on an image with 8 x 8 points per
// character. Each character then gets the block symbol and the two colors that come closest
// to its part of the image, which makes the lines look smooth.
// Trails are Braille dots, the cross uses box drawing characters.
// Text goes on top and keeps the background without the lines.
//

static struct cell *cells; // what we want to show
static struct cell *shown; // what the terminal shows
struct point { struct rgb color; uint8_t alpha; };
static struct point *image; // lines, 8 x 8 points per character of the radar area
static uint8_t *stroke; // line being drawn, same size
static struct rgb *under; // background of each character without lines
static uint8_t *dots; // Braille dots of the trails
static struct fitted { // result for each character, to draw only what changed
    struct cell cell;
    struct rgb under;
    uint16_t cover;
    uint8_t valid;
} *fitted;
static uint64_t imageKey; // what the image was drawn from
static int W, H;
static int viewCols, viewRows; // radar area in characters, starts at row 1 column 0
static double viewCx, viewCy, viewRad; // unit: one column, half a row

static struct cell *cellAt(int x, int y) {
    return (x < 0 || y < 0 || x >= W || y >= H) ? NULL : &cells[y * W + x];
}

static struct rgb mix(struct rgb a, struct rgb b, double amount) {
    return (struct rgb) {
        (uint8_t) lround(a.r + (b.r - a.r) * amount),
        (uint8_t) lround(a.g + (b.g - a.g) * amount),
        (uint8_t) lround(a.b + (b.b - a.b) * amount) };
}

static void fillRow(int x, int y, int len, struct rgb bg) {
    for (int i = 0; i < len; i++) {
        struct cell *c = cellAt(x + i, y);
        if (c) {
            c->bg = bg;
        }
    }
}

// text in the color of the background
static void invert(int x, int y, int len) {
    for (int i = 0; i < len; i++) {
        struct cell *c = cellAt(x + i, y);
        if (c) {
            c->bg = c->fg;
            c->fg = baseColor;
        }
    }
}

// column and row of a position
static int colOf(double x) {
    return (int) floor(x);
}
static int rowOf(double y) {
    return 1 + (int) floor(y / 2);
}

static int utf8Len(unsigned char c) {
    return c < 0x80 ? 1 : (c >> 5) == 0x6 ? 2 : (c >> 4) == 0xe ? 3 : (c >> 3) == 0x1e ? 4 : 1;
}

// number of terminal columns, all characters we use are one column wide
static int textWidth(const char *s) {
    int n = 0;
    for (; *s; s++) {
        n += ((unsigned char) *s & 0xc0) != 0x80;
    }
    return n;
}

// write text up to column limit, returns the column after the text
static int text(int x, int y, int limit, int color, int bold, const char *s) {
    while (*s) {
        int len = (int) strnlen(s, utf8Len((unsigned char) *s));
        struct cell *c = x < limit ? cellAt(x, y) : NULL;
        if (c) {
            memcpy(c->ch, s, len);
            c->ch[len] = 0;
            c->fg = textColors[color];
            c->bold = bold;
            c->text = 1;
        }
        s += len;
        x++;
    }
    return x;
}

__attribute__ ((format(printf, 6, 7)))
static int textf(int x, int y, int limit, int color, int bold, const char *format, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, format);
    vsnprintf(buf, sizeof(buf), format, ap);
    va_end(ap);
    return text(x, y, limit, color, bold, buf);
}

// closest color of the 256 color palette
static int color256(struct rgb c) {
    static const int level[] = { 0, 95, 135, 175, 215, 255 };
    const int in[] = { c.r, c.g, c.b };
    int cube[3];
    int cubeError = 0;
    for (int i = 0; i < 3; i++) {
        cube[i] = 0;
        for (int k = 1; k < 6; k++) {
            if (abs(level[k] - in[i]) < abs(level[cube[i]] - in[i])) {
                cube[i] = k;
            }
        }
        cubeError += (level[cube[i]] - in[i]) * (level[cube[i]] - in[i]);
    }
    int gray = imax(0, imin(23, ((c.r + c.g + c.b) / 3 - 3) / 10));
    int grayError = 0;
    for (int i = 0; i < 3; i++) {
        grayError += (8 + 10 * gray - in[i]) * (8 + 10 * gray - in[i]);
    }
    return grayError < cubeError ? 232 + gray : 16 + 36 * cube[0] + 6 * cube[1] + cube[2];
}

static char *putColor(char *p, char *end, struct rgb c, int background) {
    int base = background ? 48 : 38;
    if (R.colors > 256) {
        return safe_snprintf(p, end, "\033[%d;2;%d;%d;%dm", base, c.r, c.g, c.b);
    }
    if (R.colors == 256) {
        return safe_snprintf(p, end, "\033[%d;5;%dm", base, color256(c));
    }
    int basic = (c.r > 110) | (c.g > 110) << 1 | (c.b > 110) << 2;
    return safe_snprintf(p, end, "\033[%dm", (background ? 40 : 30) + basic);
}

static int sameColor(struct rgb a, struct rgb b) {
    return a.r == b.r && a.g == b.g && a.b == b.b;
}

static void writeAll(const char *p, size_t len) {
    while (len > 0) {
        ssize_t n = write(STDOUT_FILENO, p, len);
        if (n > 0) {
            p += n;
            len -= n;
        } else if (n < 0 && errno == EAGAIN) {
            msleep(1);
        } else if (n < 0 && errno != EINTR) {
            return; // terminal is gone, SIGHUP will end the program
        }
    }
}

// Send the characters that changed. curses can't show more than 256 colors here,
// it is only used for the keyboard and to set up the terminal.
static int framesAhead;
static int64_t lastShown; // last answer of the terminal, 0: it never answered
static int64_t lastSent;

static void flushCells() {
    static char *buf;
    static size_t alloc;
    size_t need = (size_t) W * H * 64 + 64;
    if (alloc < need) {
        sfree(buf);
        buf = cmalloc(need);
        alloc = need;
    }
    char *p = buf;
    char *end = buf + alloc;

    struct rgb fg = { 0 }, bg = { 0 };
    int bold = 0;
    int started = 0;
    int haveFg = 0;
    int at = -1; // cell the cursor is at
    for (int i = 0; i < W * H; i++) {
        struct cell *c = &cells[i];
        if (!c->ch[0] || c->ch[0] == ' ') {
            struct rgb color = c->bg;
            memset(c, 0, sizeof(*c)); // looks the same with any text color
            c->ch[0] = ' ';
            c->bg = color;
        } else if (!R.utf8 && (unsigned char) c->ch[0] >= 0x80) {
            memcpy(c->ch, "*\0\0\0", 5);
        }
        c->text = 0;
        if (!memcmp(c, &shown[i], sizeof(*c))) {
            continue;
        }
        shown[i] = *c;
        if (!started) {
            // 2026: show the whole update at once, ignored by terminals without support
            // 7: no line wrap, the last character would scroll the screen
            p = safe_snprintf(p, end, "\033[?2026h\033[?7l\033[0m");
        }
        if (at > 0 && i > at && i / W == at / W && at % W) {
            p = safe_snprintf(p, end, "\033[%dC", i - at);
        } else if (at != i || i % W == 0) {
            p = safe_snprintf(p, end, "\033[%d;%dH", i / W + 1, i % W + 1);
        }
        if (bold != c->bold) {
            p = safe_snprintf(p, end, "\033[%dm", c->bold ? 1 : 22);
            bold = c->bold;
        }
        if (c->ch[0] != ' ' && (!haveFg || !sameColor(fg, c->fg))) {
            haveFg = 1;
            p = putColor(p, end, c->fg, 0);
            fg = c->fg;
        }
        if (!started || !sameColor(bg, c->bg)) {
            p = putColor(p, end, c->bg, 1);
            bg = c->bg;
        }
        p = safe_snprintf(p, end, "%s", c->ch);
        started = 1;
        at = i + 1;
    }
    if (started) {
        p = safe_snprintf(p, end, "\033[0m\033[?7h\033[?2026l\033[5n");
        writeAll(buf, p - buf);
        // 5n: status report, the answer tells that everything before has arrived
        framesAhead++;
        lastSent = mstime();
    }
}

//
// ============================= Helpers ==========================
//

__attribute__ ((format(printf, 1, 2)))
static void notice(const char *format, ...) {
    va_list ap;
    va_start(ap, format);
    vsnprintf(R.notice, sizeof(R.notice), format, ap);
    va_end(ap);
    R.noticeUntil = mstime() + 8 * SECONDS;
}

static double declination() {
    if (!Modes.userLocationValid) {
        return 0;
    }
    time_t t = mstime() / 1000;
    struct tm utc;
    gmtime_r(&t, &utc);
    double dec, dip, ti, gv;
    if (geomag_calc(0, Modes.fUserLat, Modes.fUserLon, 1900.0 + utc.tm_year + utc.tm_yday / 365.0, &dec, &dip, &ti, &gv)) {
        return 0;
    }
    return dec;
}

static double antennaTrue() {
    return antenna.isTrue ? antenna.deg : wrap360(antenna.deg + declination());
}

// whole degrees for display, never 360
static int showDeg(double deg) {
    return (int) lround(wrap360(deg)) % 360;
}

static void resetCoverage() {
    memset(R.cov, 0, sizeof(R.cov));
    R.recDist = 0;
    R.covSince = mstime();
    R.covLat = Modes.fUserLat;
    R.covLon = Modes.fUserLon;
}

static struct track tracks[MAX_PLANES];

// Keep the color of an aircraft while it is on screen, hand out the least used color
static struct track *getTrack(uint32_t addr, int64_t now) {
    int used[PLANE_COLORS] = { 0 };
    struct track *oldest = &tracks[0];
    for (int i = 0; i < MAX_PLANES; i++) {
        struct track *t = &tracks[i];
        if (t->seen && t->addr == addr) {
            if (now - t->seen > Modes.interactive_display_ttl) {
                t->points = 0;
            }
            t->seen = now;
            return t;
        }
        if (t->seen && now - t->seen < Modes.interactive_display_ttl) {
            used[t->color]++;
        }
        if (t->seen < oldest->seen) {
            oldest = t;
        }
    }
    int best = addr % PLANE_COLORS;
    for (int i = 0; i < PLANE_COLORS; i++) {
        if (used[i] < used[best]) {
            best = i;
        }
    }
    memset(oldest, 0, sizeof(*oldest));
    oldest->addr = addr;
    oldest->color = best;
    oldest->seen = now;
    return oldest;
}

static void addTrail(struct plane *p, int64_t posTime) {
    struct track *t = p->track;
    if (t->points && posTime < t->pointTime + TRAIL_INTERVAL) {
        return;
    }
    if (t->points == TRAIL_POINTS) {
        memmove(&t->trail[0], &t->trail[1], sizeof(t->trail) - sizeof(t->trail[0]));
        t->points--;
    }
    t->trail[t->points].dist = p->dist;
    t->trail[t->points].brg = p->brg;
    t->points++;
    t->pointTime = posTime;
}

// furthest first, aircraft without position last
static int comparePlanes(const void *p1, const void *p2) {
    const struct plane *a = p1;
    const struct plane *b = p2;
    if (a->hasPos != b->hasPos) {
        return b->hasPos - a->hasPos;
    }
    if (a->hasPos && a->dist != b->dist) {
        return a->dist < b->dist ? 1 : -1;
    }
    return (a->addr > b->addr) - (a->addr < b->addr);
}

static void updateReach(struct aircraft *a, struct plane *p) {
    // Only positions transmitted by the aircraft itself say something about our reach,
    // TIS-B / ADS-R come from a ground station and MLAT is calculated from several receivers.
    if (a->position_valid.source != SOURCE_ADSB || a->seen_pos < R.covSince) {
        return;
    }
    // a single bad decode must not set the record
    if (a->pos_reliable_odd < 2 || a->pos_reliable_even < 2) {
        return;
    }
    float *cov = &R.cov[showDeg(p->brg)];
    *cov = fmaxf(*cov, p->dist);
    if (p->dist > R.recDist) {
        R.recDist = p->dist;
        R.recBrg = p->brg;
        snprintf(R.recName, sizeof(R.recName), "%s", p->name);
    }
}

static void collect(int64_t now) {
    if (Modes.userLocationValid && (Modes.fUserLat != R.covLat || Modes.fUserLon != R.covLon)) {
        resetCoverage();
        memset(tracks, 0, sizeof(tracks));
    }

    R.count = 0;
    R.withPos = 0;
    struct craftArray *ca = &Modes.aircraftActive;
    ca_lock_read(ca);
    for (int i = 0; i < ca->len && R.count < MAX_PLANES; i++) {
        struct aircraft *a = ca->list[i];
        if (!a || a->messages < 2 || now - a->seen > Modes.interactive_display_ttl) {
            continue;
        }
        struct plane *p = &R.planes[R.count++];
        memset(p, 0, sizeof(*p));
        p->addr = a->addr;
        p->track = getTrack(a->addr, now);
        p->color = C_PLANE + p->track->color;
        p->age = (now - a->seen) / 1000.0;

        if (trackDataValid(&a->callsign_valid)) {
            snprintf(p->name, sizeof(p->name), "%.8s", a->callsign);
            for (int k = (int) strlen(p->name) - 1; k >= 0 && p->name[k] == ' '; k--) {
                p->name[k] = 0;
            }
        }
        if (!p->name[0] || strspn(p->name, "@") == strlen(p->name)) {
            snprintf(p->name, sizeof(p->name), "%s%06x", (a->addr & MODES_NON_ICAO_ADDRESS) ? "~" : "", a->addr & 0xffffff);
        }

        double sum = 0;
        for (int k = 0; k < 8; k++) {
            sum += a->signalLevel[k];
        }
        p->rssi = 10 * log10(sum / 8 + 1.125e-5);

        p->ground = trackDataValid(&a->airground_valid) && a->airground == AG_GROUND;
        if (trackDataValid(&a->baro_alt_valid)) {
            p->hasAlt = 1;
            p->alt = a->baro_alt * 0.3048;
        } else if (trackDataValid(&a->geom_alt_valid)) {
            p->hasAlt = 1;
            p->alt = a->geom_alt * 0.3048;
        }
        if (trackDataValid(&a->gs_valid)) {
            p->hasSpeed = 1;
            p->speed = a->gs * 1852.0 / 3600;
        }
        if (trackDataValid(&a->track_valid)) {
            p->hasTrack = 1;
            p->heading = a->track;
        }
        if (trackDataValid(&a->geom_rate_valid) || trackDataValid(&a->baro_rate_valid)) {
            p->hasVert = 1;
            p->vert = (trackDataValid(&a->geom_rate_valid) ? a->geom_rate : a->baro_rate) * 0.3048 / 60;
        }
        if (trackDataValid(&a->squawk_valid)) {
            p->hasSquawk = 1;
            p->squawk = a->squawk;
        }
        if (Modes.userLocationValid && trackDataValid(&a->position_valid)) {
            p->hasPos = 1;
            R.withPos++;
            p->dist = greatcircle(Modes.fUserLat, Modes.fUserLon, a->lat, a->lon, 0);
            p->brg = bearing(Modes.fUserLat, Modes.fUserLon, a->lat, a->lon);
            updateReach(a, p);
            addTrail(p, a->seen_pos);
        }
    }
    ca_unlock_read(ca);

    qsort(R.planes, R.count, sizeof(struct plane), comparePlanes);
}

static int selectedIndex() {
    for (int i = 0; i < R.count; i++) {
        if (R.planes[i].addr == R.selected) {
            return i;
        }
    }
    return -1;
}

//
// ============================= Radar ==========================
//

static double viewRotation() {
    return R.antennaUp && antenna.set ? antennaTrue() : 0;
}

static double viewRange() { // metres at the outer ring
    return (double) RINGS * ringSteps[R.step] * unitSets[R.units].distM;
}

// direction on screen, clockwise from the top
static double screenAngle(double brg) {
    return wrap360(R.private ? R.privateTurn - brg : brg - viewRotation());
}

static void project(double brg, double dist, double *x, double *y) {
    double rad = toRad(screenAngle(brg));
    double r = dist / viewRange() * viewRad;
    *x = viewCx + sin(rad) * r;
    *y = viewCy - cos(rad) * r;
}

static void fitZoom() {
    if (!R.autoZoom) {
        return;
    }
    double need = R.recDist;
    for (int i = 0; i < R.count; i++) {
        if (R.planes[i].hasPos) {
            need = fmax(need, R.planes[i].dist);
        }
    }
    if (need == 0) {
        need = 100 * 1852.0; // nothing received yet
    }
    R.step = 0;
    while (R.step < RING_STEPS - 1 && viewRange() < need) {
        R.step++;
    }
}

static int sweepActive() {
    return !R.hideSweep && R.colors > 8 && Modes.userLocationValid;
}

// Degrees since the sweep passed a position
static double sweepLag(double dx, double dy) {
    return wrap360(R.sweep - atan2(dx, -dy) * 180 / M_PI);
}

// Background with the light of the sweep.
// Only decoration: the antenna doesn't turn, it receives from all directions at once.
static struct rgb sweepLight(double dx, double dy) {
    double glow = fmax(0, 1 - sweepLag(dx, dy) / SWEEP_TAIL);
    return mix(baseColor, sweepColor, 0.28 * round(glow * glow * SWEEP_LEVELS) / SWEEP_LEVELS);
}

// add a line to the stroke, overlapping parts don't get darker
static void strokeLine(double x0, double y0, double x1, double y1, double width) {
    double margin = width / 2 + 0.125;
    int left = imax(0, (int) floor((fmin(x0, x1) - margin) * 8));
    int right = imin(viewCols * 8 - 1, (int) ceil((fmax(x0, x1) + margin) * 8));
    int top = imax(0, (int) floor((fmin(y0, y1) - margin) * 4));
    int bottom = imin(viewRows * 8 - 1, (int) ceil((fmax(y0, y1) + margin) * 4));
    double dx = x1 - x0;
    double dy = y1 - y0;
    double len2 = fmax(dx * dx + dy * dy, 1e-9);
    for (int row = top; row <= bottom; row++) {
        double y = (row + 0.5) / 4 - y0;
        for (int col = left; col <= right; col++) {
            double x = (col + 0.5) / 8 - x0;
            double t = fmax(0, fmin(1, (x * dx + y * dy) / len2));
            double cover = (width / 2 - hypot(x - t * dx, y - t * dy)) * 8 + 0.5;
            if (cover > 0) {
                uint8_t *s = &stroke[row * viewCols * 8 + col];
                *s = imax(*s, (int) (255 * fmin(1, cover)));
            }
        }
    }
}

// put the stroke on the image
static void flushStroke(struct rgb color, double opacity) {
    int count = viewCols * viewRows * 64;
    for (int i = 0; i < count; i++) {
        if (stroke[i]) {
            struct point *p = &image[i];
            double a = stroke[i] / 255.0 * opacity;
            double all = a + p->alpha / 255.0 * (1 - a);
            p->color = mix(p->color, color, a / all);
            p->alpha = (uint8_t) lround(all * 255);
        }
    }
    memset(stroke, 0, count);
}

static void drawRings() {
    for (int k = 1; k <= RINGS; k++) {
        double radius = viewRad * k / RINGS;
        for (int i = 0; i < 120; i++) {
            double a = 2 * M_PI * i / 120;
            double b = 2 * M_PI * (i + 1) / 120;
            strokeLine(viewCx + sin(a) * radius, viewCy - cos(a) * radius,
                    viewCx + sin(b) * radius, viewCy - cos(b) * radius, 0.65);
        }
    }
    flushStroke(textColors[C_RING], 1);
}

// Block symbols and how much of each of the 8 x 8 points they cover.
// The inverse of each one is covered by swapping the colors.
static struct {
    const char *ch;
    float points[64];
    float sum, squares;
} blocks[] = {
    { .ch = "▘" }, { .ch = "▝" }, { .ch = "▀" }, { .ch = "▖" }, { .ch = "▌" }, { .ch = "▞" }, { .ch = "▛" }, { .ch = "▗" },
    { .ch = "▚" }, { .ch = "▐" }, { .ch = "▜" }, { .ch = "▄" }, { .ch = "▙" }, { .ch = "▟" }, { .ch = "█" },
    { .ch = "▁" }, { .ch = "▂" }, { .ch = "▃" }, { .ch = "▅" }, { .ch = "▆" }, { .ch = "▇" }, { .ch = "▔" },
    { .ch = "▏" }, { .ch = "▎" }, { .ch = "▍" }, { .ch = "▋" }, { .ch = "▊" }, { .ch = "▉" }, { .ch = "▕" } };
#define BLOCKS ((int) (sizeof(blocks) / sizeof(blocks[0])))

// Some terminals draw the blocks themselves and fill the whole character. Others, like Terminal on macOS,
// use the font: SF Mono and Menlo leave about 15% of the line height empty at the top.
static int fullBlocks() {
    static const char *names[] = { "ghostty", "kitty", "alacritty", "WezTerm", "wezterm", "iTerm", "foot", "vscode" };
    const char *term = getenv("TERM");
    const char *program = getenv("TERM_PROGRAM");
    for (int i = 0; i < (int) (sizeof(names) / sizeof(names[0])); i++) {
        if ((term && strstr(term, names[i])) || (program && strstr(program, names[i]))) {
            return 1;
        }
    }
    return 0;
}

// add a rectangle to a block, 0 to 1 from the upper left corner
static void blockRect(int k, double x0, double y0, double x1, double y1) {
    double top = fullBlocks() ? 0 : 0.15 * 8;
    double height = fullBlocks() ? 8 : 0.838 * 8;
    y0 = top + y0 * height;
    y1 = top + y1 * height;
    for (int i = 0; i < 64; i++) {
        int x = i % 8;
        int y = i / 8;
        double w = fmin(x + 1, x1 * 8) - fmax(x, x0 * 8);
        double h = fmin(y + 1, y1) - fmax(y, y0);
        if (w > 0 && h > 0) {
            blocks[k].points[i] += w * h;
        }
    }
}

static void initBlocks() {
    static const double eighths[] = { 1, 2, 3, 5, 6, 7 };
    for (int k = 0; k < 15; k++) {
        for (int q = 0; q < 4; q++) { // upper left, upper right, lower left, lower right
            if ((k + 1) >> q & 1) {
                blockRect(k, (q & 1) * 0.5, (q >> 1) * 0.5, (q & 1) * 0.5 + 0.5, (q >> 1) * 0.5 + 0.5);
            }
        }
    }
    for (int i = 0; i < 6; i++) {
        blockRect(15 + i, 0, 1 - eighths[i] / 8, 1, 1);
        blockRect(22 + i, 0, 0, eighths[i] / 8, 1);
    }
    blockRect(21, 0, 0, 1, 0.125);
    blockRect(28, 0.875, 0, 1, 1);
    for (int k = 0; k < BLOCKS; k++) {
        for (int i = 0; i < 64; i++) {
            blocks[k].sum += blocks[k].points[i];
            blocks[k].squares += blocks[k].points[i] * blocks[k].points[i];
        }
    }
}

// choose the symbol and colors with the smallest squared difference to the points
static void fitBlock(struct cell *c, const struct rgb *points) {
    float value[3][64];
    float all[3] = { 0 };
    float squares = 0;
    for (int i = 0; i < 64; i++) {
        value[0][i] = points[i].r;
        value[1][i] = points[i].g;
        value[2][i] = points[i].b;
        for (int j = 0; j < 3; j++) {
            all[j] += value[j][i];
            squares += value[j][i] * value[j][i];
        }
    }
    c->ch[0] = 0;
    c->bg = (struct rgb) { (uint8_t) (all[0] / 64), (uint8_t) (all[1] / 64), (uint8_t) (all[2] / 64) };
    float best = (squares - (all[0] * all[0] + all[1] * all[1] + all[2] * all[2]) / 64) * 0.98f;
    if (best < 100) {
        return; // one color
    }
    int bestBlock = -1;
    float bestFg[3] = { 0 }, bestBg[3] = { 0 };
    for (int k = 0; k < BLOCKS; k++) {
        const float *w = blocks[k].points;
        float sum = blocks[k].sum;
        float spread = blocks[k].squares - sum * sum / 64;
        float error = squares;
        float fg[3], bg[3];
        for (int j = 0; j < 3; j++) {
            float in = 0;
            for (int i = 0; i < 64; i++) {
                in += w[i] * value[j][i];
            }
            float slope = (in - sum * all[j] / 64) / spread;
            bg[j] = fminf(255, fmaxf(0, (all[j] - slope * sum) / 64));
            fg[j] = fminf(255, fmaxf(0, bg[j] + slope));
            slope = fg[j] - bg[j];
            error += 64 * bg[j] * bg[j] + blocks[k].squares * slope * slope
                + 2 * (bg[j] * slope * sum - bg[j] * all[j] - slope * in);
        }
        if (error < best) {
            best = error;
            bestBlock = k;
            memcpy(bestFg, fg, sizeof(fg));
            memcpy(bestBg, bg, sizeof(bg));
        }
    }
    if (bestBlock >= 0) {
        strcpy(c->ch, blocks[bestBlock].ch);
        c->fg = (struct rgb) { (uint8_t) bestFg[0], (uint8_t) bestFg[1], (uint8_t) bestFg[2] };
        c->bg = (struct rgb) { (uint8_t) bestBg[0], (uint8_t) bestBg[1], (uint8_t) bestBg[2] };
    }
}

// Without 24 bit color a mix of two colors can look like neither of them, use one that is there
static struct rgb nearestPoint(struct rgb color, const struct rgb *points) {
    struct rgb best = color;
    int bestDiff = INT_MAX;
    for (int i = 0; i < 64; i++) {
        int r = points[i].r - color.r, g = points[i].g - color.g, b = points[i].b - color.b;
        int diff = r * r + g * g + b * b;
        if (diff < bestDiff) {
            bestDiff = diff;
            best = points[i];
        }
    }
    return best;
}

// color of the 64 points of a character with the light of the sweep and the lines
static void fitCell(struct cell *c, int x, int row, struct rgb light, int moving) {
    int smooth = R.colors > 256;
    const struct point *from = &image[(row * viewCols * 8 + x) * 8];
    double dirX = sin(toRad(R.sweep));
    double dirY = -cos(toRad(R.sweep));
    struct rgb points[64];
    for (int i = 0; i < 64; i++) {
        const struct point *p = &from[i / 8 * viewCols * 8 + i % 8];
        double dx = x + (i % 8 + 0.5) / 8 - viewCx;
        double dy = row * 2 + (i / 8 + 0.5) / 4 - viewCy;
        int inside = dx * dx + dy * dy < viewRad * viewRad;
        struct rgb color = !inside ? baseColor : moving ? sweepLight(dx, dy) : light;
        color = mix(color, p->color, smooth ? p->alpha / 255.0 : p->alpha > 127);
        if (moving && inside && dx * dirX + dy * dirY > 0) {
            // the line in front of the light
            double cover = fmax(0, fmin(1, (0.175 - fabs(dx * dirY - dy * dirX)) * 8 + 0.5));
            color = mix(color, textColors[C_TEXT], 0.6 * (smooth ? cover : cover > 0.5));
        }
        points[i] = color;
    }
    fitBlock(c, points);
    if (!smooth) {
        c->fg = nearestPoint(c->fg, points);
        c->bg = nearestPoint(c->bg, points);
    }
}

static void imageToCells() {
    int midX = colOf(viewCx);
    int midY = rowOf(viewCy);
    double dirX = sin(toRad(R.sweep));
    double dirY = -cos(toRad(R.sweep));
    for (int row = 0; row < viewRows; row++) {
        for (int x = 0; x < viewCols; x++) {
            int at = (row + 1) * W + x;
            double dx = x + 0.5 - viewCx;
            double dy = row * 2 + 1 - viewCy;
            double dist = hypot(dx, dy);
            struct cell *c = &cells[at];
            struct fitted *f = &fitted[at];
            struct rgb light = baseColor;
            int moving = 0;
            if (sweepActive() && dist < viewRad + 1.5) {
                light = sweepLight(dx, dy);
                // the front of the sweep is within this character
                moving = dx * dirX + dy * dirY > -1.5 && fabs(dx * dirY - dy * dirX) < 1.5;
            }
            under[at] = dist < viewRad ? light : baseColor;

            if (moving) {
                fitCell(c, x, row, light, 1);
                f->valid = 0;
            } else if (!f->cover && fabs(dist - viewRad) > 1.5) {
                c->bg = under[at];
            } else {
                if (!f->valid || !sameColor(f->under, light)) {
                    fitCell(&f->cell, x, row, light, 0);
                    f->under = light;
                    f->valid = 1;
                }
                *c = f->cell;
            }

            // The cross stays upright when the radar is rotated, up is then the direction of the antenna.
            // A line that only touches the character does not interrupt it.
            if ((x == midX || row + 1 == midY) && dist < viewRad && f->cover < 64 * 255 / 5) {
                c->bg = under[at];
                strcpy(c->ch, x != midX ? (R.utf8 ? "─" : "-") : row + 1 != midY ? (R.utf8 ? "│" : "|") : (R.utf8 ? "┼" : "+"));
                c->fg = textColors[C_CROSS];
            }
        }
    }
}

static void drawCoverage() {
    // furthest distance per direction, directions without data stay open
    double reach[360 / COV_BIN] = { 0 };
    int n = 360 / COV_BIN;
    for (int i = 0; i < 360; i++) {
        reach[i / COV_BIN] = fmax(reach[i / COV_BIN], R.cov[i]);
    }
    for (int i = 0; i < n; i++) {
        double dist = fmin(reach[i], viewRange());
        double next = fmin(reach[(i + 1) % n], viewRange());
        if (dist == 0 || (dist >= viewRange() && (next >= viewRange() || next == 0))) {
            continue;
        }
        double x0, y0, x1, y1;
        double middle = (i + 0.5) * COV_BIN - 0.5;
        if (next > 0) {
            project(middle, dist, &x0, &y0);
            project(middle + COV_BIN, next, &x1, &y1);
        } else {
            project(middle - COV_BIN / 2.0, dist, &x0, &y0);
            project(middle + COV_BIN / 2.0, dist, &x1, &y1);
        }
        strokeLine(x0, y0, x1, y1, 0.35);
    }
    flushStroke(textColors[C_COVER], 0.8);
}

static void drawAntenna() {
    if (antenna.set) {
        double x, y;
        project(antennaTrue(), viewRange(), &x, &y);
        strokeLine(viewCx, viewCy, x, y, 0.4);
        flushStroke(textColors[C_ANTENNA], 0.9);
    }
}

static void drawTrails() {
    static const uint8_t bits[4][2] = { { 0x01, 0x08 }, { 0x02, 0x10 }, { 0x04, 0x20 }, { 0x40, 0x80 } };
    memset(dots, 0, W * H);
    for (int i = 0; i < R.withPos; i++) {
        struct plane *p = &R.planes[i];
        struct track *t = p->track;
        double x1, y1;
        project(p->brg, p->dist, &x1, &y1);
        int lastCell = -1;
        double length = 0;
        double fadeOut = viewRad * 0.45;
        for (int k = t->points - 1; k >= 0 && length < fadeOut; k--) {
            double x0, y0;
            project(t->trail[k].brg, t->trail[k].dist, &x0, &y0);
            double len = hypot(x1 - x0, y1 - y0);
            int steps = (int) ceil(len * 4) + 1;
            for (int s = 0; s < steps; s++) {
                double x = x1 + (x0 - x1) * s / steps;
                double y = y1 + (y0 - y1) * s / steps;
                double alpha = 1 - (length + len * s / steps) / fadeOut;
                if (alpha <= 0 || hypot(x - viewCx, y - viewCy) > viewRad) {
                    break;
                }
                int at = rowOf(y) * W + colOf(x);
                struct cell *c = &cells[at];
                if (at != lastCell) {
                    c->bg = under[at];
                    c->fg = mix(c->bg, textColors[p->color], alpha);
                    lastCell = at;
                }
                dots[at] |= bits[(int) (y * 2) & 3][(int) (x * 2) & 1];
                // U+2800 plus the dots
                c->ch[0] = (char) 0xe2;
                c->ch[1] = (char) (0xa0 | dots[at] >> 6);
                c->ch[2] = (char) (0x80 | (dots[at] & 0x3f));
                c->ch[3] = 0;
            }
            length += len;
            x1 = x0;
            y1 = y0;
        }
    }
}

// Text on the radar, without the lines below it
static void radarText(int x, int y, int color, int bold, const char *s) {
    if (y < 1 || y > viewRows) {
        return;
    }
    int end = imin(viewCols, x + textWidth(s));
    for (int i = imax(0, x); i < end; i++) {
        cells[y * W + i].bg = under[y * W + i];
    }
    text(x, y, viewCols, color, bold, s);
}

static void drawScale() {
    char buf[32];
    for (int k = 1; k <= RINGS; k++) {
        snprintf(buf, sizeof(buf), "%d%s%s", ringSteps[R.step] * k, k == RINGS ? " " : "", k == RINGS ? unitSets[R.units].dist : "");
        radarText(colOf(viewCx) + 2, rowOf(viewCy - viewRad * k / RINGS + 0.5), C_DIM, 0, buf);
    }
    static const char *names[] = { "N", "E", "S", "O" };
    double x, y;
    for (int i = 0; i < 4 && !R.private; i++) {
        project(i * 90, viewRange() * (1 - 0.5 / viewRad), &x, &y);
        radarText(colOf(x), rowOf(y), C_TEXT, 1, names[i]);
    }
    if (antenna.set) {
        project(antennaTrue(), viewRange() * 0.9, &x, &y);
        radarText(imin(colOf(x) + 1, viewCols - 3), rowOf(y), C_ANTENNA, 1, "ANT");
    }
}

static int labelFits(int x, int y, int len) {
    if (x < 0 || y < 1 || x + len > viewCols || y > viewRows) {
        return 0;
    }
    for (int i = 0; i < len; i++) {
        if (cells[y * W + x + i].text) {
            return 0;
        }
    }
    return 1;
}

// keep the cross from touching a label
static void clearLine(int x, int y) {
    struct cell *c = x < viewCols ? cellAt(x, y) : NULL;
    if (c && !strcmp(c->ch, "─")) {
        memset(c->ch, 0, sizeof(c->ch));
    }
}

// Position on screen, aircraft that are further away than the outer ring are shown on it
static int placePlane(struct plane *p, int *x, int *y) {
    int outside = p->dist > viewRange();
    double px, py;
    project(p->brg, outside ? viewRange() * (1 - 0.5 / viewRad) : p->dist, &px, &py);
    *x = colOf(px);
    *y = rowOf(py);
    return outside;
}

// values of an aircraft are rounded in the private view
static double roundPrivate(double value, double step) {
    return R.private ? fmax(1, round(value / step)) * step : value;
}
static double shownDist(double metres, const struct units *u) {
    return roundPrivate(metres / u->distM, 5);
}
static double shownAlt(double metres, const struct units *u) {
    return roundPrivate(metres / u->altM, u->altM == 1 ? 500 : 1000);
}
static double shownSpeed(double speed, const struct units *u) {
    return roundPrivate(speed / u->speedMs, 50);
}

static const char *planeName(struct plane *p) {
    static char buf[24];
    if (!R.private) {
        return p->name;
    }
    snprintf(buf, sizeof(buf), "Avión %d", (int) (p->track - tracks) + 1);
    return buf;
}

static void drawPlanes() {
    static const char *arrows[] = { "↑", "↗", "→", "↘", "↓", "↙", "←", "↖" };
    // symbols first, labels use the space that is left
    for (int i = 0; i < R.withPos; i++) {
        struct plane *p = &R.planes[i];
        int x, y;
        int outside = placePlane(p, &x, &y);
        const char *symbol = "●";
        if (outside || (p->hasTrack && !p->ground)) {
            // outside of the view: where it is, not where it flies to
            symbol = arrows[(int) lround(screenAngle(outside ? p->brg : p->heading) / 45) % 8];
        }
        radarText(x, y, p->color, 1, symbol);
        if (!outside) {
            invert(x, y, 1);
        }
    }
    // the selected aircraft gets its label first
    int sel = selectedIndex();
    for (int k = -1; k < R.withPos; k++) {
        int i = k < 0 ? sel : k;
        if (i < 0 || i >= R.withPos || (k >= 0 && i == sel)) {
            continue;
        }
        struct plane *p = &R.planes[i];
        int cx, cy;
        char label[32];
        if (placePlane(p, &cx, &cy)) {
            snprintf(label, sizeof(label), "%s %.0f %s", planeName(p), shownDist(p->dist, &unitSets[R.units]), unitSets[R.units].dist);
        } else {
            snprintf(label, sizeof(label), "%s", planeName(p));
        }
        int len = textWidth(label);
        int spots[][2] = { { cx + 2, cy }, { cx - len - 1, cy }, { cx - len / 2, cy - 1 }, { cx - len / 2, cy + 1 } };
        for (int s = 0; s < 4; s++) {
            if (labelFits(spots[s][0], spots[s][1], len)) {
                radarText(spots[s][0], spots[s][1], p->color, i == sel, label);
                clearLine(spots[s][0] - 1, spots[s][1]);
                clearLine(spots[s][0] + len, spots[s][1]);
                if (i == sel) {
                    invert(spots[s][0], spots[s][1], len);
                }
                break;
            }
        }
    }
}

static void drawRadar() {
    viewCx = viewCols / 2 + 0.5;
    viewCy = viewRows + (viewRows % 2 ? 0 : 1); // the middle of a character
    viewRad = fmin(fmin(viewCx, viewCols - viewCx), fmin(viewCy, viewRows * 2 - viewCy)) - 0.5;

    if (!Modes.userLocationValid) {
        const char *s = "Pulsa p y escribe tu posición";
        text((viewCols - textWidth(s)) / 2, 1 + viewRows / 2, viewCols, C_TEXT, 1, s);
        return;
    }
    fitZoom();

    // the lines rarely change
    uint64_t key = 14695981039346656037ULL;
    double parts[] = { viewCols, viewRows, viewRange(), viewRotation(), R.private, R.hideCoverage, antenna.set, antenna.set ? antennaTrue() : 0 };
    for (size_t i = 0; i < sizeof(parts); i++) {
        key = (key ^ ((uint8_t *) parts)[i]) * 1099511628211ULL;
    }
    for (size_t i = 0; i < sizeof(R.cov); i++) {
        key = (key ^ ((uint8_t *) R.cov)[i]) * 1099511628211ULL;
    }
    if (key != imageKey) {
        imageKey = key;
        memset(image, 0, sizeof(struct point) * viewCols * viewRows * 64);
        drawRings();
        if (!R.hideCoverage) {
            drawCoverage();
        }
        drawAntenna();
        for (int row = 0; row < viewRows; row++) {
            for (int x = 0; x < viewCols; x++) {
                struct fitted *f = &fitted[(row + 1) * W + x];
                f->valid = 0;
                f->cover = 0;
                for (int i = 0; i < 64; i++) {
                    f->cover += image[(row * 8 + i / 8) * viewCols * 8 + x * 8 + i % 8].alpha;
                }
            }
        }
    }
    imageToCells();
    drawTrails();
    drawScale();
    radarText(colOf(viewCx), rowOf(viewCy), C_TEXT, 1, "◉");
    drawPlanes();
}

//
// ============================= Side panel ==========================
//

static void drawConnection(int x, int y) {
    if (Modes.sdr_type != SDR_NONE) {
        textf(x, y, W, C_GOOD, 0, "Receptor local  %.0f msg/s", Modes.messageRate);
        return;
    }
    for (int i = 0; i < Modes.net_connectors_count; i++) {
        struct net_connector *con = &Modes.net_connectors[i];
        if (!con->connected) {
            if (R.private) {
                text(x, y, W, C_BAD, 1, "Sin conexión");
            } else {
                textf(x, y, W, C_BAD, 1, "Sin conexión: %s:%s", con->address, con->port);
            }
            return;
        }
    }
    textf(x, y, W, C_GOOD, 0, "Conectado  %.0f msg/s", Modes.messageRate);
}

static void drawReach(int x, int y) {
    const struct units *u = &unitSets[R.units];
    text(x, y, W, C_COVER, 1, "Alcance máximo");
    if (R.private) {
        int tens = (int) (R.recDist / u->distM / 10) * 10;
        if (tens > 0) {
            textf(x, y + 1, W, C_TEXT, 1, "Más de %d %s", tens, u->dist);
        }
        return;
    }
    if (R.recDist > 0) {
        textf(x, y + 1, W, C_TEXT, 1, "%.1f %s a %d°  %s", R.recDist / u->distM, u->dist, showDeg(R.recBrg), R.recName);
    } else {
        text(x, y + 1, W, C_DIM, 0, "Aún sin datos");
    }

    static const char *compass[] = { "Norte", "Este", "Sur", "Oeste" };
    static const char *relative[] = { "Frente", "Derecha", "Detrás", "Izquierda" };
    double base = antenna.set ? antennaTrue() : 0;
    double quadrant[4] = { 0 };
    for (int i = 0; i < 360; i++) {
        int q = (int) (wrap360(i - base + 45) / 90) % 4;
        quadrant[q] = fmax(quadrant[q], R.cov[i]);
    }
    for (int i = 0; i < 4; i++) {
        int cx = x + (i % 2) * 17;
        int cy = y + 2 + i / 2;
        text(cx, cy, W, C_DIM, 0, antenna.set ? relative[i] : compass[i]);
        if (quadrant[i] > 0) {
            textf(cx + 10, cy, W, C_TEXT, 0, "%5.0f", quadrant[i] / u->distM);
        } else {
            text(cx + 14, cy, W, C_DIM, 0, "-");
        }
    }
}

static void drawList(int x, int y, int rows) {
    const struct units *u = &unitSets[R.units];
    int wide = W - x >= 41;
    textf(x, y, W, C_DIM, 0, "%-10s%7s%7s%s%7s", "Vuelo", u->dist, u->alt, wide ? "    Vel" : "", "dB");
    y++;
    rows--;

    int sel = selectedIndex();
    int first = sel >= rows ? sel - rows + 1 : 0;
    for (int i = first; i < R.count && i - first < rows; i++) {
        struct plane *p = &R.planes[i];
        char dist[16] = "-", alt[16] = "-", speed[16] = "-";
        if (p->hasPos) {
            snprintf(dist, sizeof(dist), "%.*f", R.private ? 0 : 1, shownDist(p->dist, u));
        }
        if (p->ground) {
            snprintf(alt, sizeof(alt), "suelo");
        } else if (p->hasAlt) {
            snprintf(alt, sizeof(alt), "%.0f", shownAlt(p->alt, u));
        }
        if (p->hasSpeed) {
            snprintf(speed, sizeof(speed), "%.0f", shownSpeed(p->speed, u));
        }
        int row = y + i - first;
        if (i == sel) {
            fillRow(x - 1, row, W, selectColor);
        }
        text(x, row, W, p->color, 1, "●");
        int end = textf(x + 2, row, W, p->color, i == sel, "%s", planeName(p));
        end = imax(end, x + 10);
        end = textf(end, row, W, C_TEXT, 0, "%7s%7s", dist, alt);
        if (wide) {
            end = textf(end, row, W, C_TEXT, 0, "%7s", speed);
        }
        textf(end, row, W, C_TEXT, 0, "%7.1f", p->rssi);
    }
    if (R.count == 0) {
        text(x, y, W, C_DIM, 0, "Esperando aviones");
    }
}

static void drawDetail(int x, int y, struct plane *p) {
    const struct units *u = &unitSets[R.units];
    if (R.private) {
        // no direction, heading or climb rate
        text(x, y, W, p->color, 1, planeName(p));
        static const char *names[] = { "Distancia", "Altitud", "Velocidad", "Señal" };
        for (int i = 0; i < 4; i++) {
            text(x, y + 1 + i, W, C_DIM, 0, names[i]);
        }
        if (p->hasPos) {
            textf(x + 11, y + 1, W, C_TEXT, 0, "unos %.0f %s", shownDist(p->dist, u), u->dist);
        }
        if (p->ground) {
            text(x + 11, y + 2, W, C_TEXT, 0, "En tierra");
        } else if (p->hasAlt) {
            textf(x + 11, y + 2, W, C_TEXT, 0, "unos %.0f %s", shownAlt(p->alt, u), u->alt);
        }
        if (p->hasSpeed) {
            textf(x + 11, y + 3, W, C_TEXT, 0, "unos %.0f %s", shownSpeed(p->speed, u), u->speed);
        }
        textf(x + 11, y + 4, W, C_TEXT, 0, "%.1f dBFS", p->rssi);
        return;
    }
    const struct units *o = &unitSets[R.units == 1 ? 0 : 1]; // conversion shown next to it
    int v = x + 11;

    int end = textf(x, y, W, p->color, 1, "%s", p->name);
    end = textf(end + 1, y, W, C_DIM, 0, "%06x", p->addr & 0xffffff);
    if (p->hasSquawk) {
        textf(end + 1, y, W, C_DIM, 0, "squawk %04x", p->squawk);
    }

    static const char *labels[] = { "Distancia", "Dirección", "Altitud", "Velocidad", "Vertical", "Rumbo", "Señal" };
    for (int i = 0; i < 7; i++) {
        text(x, y + 1 + i, W, C_DIM, 0, labels[i]);
    }
    y++;
    if (p->hasPos) {
        textf(v, y, W, C_TEXT, 0, "%.1f %s (%.1f %s)", p->dist / u->distM, u->dist, p->dist / o->distM, o->dist);
        end = textf(v, y + 1, W, C_TEXT, 0, "%d°", showDeg(p->brg));
        if (antenna.set) {
            double rel = wrap360(p->brg - antennaTrue());
            textf(end + 1, y + 1, W, C_ANTENNA, 0, "(%.0f° %s de ANT)", rel > 180 ? 360 - rel : rel, rel > 180 ? "izq." : "dcha.");
        }
    }
    if (p->ground) {
        text(v, y + 2, W, C_TEXT, 0, "En tierra");
    } else if (p->hasAlt) {
        textf(v, y + 2, W, C_TEXT, 0, "%.0f %s (%.0f %s)", p->alt / u->altM, u->alt, p->alt / o->altM, o->alt);
    }
    if (p->hasSpeed) {
        textf(v, y + 3, W, C_TEXT, 0, "%.0f %s (%.0f %s)", p->speed / u->speedMs, u->speed, p->speed / o->speedMs, o->speed);
    }
    if (p->hasVert) {
        textf(v, y + 4, W, C_TEXT, 0, "%+.*f %s (%+.*f %s)",
                R.units == 1 ? 1 : 0, p->vert / u->vertMs, u->vert, R.units == 1 ? 0 : 1, p->vert / o->vertMs, o->vert);
    }
    if (p->hasTrack) {
        textf(v, y + 5, W, C_TEXT, 0, "%d°", showDeg(p->heading));
    }
    textf(v, y + 6, W, C_TEXT, 0, "%.1f dBFS, hace %.0f s", p->rssi, p->age);
}

static void drawPanel(int x) {
    int bottom = H - 1; // footer
    drawConnection(x, 1);
    textf(x, 2, W, C_DIM, 0, "%d aviones, %d con posición", R.count, R.withPos);
    drawReach(x, 4);
    int listTop = 9;
    int sel = selectedIndex();
    if (sel >= 0 && bottom - listTop >= 12) {
        drawDetail(x, bottom - 8, &R.planes[sel]);
        bottom -= 9;
    }
    if (bottom - listTop >= 2) {
        drawList(x, listTop, bottom - listTop);
    }
}

//
// ============================= Header and footer ==========================
//

static void drawHeader() {
    int x = 1;
    fillRow(0, 0, W, barColor);
    if (R.private) {
        x = text(x, 0, W, C_TEXT, 1, "Vista privada");
        text(x + 3, 0, W, C_DIM, 0, "sin ubicación ni vuelos, valores redondeados, dibujo girado");
        return;
    }
    if (Modes.userLocationValid) {
        x = textf(x, 0, W, C_TEXT, 1, "%.4f, %.4f", Modes.fUserLat, Modes.fUserLon);
    } else {
        x = text(x, 0, W, C_BAD, 1, "Sin posición");
    }
    if (antenna.set) {
        x = textf(x + 3, 0, W, C_ANTENNA, 1, "Antena %d°", showDeg(antenna.deg));
        if (antenna.isTrue) {
            x = text(x + 1, 0, W, C_DIM, 0, "real");
        } else if (Modes.userLocationValid) {
            x = textf(x + 1, 0, W, C_DIM, 0, "brújula = %d° real", showDeg(antennaTrue()));
        }
    } else {
        x = text(x + 3, 0, W, C_DIM, 0, "Antena sin orientar");
    }
    x = text(x + 3, 0, W, C_DIM, 0, R.antennaUp && antenna.set ? "Antena arriba" : "Norte arriba");
    int outside = 0;
    for (int i = 0; i < R.withPos; i++) {
        outside += R.planes[i].dist > viewRange();
    }
    if (outside) {
        textf(x + 3, 0, W, C_ANTENNA, 1, "%d fuera del zoom, a: ver todo", outside);
    }
}

static void drawFooter(int64_t now) {
    int y = H - 1;
    fillRow(0, y, W, barColor);
    static const char *prompts[] = { "",
        "Posición (latitud, longitud): ",
        "Grados de la brújula (R = norte real): ",
        "¿Borrar el alcance medido? s/n " };
    if (R.prompt) {
        int x = text(0, y, W, C_ANTENNA, 1, prompts[R.prompt]);
        for (const char *c = R.input; *c && R.private; c++) {
            x = text(x, y, W, C_TEXT, 1, "*");
        }
        x = R.private ? x : text(x, y, W, C_TEXT, 1, R.input);
        text(x, y, W, C_TEXT, 0, "_");
        if (now < R.noticeUntil && x + 4 < W) {
            text(x + 3, y, W, C_BAD, 0, R.notice);
        }
    } else if (now < R.noticeUntil && !R.private) { // can contain addresses
        text(0, y, W, C_TEXT, 0, R.notice);
    } else {
        const char *keys = "p posición  b brújula  ←→ girar  o orientar  u unidades  +- zoom  a auto  c alcance  s barrido  r borrar  x ocultar  q salir";
        text(0, y, W, C_DIM, 0, textWidth(keys) <= W ? keys
                : "x ocultar p posic. b brúj. o ori. u unid. +- zoom a auto c alc. s barr. q salir");
    }
}

//
// ============================= Keyboard ==========================
//

// "40.4168, -3.7038", "40,4168 -3,7038" and "40.4168° N, 3.7038° W" are accepted
static int parsePosition(const char *in, double *lat, double *lon) {
    char buf[sizeof(R.input)];
    int n = 0;
    int decimalComma = !strchr(in, '.');
    int commas = 0;
    for (const char *s = in; *s; s++) {
        commas += *s == ',';
    }
    if (commas < 2) {
        decimalComma = 0; // "40, -3"
    }
    for (const char *s = in; *s && n < (int) sizeof(buf) - 1; s++) {
        char c = *s;
        if ((unsigned char) c >= 0x80) {
            c = ' '; // degree sign
        } else if (c == ',') {
            c = (decimalComma && isdigit((unsigned char) s[1])) ? '.' : ' ';
        } else if (c == ';') {
            c = ' ';
        }
        buf[n++] = c;
    }
    buf[n] = 0;

    double value[2];
    char *p = buf;
    for (int i = 0; i < 2; i++) {
        char *end;
        value[i] = strtod(p, &end);
        if (end == p || !isfinite(value[i])) {
            return -1;
        }
        p = end + strspn(end, " ");
        if (*p && strchr(i ? "wWoOeE" : "nNsS", *p)) {
            if (strchr("sSwWoO", *p)) {
                value[i] = -fabs(value[i]);
            }
            p++;
        }
        p += strspn(p, " ");
    }
    if (*p || fabs(value[0]) > 90 || fabs(value[1]) > 180 || (value[0] == 0 && value[1] == 0)) {
        return -1;
    }
    *lat = value[0];
    *lon = value[1];
    return 0;
}

static void openPrompt(int prompt) {
    R.prompt = prompt;
    R.input[0] = 0;
    R.noticeUntil = 0;
}

static void submitPrompt() {
    if (R.prompt == P_POSITION) {
        double lat, lon;
        if (parsePosition(R.input, &lat, &lon)) {
            notice("Ejemplo: 40.4168, -3.7038");
            return;
        }
        setUserLocation(lat, lon);
        notice("Posición fijada, el alcance empieza de cero");
    } else if (R.prompt == P_ANTENNA) {
        if (radarSetAntenna(R.input)) {
            notice("Usa un número de 0 a 360");
            return;
        }
        notice("Antena a %d°. Si la has movido, pulsa r para medir de cero", showDeg(antenna.deg));
    }
    R.prompt = P_NONE;
}

static void promptKey(int key) {
    size_t len = strlen(R.input);
    if (key == 27) {
        R.prompt = P_NONE;
    } else if (R.prompt == P_RESET) {
        if (key == 's' || key == 'S' || key == 'y') {
            resetCoverage();
            notice("Alcance a cero");
        }
        R.prompt = P_NONE;
    } else if (key == '\n' || key == '\r' || key == KEY_ENTER) {
        submitPrompt();
    } else if (key == KEY_BACKSPACE || key == 127 || key == 8) {
        // remove a whole UTF-8 character
        while (len > 0 && ((unsigned char) R.input[--len] & 0xc0) == 0x80) {}
        R.input[len] = 0;
    } else if (key >= 32 && key < 256 && len < sizeof(R.input) - 1) {
        R.input[len] = (char) key;
        R.input[len + 1] = 0;
    }
}

static void moveSelection(int delta) {
    if (R.count == 0) {
        return;
    }
    int i = selectedIndex();
    i = i < 0 ? (delta > 0 ? 0 : R.count - 1) : i + delta;
    R.selected = R.planes[imax(0, imin(R.count - 1, i))].addr;
}

static void turnAntenna(int delta) {
    if (!antenna.set) {
        openPrompt(P_ANTENNA);
        return;
    }
    antenna.deg = wrap360(antenna.deg + delta);
}

static void togglePrivate() {
    if (R.privateTurn == 0) {
        R.privateTurn = 1 + random() % 359; // the same for the whole session
    }
    R.private = !R.private;
    if (R.private) {
        // window title: Terminal can show the folder and user there
        static const char title[] = "\033]7;\007\033]0;Radar\007";
        writeAll(title, sizeof(title) - 1);
    }
}

static void handleKey(int key) {
    if (R.prompt) {
        promptKey(key);
        return;
    }
    R.noticeUntil = 0;
    switch (key) {
        case KEY_UP: moveSelection(-1); break;
        case KEY_DOWN: moveSelection(1); break;
        case KEY_LEFT: turnAntenna(-1); break;
        case KEY_RIGHT: turnAntenna(1); break;
        case 27: R.selected = BADDR; break;
        case '+':
        case '=':
            R.autoZoom = 0;
            R.step = imax(0, R.step - 1);
            break;
        case '-':
            R.autoZoom = 0;
            R.step = imin(RING_STEPS - 1, R.step + 1);
            break;
        case 'a': R.autoZoom = 1; break;
        case 'u':
            R.units = (R.units + 1) % UNIT_SETS;
            notice("Unidades: %s", unitSets[R.units].name);
            break;
        case 'o':
            if (antenna.set) {
                R.antennaUp = !R.antennaUp;
            } else {
                openPrompt(P_ANTENNA);
            }
            break;
        case 'c': R.hideCoverage = !R.hideCoverage; break;
        case 's': R.hideSweep = !R.hideSweep; break;
        case 'x': togglePrivate(); break;
        case 'p': openPrompt(P_POSITION); break;
        case 'b': openPrompt(P_ANTENNA); break;
        case 'r': openPrompt(P_RESET); break;
        case 'q': setExit(1); break;
    }
}

//
// ============================= Log capture ==========================
//
// Messages on stderr would be printed over the screen. Show the last one in the
// footer instead and print them all once the screen is closed.
//

static struct {
    int savedFd;
    int readFd;
    char tail[4096];
    size_t len;
} logs = { .savedFd = -1, .readFd = -1 };

static void captureLogs() {
    int fds[2];
    if (!isatty(STDERR_FILENO) || pipe(fds)) {
        return;
    }
    // never block: a full pipe drops messages instead of stopping the program
    fcntl(fds[0], F_SETFL, O_NONBLOCK);
    fcntl(fds[1], F_SETFL, O_NONBLOCK);
    logs.savedFd = dup(STDERR_FILENO);
    if (logs.savedFd < 0) {
        close(fds[0]);
        close(fds[1]);
        return;
    }
    dup2(fds[1], STDERR_FILENO);
    close(fds[1]);
    logs.readFd = fds[0];
}

static void readLogs() {
    if (logs.readFd < 0) {
        return;
    }
    char buf[1024];
    ssize_t n;
    while ((n = read(logs.readFd, buf, sizeof(buf))) > 0) {
        if (logs.len + n > sizeof(logs.tail)) {
            size_t drop = logs.len + n - sizeof(logs.tail);
            memmove(logs.tail, logs.tail + drop, logs.len - drop);
            logs.len -= drop;
        }
        memcpy(logs.tail + logs.len, buf, n);
        logs.len += n;

        // last complete line
        size_t end = logs.len;
        while (end > 0 && logs.tail[end - 1] == '\n') {
            end--;
        }
        size_t start = end;
        while (start > 0 && logs.tail[start - 1] != '\n') {
            start--;
        }
        if (end > start && !R.prompt) {
            char msg[sizeof(R.notice)];
            size_t k = 0;
            for (size_t i = start; i < end && k < sizeof(msg) - 1; i++) {
                msg[k++] = isprint((unsigned char) logs.tail[i]) ? logs.tail[i] : ' ';
            }
            msg[k] = 0;
            notice("%s", msg);
        }
    }
}

static void releaseLogs() {
    if (logs.savedFd < 0) {
        return;
    }
    readLogs();
    dup2(logs.savedFd, STDERR_FILENO);
    close(logs.savedFd);
    close(logs.readFd);
    logs.savedFd = logs.readFd = -1;
    clearerr(stderr);
    fwrite(logs.tail, 1, logs.len, stderr);
}

//
// ============================= Interface ==========================
//

static void initColors() {
    start_color();
    const char *env = getenv("COLORTERM");
    if (env && (!strcasecmp(env, "truecolor") || !strcasecmp(env, "24bit"))) {
        R.colors = 1 << 24;
    } else {
        R.colors = COLORS >= 256 ? 256 : 8;
    }
}

void radarInit(void) {
    // blocks and arrows need a UTF-8 locale, only change the character type:
    // number formatting has to stay as it is for the json output
    static const char *locales[] = { "", "C.UTF-8", "en_US.UTF-8" };
    for (int i = 0; i < 3 && !R.utf8; i++) {
        R.utf8 = setlocale(LC_CTYPE, locales[i]) && !strcmp(nl_langinfo(CODESET), "UTF-8");
    }

    R.units = Modes.metric ? 1 : 0;
    R.autoZoom = 1;
    R.selected = BADDR;
    resetCoverage();
    if (!Modes.userLocationValid) {
        R.prompt = P_POSITION;
    }

    initscr();
    cbreak();
    noecho();
    nonl();
    keypad(stdscr, TRUE);
    nodelay(stdscr, TRUE);
    define_key("\033[0n", KEY_SHOWN);
    set_escdelay(50);
    curs_set(0);
    initColors();
    initBlocks();
    refresh();
    R.active = 1;
    atexit(radarCleanup); // restore the terminal on every way out
    captureLogs();
    writeAll("\033[5n", 4);
    framesAhead = 1;
    lastSent = mstime();
}

void radarCleanup(void) {
    if (!R.active) {
        return;
    }
    R.active = 0;
    // answers that arrive later would show up in the shell
    for (int i = 0; i < 300 && lastShown && framesAhead > 0; i++) {
        int key = getch();
        framesAhead -= key == KEY_SHOWN;
        if (key == ERR) {
            msleep(10);
        }
    }
    flushinp();
    endwin();
    releaseLogs();
    sfree(cells);
    sfree(shown);
    sfree(image);
    sfree(stroke);
    sfree(under);
    sfree(dots);
    sfree(fitted);
}

// readsb ignores SIGWINCH, so ask for the size
static void checkSize() {
    struct winsize ws;
    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_row > 0 && ws.ws_col > 0
            && (ws.ws_row != LINES || ws.ws_col != COLS)) {
        resizeterm(ws.ws_row, ws.ws_col);
        clear();
        refresh();
    }
    if (W != COLS || H != LINES || !cells) {
        W = COLS;
        H = LINES;
        sfree(cells);
        sfree(shown);
        sfree(image);
        sfree(stroke);
        sfree(under);
        sfree(dots);
        sfree(fitted);
        imageKey = 0;
        cells = cmCalloc(sizeof(struct cell) * W * H);
        shown = cmCalloc(sizeof(struct cell) * W * H); // nothing shown yet, draws everything
        image = cmCalloc(sizeof(struct point) * W * H * 64);
        stroke = cmCalloc(W * H * 64);
        under = cmCalloc(sizeof(struct rgb) * W * H);
        dots = cmCalloc(W * H);
        fitted = cmCalloc(sizeof(struct fitted) * W * H);
    }
}

static int64_t nextFrame;
static int firstAnswer = 1; // still waiting for it
static int redraw; // a key was pressed while the terminal was busy

// Wait for the terminal instead of filling the buffers of the connection.
// Not all terminals answer, and an answer can get lost: go on after a while.
static int terminalBusy(int64_t now) {
    // the first question was sent by radarInit(), wait for its answer before drawing
    if (lastShown ? framesAhead < FRAMES_AHEAD : !firstAnswer) {
        return 0;
    }
    if (now < lastSent || now - lastSent > (lastShown ? 10 * SECONDS : 1 * SECONDS)) {
        framesAhead = 0;
        firstAnswer = 0;
        return 0;
    }
    return 1;
}

void radarShow(void) {
    if (!R.active) {
        return;
    }

    int key;
    int pressed = 0;
    while ((key = getch()) != ERR) {
        if (key == KEY_SHOWN) {
            framesAhead = imax(0, framesAhead - 1);
            lastShown = mstime();
            continue;
        }
        pressed = 1;
        handleKey(key);
    }

    int64_t now = mstime();
    if (nextFrame - now > REFRESH_MS * 5) {
        nextFrame = now; // the clock was set back
    }
    if (terminalBusy(now) || (!pressed && now < nextFrame)) {
        redraw |= pressed;
        return;
    }
    pressed |= redraw;
    redraw = 0;
    R.sweep = now % SWEEP_MS * 360.0 / SWEEP_MS;

    checkSize();
    memset(cells, 0, sizeof(struct cell) * W * H);
    for (int i = 0; i < W * H; i++) {
        cells[i].bg = baseColor;
    }

    static int64_t nextData;
    if (pressed || now >= nextData || nextData - now > REFRESH_MS) {
        nextData = now + REFRESH_MS;
        readLogs();
        collect(now);
    }

    if (W < 40 || H < 12) {
        text(0, 0, W, C_BAD, 1, "Agranda la ventana");
    } else {
        // the radar is round, give the rest of the width to the panel
        int panel = W >= PANEL_MIN + 32 ? imax(PANEL_MIN, imin(PANEL_MAX, W - 2 * (H - 2) - 2)) : 0;
        viewCols = W - (panel ? panel + 1 : 0);
        viewRows = H - 2;
        drawRadar();
        if (panel) {
            drawPanel(W - panel);
        }
        drawHeader();
        drawFooter(now);
    }

    flushCells();

    // writing blocks if the terminal or the network can't keep up, leave time for the rest
    int64_t took = mstime() - now;
    nextFrame = now + (sweepActive() ? imax(FRAME_MS, took * 5 / 4) : REFRESH_MS);
}

// milliseconds until there is something to draw
int radarWait(void) {
    if (lastShown ? framesAhead >= FRAMES_AHEAD : firstAnswer) {
        return 5; // the answer comes from the keyboard input
    }
    return (int) imax(1, imin(50, nextFrame - mstime()));
}

#endif
