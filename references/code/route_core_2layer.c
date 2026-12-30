/* route_core.c: the fast part of tools/grid_route.py, the Amidoodle board's scripted 45-degree router.

   Search and clearance fields in C, loaded through ctypes by KiCad's Python (which has no numpy). grid_route.py
   compiles this file with the system cc into ~/.cache/amidoodle on first use; the search is the A* of ralice
   tools/boards/dropin_scripted.py (8 directions, bend and via costs, exact clearances), with these changes:

   - Clearance by distance fields.  Each routing layer has, per grid point, the distance (um) to the nearest copper
     (d1) and its net (n1), and the distance to the nearest copper of any other net (d2).  A net n sees
     n1 == n ? d2 : d1, so its own copper never blocks it.  Distances are exact (segment and polygon geometry), less
     the obstacle's clearance in excess of the base clearance (Clock copper, 0.5 mm test pads, the board edge).  Two
     fields: FIXED (pads, fan-out, pours, edge) and ROUTED (what this router adds; rebuilt by region on rip-up).
   - 45-degree discipline in the search: every turn is 45 degrees, and the run after a turn is at least kmin grid
     steps (0.5 mm), so a path can have no jog, no kink, no acute or 90-degree bend (a 90 is two 45s with a run of at
     least 0.5 mm between).  At a source, a goal or a via the direction is free (those nodes are not turns).
   - Rip-up mode: ROUTED copper of other nets is passable at a cost per mm; the caller rips what the path crosses.
   - History cost per grid point (negotiated congestion), added on entering a point.
*/
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define FAR 65535u
#define NONET 65535u
#define NL_MAX 8

typedef struct { uint16_t d1, n1, d2; } Cell;

typedef struct {
    int nx, ny, nl;
    double step;                 /* mm per grid step */
    Cell *field[4];              /* [FIXED, ROUTED, FIXED raw, ROUTED raw][(l * ny + j) * nx + i]; the raw fields hold
                                    plain distances, without the obstacle's clearance excess (see cellcost) */
    uint8_t *novia;              /* [j * nx + i]: no via here (drills, SMD pads) */
    uint16_t *hist;              /* [(l * ny + j) * nx + i]: history cost, um */
    float *ripc;                 /* [net]: rip cost per grid point through that net's routed copper (0: base) */
    /* search buffers, sized to the largest window seen */
    size_t cap;
    float *g;
    uint32_t *stamp;
    int32_t *parent;
    uint8_t *mitre;              /* per state: 0, or the chamfer length + 1 of the mitred 90 that reached it */
    uint32_t cur;
    size_t gcap;
    uint32_t *goal;              /* per window cell and layer: == cur if a goal */
    uint8_t *ghead;              /* 0, or 1 + the direction in which a fixed track ends at this goal */
    uint32_t gcur;
    /* heap */
    size_t hcap, hn;
    struct HE { float f, g; uint32_t seq, s; } *heap;
} Grid;

Grid *g_new(int nx, int ny, int nl, double step) {
    Grid *g = calloc(1, sizeof(Grid));
    size_t n = (size_t)nx * ny;
    g->nx = nx; g->ny = ny; g->nl = nl; g->step = step;
    for (int w = 0; w < 4; w++) {
        g->field[w] = malloc(sizeof(Cell) * n * nl);
        for (size_t k = 0; k < n * nl; k++) { g->field[w][k].d1 = FAR; g->field[w][k].n1 = NONET; g->field[w][k].d2 = FAR; }
    }
    g->novia = calloc(n, 1);
    g->hist = calloc(n * nl, sizeof(uint16_t));
    g->ripc = calloc(65536, sizeof(float));
    return g;
}

void g_free(Grid *g) {
    free(g->field[0]); free(g->field[1]); free(g->field[2]); free(g->field[3]); free(g->novia); free(g->hist); free(g->ripc);
    free(g->g); free(g->stamp); free(g->parent); free(g->mitre); free(g->goal); free(g->ghead); free(g->heap); free(g);
}

static inline void upd(Cell *c, unsigned d, unsigned n) {
    if (c->n1 == n) { if (d < c->d1) c->d1 = (uint16_t)d; }
    else if (d < c->d1) { c->d2 = c->d1; c->n1 = (uint16_t)n; c->d1 = (uint16_t)d; }
    else if (d < c->d2) c->d2 = (uint16_t)d;
}

static inline double segdist(double px, double py, double ax, double ay, double bx, double by) {
    double dx = bx - ax, dy = by - ay, L = dx * dx + dy * dy, t = 0;
    if (L > 0) { t = ((px - ax) * dx + (py - ay) * dy) / L; if (t < 0) t = 0; else if (t > 1) t = 1; }
    double ex = px - ax - t * dx, ey = py - ay - t * dy;
    return sqrt(ex * ex + ey * ey);
}

static inline unsigned to_um(double d) {      /* floor: a distance is never overstated (0.1 nm of float noise) */
    if (d <= 0) return 0;
    double u = floor(d * 1000.0 + 1e-4);
    return u >= 65534 ? 65534u : (unsigned)u;
}

static void box(Grid *g, double x0, double y0, double x1, double y1, int *i0, int *j0, int *i1, int *j1) {
    *i0 = (int)floor(x0 / g->step); *j0 = (int)floor(y0 / g->step);
    *i1 = (int)ceil(x1 / g->step); *j1 = (int)ceil(y1 / g->step);
    if (*i0 < 0) *i0 = 0;
    if (*j0 < 0) *j0 = 0;
    if (*i1 > g->nx - 1) *i1 = g->nx - 1;
    if (*j1 > g->ny - 1) *j1 = g->ny - 1;
}

/* capsule a-b of radius r on the layers in lmask, as obstacle of net, its clearance excess `extra` (mm) */
void g_add_capsule(Grid *g, int which, int lmask, double ax, double ay, double bx, double by, double r,
                   double extra, int net, double reach) {
    int i0, j0, i1, j1;
    double R = r + extra + reach;
    box(g, fmin(ax, bx) - R, fmin(ay, by) - R, fmax(ax, bx) + R, fmax(ay, by) + R, &i0, &j0, &i1, &j1);
    for (int j = j0; j <= j1; j++)
        for (int i = i0; i <= i1; i++) {
            double raw = segdist(i * g->step, j * g->step, ax, ay, bx, by) - r, d = raw - extra;
            if (raw > reach && d > reach) continue;
            unsigned du = to_um(d), dr = to_um(raw);
            for (int l = 0; l < g->nl; l++)
                if (lmask >> l & 1) {
                    size_t k = ((size_t)l * g->ny + j) * g->nx + i;
                    if (d <= reach) upd(&g->field[which][k], du, (unsigned)net);
                    if (raw <= reach) upd(&g->field[which + 2][k], dr, (unsigned)net);
                }
        }
}

/* signed-ish distance to a polygon: 0 inside, else distance to the nearest edge */
static double polydist(double px, double py, const double *xy, int n) {
    int inside = 0;
    double best = 1e9;
    for (int k = 0, m = n - 1; k < n; m = k++) {
        double ax = xy[2 * m], ay = xy[2 * m + 1], bx = xy[2 * k], by = xy[2 * k + 1];
        if ((by > py) != (ay > py) && px < (ax - bx) * (py - by) / (ay - by) + bx) inside = !inside;
        double d = segdist(px, py, ax, ay, bx, by);
        if (d < best) best = d;
    }
    return inside ? 0.0 : best;
}

void g_add_polygon(Grid *g, int which, int lmask, const double *xy, int n, double extra, int net, double reach) {
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (int k = 0; k < n; k++) {
        x0 = fmin(x0, xy[2 * k]); x1 = fmax(x1, xy[2 * k]);
        y0 = fmin(y0, xy[2 * k + 1]); y1 = fmax(y1, xy[2 * k + 1]);
    }
    int i0, j0, i1, j1;
    double R = extra + reach;
    box(g, x0 - R, y0 - R, x1 + R, y1 + R, &i0, &j0, &i1, &j1);
    for (int j = j0; j <= j1; j++)
        for (int i = i0; i <= i1; i++) {
            double raw = polydist(i * g->step, j * g->step, xy, n), d = raw - extra;
            if (raw > reach && d > reach) continue;
            unsigned du = to_um(d), dr = to_um(raw);
            for (int l = 0; l < g->nl; l++)
                if (lmask >> l & 1) {
                    size_t k = ((size_t)l * g->ny + j) * g->nx + i;
                    if (d <= reach) upd(&g->field[which][k], du, (unsigned)net);
                    if (raw <= reach) upd(&g->field[which + 2][k], dr, (unsigned)net);
                }
        }
}

/* the board edge: a rounded rectangle; copper inside keeps `extra` beyond the base clearance */
void g_add_edge(Grid *g, double x0, double y0, double x1, double y1, double rc, double extra, int net, double reach) {
    double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, hx = (x1 - x0) / 2 - rc, hy = (y1 - y0) / 2 - rc;
    for (int j = 0; j < g->ny; j++)
        for (int i = 0; i < g->nx; i++) {
            double qx = fabs(i * g->step - cx) - hx, qy = fabs(j * g->step - cy) - hy;
            double ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
            double sd = sqrt(ox * ox + oy * oy) + fmin(fmax(qx, qy), 0) - rc;   /* < 0 inside */
            double raw = -sd, d = raw - extra;
            if (raw > reach && d > reach) continue;
            unsigned du = to_um(d), dr = to_um(raw);
            for (int l = 0; l < g->nl; l++) {
                size_t k = ((size_t)l * g->ny + j) * g->nx + i;
                if (d <= reach) upd(&g->field[0][k], du, (unsigned)net);
                if (raw <= reach) upd(&g->field[2][k], dr, (unsigned)net);
            }
        }
}

void g_clear(Grid *g, int which, int i0, int j0, int i1, int j1) {
    if (i0 < 0) i0 = 0;
    if (j0 < 0) j0 = 0;
    if (i1 > g->nx - 1) i1 = g->nx - 1;
    if (j1 > g->ny - 1) j1 = g->ny - 1;
    for (int l = 0; l < g->nl; l++)
        for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++) {
                for (int w = which; w < 4; w += 2) {
                    Cell *c = &g->field[w][((size_t)l * g->ny + j) * g->nx + i];
                    c->d1 = FAR; c->n1 = NONET; c->d2 = FAR;
                }
            }
}

/* no via centre within r of a capsule / polygon */
void g_novia_capsule(Grid *g, double ax, double ay, double bx, double by, double r) {
    int i0, j0, i1, j1;
    box(g, fmin(ax, bx) - r, fmin(ay, by) - r, fmax(ax, bx) + r, fmax(ay, by) + r, &i0, &j0, &i1, &j1);
    for (int j = j0; j <= j1; j++)
        for (int i = i0; i <= i1; i++)
            if (segdist(i * g->step, j * g->step, ax, ay, bx, by) < r) g->novia[(size_t)j * g->nx + i] = 1;
}

void g_novia_polygon(Grid *g, const double *xy, int n, double r) {
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (int k = 0; k < n; k++) {
        x0 = fmin(x0, xy[2 * k]); x1 = fmax(x1, xy[2 * k]);
        y0 = fmin(y0, xy[2 * k + 1]); y1 = fmax(y1, xy[2 * k + 1]);
    }
    int i0, j0, i1, j1;
    box(g, x0 - r, y0 - r, x1 + r, y1 + r, &i0, &j0, &i1, &j1);
    for (int j = j0; j <= j1; j++)
        for (int i = i0; i <= i1; i++)
            if (polydist(i * g->step, j * g->step, xy, n) < r) g->novia[(size_t)j * g->nx + i] = 1;
}

/* grid points inside a polygon (distance <= inflate) on layer l, within the window; returns the count */
int g_cells_polygon(Grid *g, int l, const double *xy, int n, double inflate, int *out, int maxn) {
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (int k = 0; k < n; k++) {
        x0 = fmin(x0, xy[2 * k]); x1 = fmax(x1, xy[2 * k]);
        y0 = fmin(y0, xy[2 * k + 1]); y1 = fmax(y1, xy[2 * k + 1]);
    }
    int i0, j0, i1, j1, c = 0;
    double r = inflate > 0 ? inflate : 0;
    box(g, x0 - r, y0 - r, x1 + r, y1 + r, &i0, &j0, &i1, &j1);
    for (int j = j0; j <= j1; j++)
        for (int i = i0; i <= i1; i++) {
            double px = i * g->step, py = j * g->step, d = polydist(px, py, xy, n);
            if (inflate < 0 && d == 0) {       /* deeper than -inflate inside */
                double e = 1e9;
                for (int k = 0, m = n - 1; k < n; m = k++)
                    e = fmin(e, segdist(px, py, xy[2 * m], xy[2 * m + 1], xy[2 * k], xy[2 * k + 1]));
                if (e < -inflate) continue;
            } else if (d > r) continue;
            if (c < maxn) { out[3 * c] = l; out[3 * c + 1] = i; out[3 * c + 2] = j; }
            c++;
        }
    return c;
}

/* the field value net `net` sees at (l, i, j): FIXED and ROUTED, um */
int g_seen(Grid *g, int which, int net, int l, int i, int j) {
    Cell *c = &g->field[which][((size_t)l * g->ny + j) * g->nx + i];
    return c->n1 == (unsigned)net ? c->d2 : c->d1;
}

int g_owner(Grid *g, int which, int l, int i, int j) {
    return g->field[which][((size_t)l * g->ny + j) * g->nx + i].n1;
}

/* the whole history grid, for saving a negotiation and resuming it exactly */
long g_hist_size(Grid *g) { return (long)g->nl * g->ny * g->nx; }
void g_hist_get(Grid *g, uint16_t *out) { memcpy(out, g->hist, sizeof(uint16_t) * (size_t)g_hist_size(g)); }
void g_hist_set(Grid *g, const uint16_t *in) { memcpy(g->hist, in, sizeof(uint16_t) * (size_t)g_hist_size(g)); }

void g_hist_add(Grid *g, int l, int i, int j, int amount, int cap) {
    uint16_t *h = &g->hist[((size_t)l * g->ny + j) * g->nx + i];
    int v = *h + amount;
    if (v > cap) v = cap;
    *h = (uint16_t)(v > 65000 ? 65000 : v);
}

int g_novia_at(Grid *g, int i, int j) { return g->novia[(size_t)j * g->nx + i]; }

void g_set_ripcost(Grid *g, int net, double cost) { g->ripc[net & 0xffff] = (float)cost; }

/* ---- search ------------------------------------------------------------------------------------------------- */

static const int DX[8] = {1, 1, 0, -1, -1, -1, 0, 1}, DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};

static void hpush(Grid *g, float f, float gg, uint32_t seq, uint32_t s) {
    if (g->hn == g->hcap) { g->hcap = g->hcap ? g->hcap * 2 : 1 << 16; g->heap = realloc(g->heap, g->hcap * sizeof *g->heap); }
    size_t k = g->hn++;
    struct HE e = {f, gg, seq, s};
    while (k) {
        size_t p = (k - 1) / 2;
        struct HE *q = &g->heap[p];
        /* min f, then max g (deeper first), then first pushed */
        if (q->f < e.f || (q->f == e.f && (q->g > e.g || (q->g == e.g && q->seq < e.seq)))) break;
        g->heap[k] = *q; k = p;
    }
    g->heap[k] = e;
}

static int hless(struct HE *a, struct HE *b) {
    return a->f < b->f || (a->f == b->f && (a->g > b->g || (a->g == b->g && a->seq < b->seq)));
}

static struct HE hpop(Grid *g) {
    struct HE top = g->heap[0], e = g->heap[--g->hn];
    size_t k = 0, n = g->hn;
    while (1) {
        size_t c = 2 * k + 1;
        if (c >= n) break;
        if (c + 1 < n && hless(&g->heap[c + 1], &g->heap[c])) c++;
        if (!hless(&g->heap[c], &e)) break;
        g->heap[k] = g->heap[c]; k = c;
    }
    if (n) g->heap[k] = e;
    return top;
}

typedef struct {
    Grid *g;
    int net, rt, rv, x0, y0, W, H;
    int rf[2], rr[2];            /* requirement (um) against FIXED / ROUTED copper, [orthogonal, diagonal step] */
    int ea;                      /* the moving net's own clearance beyond the base (um): Clock 200 */
    double rip, hw;              /* rip cost per grid point crossed (0: off), history weight per um */
    const uint8_t *lok;          /* layers this net may use */
    const int *ov;               /* the net's own vias (i, j), nov of them: a new via keeps ovr points from each */
    int nov, ovr;
    int pnet;                    /* pair routing: the partner line's net (-1: off); its ROUTED copper attracts */
    unsigned pfar;               /* a point is "beside the partner" when the partner's copper is within this (um) */
    double ppen;                 /* extra cost per mm on points not beside the partner */
} Ctx;

/* extra cost of standing on (l, i, j) at the end of an orthogonal (dg 0) or diagonal (dg 1) step, or -1 if
   blocked.  The requirement depends on the step: between two grid points a track can come closer to other copper
   than at either point, by at most half a step (any copper) or, for copper on the grid itself (the routed
   copper: grid-point ends, 45-degree segments), by nothing on an orthogonal step and 0.0146 mm on a diagonal one. */
static inline double cellcost(Ctx *c, int l, int i, int j, int dg) {
    Grid *g = c->g;
    if (i < c->x0 || j < c->y0 || i >= c->x0 + c->W || j >= c->y0 + c->H) return -1;
    size_t k = ((size_t)l * g->ny + j) * g->nx + i;
    /* clearance = the larger of the two classes': the field (distance less the obstacle's excess) must reach the
       base requirement, and, for a net with an excess of its own, the raw distance must reach it plus that excess.
       min(raw - ea, field) >= base  <=>  distance >= half width + max(own, other) clearance. */
    Cell *f = &g->field[0][k];
    if ((f->n1 == (unsigned)c->net ? f->d2 : f->d1) < (unsigned)c->rf[dg]) return -1;
    if (c->ea) {
        Cell *fr = &g->field[2][k];
        if ((fr->n1 == (unsigned)c->net ? fr->d2 : fr->d1) < (unsigned)(c->rf[dg] + c->ea)) return -1;
    }
    double cost = g->hist[k] * c->hw;
    Cell *r = &g->field[1][k];
    unsigned rr = (unsigned)c->rr[dg];
    int rblock = (r->n1 == (unsigned)c->net ? r->d2 : r->d1) < rr;
    if (!rblock && c->ea) {
        Cell *rw = &g->field[3][k];
        rblock = (rw->n1 == (unsigned)c->net ? rw->d2 : rw->d1) < rr + (unsigned)c->ea;
    }
    if (rblock) {
        if (c->rip <= 0) return -1;
        /* the nearest net's own rip cost when it is the one in the way (else the base) */
        float own = (r->n1 != (unsigned)c->net && r->d1 < rr) ? g->ripc[r->n1] : 0;
        if (own >= 1000) return -1;              /* a settled net: no longer rippable */
        cost += own > c->rip ? own : c->rip;
    }
    if (c->pnet >= 0) {
        /* pair routing (task 5R11): a cost on every point the partner's copper is not next to, so the second line
           of a pair runs beside the first wherever it can (a penalty, not a bonus: A* needs no negative costs) */
        int near = (r->n1 == (unsigned)c->pnet && r->d1 <= c->pfar) || (r->n1 == (unsigned)c->net && r->d2 <= c->pfar);
        if (!near) cost += c->ppen * g->step * (dg ? M_SQRT2 : 1.0);
    }
    return cost;
}

static inline double viacost(Ctx *c, int i, int j) {
    Grid *g = c->g;
    if (g->novia[(size_t)j * g->nx + i]) return -1;
    for (int k = 0; k < c->nov; k++) {         /* the net's own drills: an existing via is free, else keep away */
        int di = i - c->ov[2 * k], dj = j - c->ov[2 * k + 1];
        if (!di && !dj) return 0;
        if (di * di + dj * dj < c->ovr * c->ovr) return -1;
    }
    double cost = 0;
    for (int l = 0; l < g->nl; l++) {
        size_t k = ((size_t)l * g->ny + j) * g->nx + i;
        Cell *f = &g->field[0][k];
        if ((f->n1 == (unsigned)c->net ? f->d2 : f->d1) < (unsigned)c->rv) return -1;
        if (c->ea) {
            Cell *fr = &g->field[2][k];
            if ((fr->n1 == (unsigned)c->net ? fr->d2 : fr->d1) < (unsigned)(c->rv + c->ea)) return -1;
        }
        Cell *r = &g->field[1][k];
        int rblock = (r->n1 == (unsigned)c->net ? r->d2 : r->d1) < (unsigned)c->rv;
        if (!rblock && c->ea) {
            Cell *rw = &g->field[3][k];
            rblock = (rw->n1 == (unsigned)c->net ? rw->d2 : rw->d1) < (unsigned)(c->rv + c->ea);
        }
        if (rblock) {
            if (c->rip <= 0) return -1;
            float own = (r->n1 != (unsigned)c->net && r->d1 < (unsigned)c->rv) ? g->ripc[r->n1] : 0;
            if (own >= 1000) return -1;
            cost += 4 * (own > c->rip ? own : c->rip);
        }
    }
    return cost;
}

static int own_via_at(Ctx *c, int i, int j) {
    for (int k = 0; k < c->nov; k++)
        if (c->ov[2 * k] == i && c->ov[2 * k + 1] == j) return 1;
    return 0;
}

#ifndef FLOOD_AFTER
#define FLOOD_AFTER 20000        /* expansions before a clean search asks flood() whether there is any way at all */
#endif

/* 1 if some way of open points and via places joins a goal to a source inside the window, turns and straight runs
   left out of account: 0 therefore means that the search cannot succeed.  From the goals, for a goal is mostly the
   end that is boxed in.  Clean searches only (no rip-up). */
static int flood(Ctx *c, const int *src, int nsrc, const int *goal, int ngoal) {
    int W = c->W, H = c->H, NL = c->g->nl, hit = 0;
    size_t n = (size_t)NL * W * H, tail = 0;
    uint8_t *seen = calloc(n, 1);                /* 1: reached, 2: a source */
    uint32_t *q = malloc(n * sizeof(uint32_t));
    if (!seen || !q) { free(seen); free(q); return 1; }
#define AT(l, i, j) (((size_t)(l) * H + ((j) - c->y0)) * W + ((i) - c->x0))
    for (int k = 0; k < nsrc + ngoal; k++) {
        const int *t = k < nsrc ? src + 3 * k : goal + 3 * (k - nsrc);
        int l = t[0] & 255, i = t[1], j = t[2];
        if (i < c->x0 || j < c->y0 || i >= c->x0 + W || j >= c->y0 + H || !c->lok[l]) continue;
        size_t s = AT(l, i, j);
        if (k < nsrc) seen[s] = 2;
        else if (seen[s] == 2) hit = 1;
        else if (!seen[s] && cellcost(c, l, i, j, 0) >= 0) { seen[s] = 1; q[tail++] = (uint32_t)s; }
    }
#define REACH(l, i, j) do { size_t t_ = AT(l, i, j); if (seen[t_] == 2) hit = 1; else if (!seen[t_]) { seen[t_] = 1; q[tail++] = (uint32_t)t_; } } while (0)
    for (size_t h = 0; h < tail && !hit; h++) {
        int l = (int)(q[h] / ((size_t)W * H)), rem = (int)(q[h] % ((size_t)W * H)), i = c->x0 + rem % W, j = c->y0 + rem / W;
        for (int d = 0; d < 8; d++)
            if (cellcost(c, l, i + DX[d], j + DY[d], d & 1) >= 0) REACH(l, i + DX[d], j + DY[d]);
        int open = -1;
        for (int m = 0; m < NL; m++) {
            if (m == l || !c->lok[m] || seen[AT(m, i, j)] == 1 || cellcost(c, m, i, j, 0) < 0) continue;
            if (open < 0) open = viacost(c, i, j) >= 0;
            if (open) REACH(m, i, j);
        }
    }
    free(seen); free(q);
    return hit;
}

/* A* from the source points to any goal point.
   src, goal: (layer, i, j) triples; layer + 256 * (1 + direction) for the open end of a fixed track, which only goes on within 45 degrees.  hp: (i, j) pairs the heuristic aims at (nearest one).
   prm: [0] bend cost mm, [1] via cost mm, [2] heuristic weight, [3] rip cost per point (0 = no rip-up),
        [4] history weight (mm per um), [5] max expansions, [6] kmin orthogonal, [7] kmin diagonal,
        [8] layer mask the net may use, [9] extra cost per mm against a layer's preferred axis (0: off),
        [10 + l] preferred axis of layer l: 0 none, 1 horizontal, 2 vertical (l < 4),
        [16..19] margins (um) added to rt: against FIXED copper on an orthogonal / a diagonal step, against ROUTED
        copper on an orthogonal / a diagonal step (see cellcost),
        [20] partner net for pair routing (-1: off), [21] its "beside" distance (um), [22] cost per mm away from it,
        [14] chamfer points of a compact mitred 90 when the chamfer runs orthogonal, [15] when diagonal (0: off):
        a 45-degree turn, the chamfer, a second 45-degree turn the same way, then kmin points.  Two same-way
        turns cannot make a jog, so the chamfer only needs the track width (trackgeom merges shorter ones).
   out: path as (layer, i, j) triples, source first.  Returns its length, -1 if no path, -2 if the expansion cap
   was hit.  stats[0] = expansions, stats[1] = cost * 1000. */
int g_search(Grid *g, int net, int rt, int rv, int x0, int y0, int x1, int y1, const int *src, int nsrc,
             const int *goal, int ngoal, const int *hp, int nhp, const double *prm, int *out, int outmax,
             int *stats, const int *ov, int nov, int ovr, int ea) {
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > g->nx - 1) x1 = g->nx - 1;
    if (y1 > g->ny - 1) y1 = g->ny - 1;
    int W = x1 - x0 + 1, H = y1 - y0 + 1, NL = g->nl;
    uint8_t lok[NL_MAX];
    for (int l = 0; l < NL; l++) lok[l] = ((int)prm[8] >> l) & 1;
    Ctx c = {g, net, rt, rv, x0, y0, W, H, {rt + (int)prm[16], rt + (int)prm[17]},
             {rt + (int)prm[18], rt + (int)prm[19]}, ea, prm[3], prm[4], lok, ov, nov, ovr,
             (int)prm[20], (unsigned)prm[21], prm[22]};
    size_t ncell = (size_t)NL * W * H, nst = ncell * 9;
    if (nst > g->cap) {
        free(g->g); free(g->stamp); free(g->parent); free(g->mitre);
        g->mitre = malloc(nst);
        g->g = malloc(nst * sizeof(float));
        g->stamp = calloc(nst, sizeof(uint32_t));
        g->parent = malloc(nst * sizeof(int32_t));
        g->cap = nst; g->cur = 0;
    }
    if (ncell > g->gcap) { free(g->goal); free(g->ghead); g->goal = calloc(ncell, sizeof(uint32_t)); g->ghead = calloc(ncell, 1); g->gcap = ncell; g->gcur = 0; }
    uint32_t cur = ++g->cur, gc = ++g->gcur;
    double step = g->step, bend = prm[0], via = prm[1], hwt = prm[2];
    long maxexp = (long)prm[5];
    int kmin[8];
    for (int d = 0; d < 8; d++) kmin[d] = (d & 1) ? (int)prm[7] : (int)prm[6];
    double sl[NL_MAX][8];
    for (int l = 0; l < NL; l++)
        for (int d = 0; d < 8; d++) {
            int axis = (int)prm[10 + l];
            double base = (d & 1) ? step * M_SQRT2 : step;
            int against = (axis == 1 && (d == 2 || d == 6)) || (axis == 2 && (d == 0 || d == 4));
            sl[l][d] = base * (1.0 + (against ? prm[9] : 0.0));
        }
#define CI(l, i, j) (((size_t)(l) * H + ((j) - y0)) * W + ((i) - x0))
/* a goal that is the open end of a track (heading ghead - 1) is reached within 45 degrees of that track's line */
#define ISGOAL(ci, nd) (g->goal[ci] == gc && (!g->ghead[ci] || (nd) == 8 || (((nd) - (g->ghead[ci] - 1) + 5 + 16) & 7) <= 2))
    int ngood = 0;
    for (int k = 0; k < ngoal; k++) {
        int l = goal[3 * k] & 255, hd = goal[3 * k] >> 8, i = goal[3 * k + 1], j = goal[3 * k + 2];
        if (i < x0 || j < y0 || i > x1 || j > y1 || !lok[l]) continue;
        g->goal[CI(l, i, j)] = gc; g->ghead[CI(l, i, j)] = (uint8_t)hd; ngood++;
    }
    stats[0] = 0; stats[1] = 0;
    if (!ngood) return -1;
    g->hn = 0;
    uint32_t seq = 0;
#define HEUR(i, j) ({ double _b = 1e18; for (int _k = 0; _k < nhp; _k++) { \
        double _dx = fabs((double)(i) - hp[2 * _k]), _dy = fabs((double)(j) - hp[2 * _k + 1]); \
        double _h = (_dx > _dy ? _dx + (M_SQRT2 - 1) * _dy : _dy + (M_SQRT2 - 1) * _dx); if (_h < _b) _b = _h; } \
        _b * step * hwt; })
    for (int k = 0; k < nsrc; k++) {
        int l = src[3 * k] & 255, hd = src[3 * k] >> 8, i = src[3 * k + 1], j = src[3 * k + 2];
        if (!lok[l]) continue;
        double cc = cellcost(&c, l, i, j, 1);
        if (cc < 0) continue;
        size_t s = CI(l, i, j) * 9 + (hd ? hd - 1 : 8);        /* the open end of a track goes on in its own direction */
        if (g->stamp[s] == cur && g->g[s] <= 0) continue;
        g->stamp[s] = cur; g->g[s] = 0; g->parent[s] = -1; g->mitre[s] = 0;
        hpush(g, (float)HEUR(i, j), 0, seq++, (uint32_t)s);
    }
    long exp = 0;
    int64_t found = -1;
    while (g->hn) {
        struct HE e = hpop(g);
        size_t s = e.s;
        if (g->g[s] < e.g) continue;
        size_t ci = s / 9;
        int d = (int)(s % 9);
        int l = (int)(ci / ((size_t)W * H)), rem = (int)(ci % ((size_t)W * H));
        int i = x0 + rem % W, j = y0 + rem / W;
        if (ISGOAL(ci, d)) { found = (int64_t)s; break; }
        if (++exp > maxexp) { stats[0] = (int)exp; return -2; }
        if (exp == FLOOD_AFTER && c.rip <= 0 && !flood(&c, src, nsrc, goal, ngoal)) { stats[0] = (int)exp; return -1; }
        double gg = e.g;
        /* moves on the layer */
        for (int nd = 0; nd < 8; nd++) {
            int turn = d == 8 ? 0 : (nd - d + 8) % 8;
            if (turn > 4) turn = 8 - turn;
            if (turn > 1) continue;                    /* 45-degree turns only */
            int n = (d == 8 || turn == 0) ? 1 : kmin[nd];
            double cost = gg + (turn ? bend : 0);
            int ii = i, jj = j, ok = 1, stop = 0;
            /* a diagonal step out of a point entered orthogonally: the point needs the diagonal requirement */
            if ((nd & 1) && (d == 8 || !(d & 1)) && cellcost(&c, l, i, j, 1) < 0) continue;
            for (int m = 1; m <= n; m++) {
                ii += DX[nd]; jj += DY[nd];
                double cc = cellcost(&c, l, ii, jj, nd & 1);
                if (cc < 0) { ok = 0; break; }
                cost += sl[l][nd] + cc;
                /* right after a turn, an open end counts only straight on: turning there too would be two turns too close */
                size_t gi = CI(l, ii, jj);
                if (ISGOAL(gi, nd) && (m == n || !g->ghead[gi] || ((nd - (g->ghead[gi] - 1) + 8) & 7) == 4)) { stop = 1; break; }
            }
            if (!ok) continue;
            (void)stop;
            size_t ns = CI(l, ii, jj) * 9 + nd;
            if (g->stamp[ns] != cur || cost < g->g[ns]) {
                g->stamp[ns] = cur; g->g[ns] = (float)cost; g->parent[ns] = (int32_t)s; g->mitre[ns] = 0;
                hpush(g, (float)(cost + HEUR(ii, jj)), (float)cost, seq++, (uint32_t)ns);
            }
        }
        /* compact mitred 90: turn, chamfer, turn the same way, kmin points */
        if (d != 8 && prm[14] > 0)
            for (int sg = -1; sg <= 1; sg += 2) {
                int d1 = (d + sg + 8) % 8, d2 = (d + 2 * sg + 8) % 8;
                int n1 = (d1 & 1) ? (int)prm[15] : (int)prm[14], n2 = kmin[d2];
                double cost = gg + 2 * bend;
                int ii = i, jj = j, ok = 1, stop = 0;
                if ((d1 & 1) && cellcost(&c, l, i, j, 1) < 0) continue;
                for (int m = 1; m <= n1 && ok && !stop; m++) {
                    ii += DX[d1]; jj += DY[d1];
                    double cc = cellcost(&c, l, ii, jj, d1 & 1);
                    if (cc < 0) { ok = 0; break; }
                    cost += sl[l][d1] + cc;
                    if (ISGOAL(CI(l, ii, jj), d1)) stop = 1;
                }
                if (!ok) continue;
                int last = d1;
                if (!stop) {
                    last = d2;
                    if ((d2 & 1) && cellcost(&c, l, ii, jj, 1) < 0) continue;
                    for (int m = 1; m <= n2; m++) {
                        ii += DX[d2]; jj += DY[d2];
                        double cc = cellcost(&c, l, ii, jj, d2 & 1);
                        if (cc < 0) { ok = 0; break; }
                        cost += sl[l][d2] + cc;
                        if (ISGOAL(CI(l, ii, jj), d2)) break;
                    }
                }
                if (!ok) continue;
                int nd = stop ? d1 : last;
                size_t ns = CI(l, ii, jj) * 9 + nd;
                if (g->stamp[ns] != cur || cost < g->g[ns]) {
                    g->stamp[ns] = cur; g->g[ns] = (float)cost; g->parent[ns] = (int32_t)s;
                    g->mitre[ns] = stop ? 0 : (uint8_t)(n1 + 1);   /* chamfer length + 1: a corner to rebuild */
                    hpush(g, (float)(cost + HEUR(ii, jj)), (float)cost, seq++, (uint32_t)ns);
                }
            }
        /* via: not within ovr points of a layer change earlier on this path (drill to drill) */
        int near_via = 0;
        if (c.ovr > 0) {
            int64_t q = (int64_t)s;
            while (q >= 0 && g->parent[q] >= 0) {
                int64_t pq = g->parent[q];
                size_t qc = (size_t)q / 9, pc = (size_t)pq / 9;
                int ql = (int)(qc / ((size_t)W * H)), pl = (int)(pc / ((size_t)W * H));
                int prem = (int)(pc % ((size_t)W * H));
                int pi = x0 + prem % W, pj = y0 + prem / W;
                int ddi = pi - i, ddj = pj - j;
                if (ddi * ddi + ddj * ddj >= c.ovr * c.ovr) break;
                if (ql != pl) { near_via = 1; break; }
                q = pq;
            }
        }
        double vc = near_via ? -1 : -2;
        for (int l2 = 0; l2 < NL && vc != -1; l2++) {
            if (l2 == l || !lok[l2]) continue;
            if (vc == -2) vc = viacost(&c, i, j);
            if (vc < 0) break;
            double cc = cellcost(&c, l2, i, j, 1);
            if (cc < 0) continue;
            double cost = gg + (vc == 0 && c.nov && own_via_at(&c, i, j) ? 0.05 : via + vc) + cc;
            size_t ns = CI(l2, i, j) * 9 + 8;
            if (g->stamp[ns] != cur || cost < g->g[ns]) {
                g->stamp[ns] = cur; g->g[ns] = (float)cost; g->parent[ns] = (int32_t)s; g->mitre[ns] = 0;
                hpush(g, (float)(cost + HEUR(i, j)), (float)cost, seq++, (uint32_t)ns);
            }
        }
    }
    stats[0] = (int)exp;
    if (found < 0) return -1;
    stats[1] = (int)(g->g[found] * 1000);
    int n = 0;
    for (int64_t s = found; s >= 0; s = g->parent[s]) n += g->mitre[s] ? 2 : 1;
    if (n > outmax) return -3;
    int k = n;
    for (int64_t s = found; s >= 0; s = g->parent[s]) {
        size_t ci = (size_t)s / 9;
        int l = (int)(ci / ((size_t)W * H)), rem = (int)(ci % ((size_t)W * H));
        k--;
        out[3 * k] = l; out[3 * k + 1] = x0 + rem % W; out[3 * k + 2] = y0 + rem / W;
        if (g->mitre[s]) {
            /* the corner: from the parent's point along the first turn's direction, chamfer points */
            int64_t p = g->parent[s];
            size_t pci = (size_t)p / 9;
            int pd = (int)(p % 9), sd = (int)(s % 9);
            int rem2 = (int)(pci % ((size_t)W * H));
            int sg = ((sd - pd + 8) % 8) == 2 ? 1 : -1, d1 = (pd + sg + 8) % 8, n1 = g->mitre[s] - 1;
            k--;
            out[3 * k] = l; out[3 * k + 1] = x0 + rem2 % W + DX[d1] * n1; out[3 * k + 2] = y0 + rem2 / W + DY[d1] * n1;
        }
    }
    return n;
}

/* flood() over the whole board, by itself: 0 if no clean search of any window can join src and goal.  Arguments as g_search. */
int g_reach(Grid *g, int net, int rt, int rv, const int *src, int nsrc, const int *goal, int ngoal, const double *prm,
            const int *ov, int nov, int ovr, int ea) {
    uint8_t lok[NL_MAX];
    for (int l = 0; l < g->nl; l++) lok[l] = ((int)prm[8] >> l) & 1;
    Ctx c = {g, net, rt, rv, 0, 0, g->nx, g->ny, {rt + (int)prm[16], rt + (int)prm[17]},
             {rt + (int)prm[18], rt + (int)prm[19]}, ea, 0, 0, lok, ov, nov, ovr, -1, 0, 0};
    return flood(&c, src, nsrc, goal, ngoal);
}

/* 1 if every grid point of the 45-degree segment (i0, j0)-(i1, j1) on layer l is open to a track of `net`
   (requirement rt um plus the step margins mF[o|d] against FIXED and mR[o|d] against ROUTED copper, as cellcost);
   0 if not; -1 if the segment is not at a multiple of 45 degrees. */
int g_seg_free(Grid *g, int net, int rt, int mfo, int mfd, int mro, int mrd, int ea, int l, int i0, int j0, int i1,
               int j1) {
    int di = i1 - i0, dj = j1 - j0, n = abs(di) > abs(dj) ? abs(di) : abs(dj);
    if (n == 0) n = 1;
    if ((di && dj && abs(di) != abs(dj))) return -1;
    int dg = (di && dj) ? 1 : 0;
    unsigned need[2] = {(unsigned)(rt + (dg ? mfd : mfo)), (unsigned)(rt + (dg ? mrd : mro))};
    int si = di > 0 ? 1 : di < 0 ? -1 : 0, sj = dj > 0 ? 1 : dj < 0 ? -1 : 0;
    for (int m = 0; m <= n; m++) {
        int i = i0 + si * m, j = j0 + sj * m;
        if (i < 0 || j < 0 || i >= g->nx || j >= g->ny) return 0;
        size_t k = ((size_t)l * g->ny + j) * g->nx + i;
        for (int w = 0; w < 4; w++) {
            if (w >= 2 && !ea) break;
            Cell *c = &g->field[w][k];
            if ((c->n1 == (unsigned)net ? c->d2 : c->d1) < need[w & 1] + (w >= 2 ? (unsigned)ea : 0u)) return 0;
        }
    }
    return 1;
}
