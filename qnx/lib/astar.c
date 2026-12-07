#include "astar.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define N  EM_N
#define NN (EM_N * EM_N)

static float   s_cost[NN];   /* step cost multiplier, < 0 = lethal */
static float   s_g[NN];
static float   s_f[NN];
static int32_t s_parent[NN];
static uint8_t s_state[NN];  /* 0 new, 1 open, 2 closed */
static int32_t s_heap[NN];
static int32_t s_pos[NN];    /* index in s_heap, for decrease-key */
static int32_t s_trace[NN];
static int     s_hn;

static void heap_swap(int a, int b)
{
    int32_t t = s_heap[a];
    s_heap[a] = s_heap[b];
    s_heap[b] = t;
    s_pos[s_heap[a]] = a;
    s_pos[s_heap[b]] = b;
}

static void heap_up(int i)
{
    while (i > 0) {
        int p = (i - 1) / 2;
        if (s_f[s_heap[p]] <= s_f[s_heap[i]])
            break;
        heap_swap(i, p);
        i = p;
    }
}

static void heap_down(int i)
{
    for (;;) {
        int l = 2 * i + 1, r = l + 1, m = i;
        if (l < s_hn && s_f[s_heap[l]] < s_f[s_heap[m]]) m = l;
        if (r < s_hn && s_f[s_heap[r]] < s_f[s_heap[m]]) m = r;
        if (m == i)
            break;
        heap_swap(i, m);
        i = m;
    }
}

static void heap_push(int32_t c)
{
    s_heap[s_hn] = c;
    s_pos[c] = s_hn;
    heap_up(s_hn++);
}

static int32_t heap_pop(void)
{
    int32_t top = s_heap[0];
    s_hn--;
    if (s_hn > 0) {
        s_heap[0] = s_heap[s_hn];
        s_pos[s_heap[0]] = 0;
        heap_down(0);
    }
    return top;
}

static int cell_of(const as_params_t *p, float x, float y)
{
    float fx = (x - p->x0) / p->cell_m, fy = (y - p->y0) / p->cell_m;
    if (!(fx >= 0 && fy >= 0 && fx < N && fy < N))
        return -1;
    return (int)fy * N + (int)fx;
}

static void build_costs(const as_params_t *p)
{
    for (int i = 0; i < NN; i++)
        s_cost[i] = p->cls[i] == EM_UNKNOWN ? p->unknown_cost : 1.0f;

    float rl = p->lethal_r_m / p->cell_m, rm = p->margin_r_m / p->cell_m;
    int r = (int)ceilf(rm);
    for (int y = 0; y < N; y++) {
        for (int x = 0; x < N; x++) {
            uint8_t c = p->cls[y * N + x];
            if (c != EM_OBSTACLE && c != EM_STEEP)
                continue;
            for (int dy = -r; dy <= r; dy++) {
                int yy = y + dy;
                if (yy < 0 || yy >= N)
                    continue;
                for (int dx = -r; dx <= r; dx++) {
                    int xx = x + dx;
                    if (xx < 0 || xx >= N)
                        continue;
                    float d = sqrtf((float)(dx * dx + dy * dy));
                    float *cost = &s_cost[yy * N + xx];
                    if (d <= rl)
                        *cost = -1.0f;
                    else if (d <= rm && *cost > 0 && *cost < p->margin_cost)
                        *cost = p->margin_cost;
                }
            }
        }
    }
}

int as_is_lethal(const as_params_t *p, float x, float y)
{
    int c = cell_of(p, x, y);
    return c < 0 || s_cost[c] < 0;
}

static float octile(int a, int b)
{
    int dx = abs(a % N - b % N), dy = abs(a / N - b / N);
    int mn = dx < dy ? dx : dy, mx = dx < dy ? dy : dx;
    return (float)(mx - mn) + 1.41421356f * (float)mn;
}

/* The rover is where it is. When the map changes under it (a slope seen as
 * steeper from a new angle), the cells around it can fall inside the lethal
 * ring of an obstacle or steep cell, and it is boxed in. To let it drive out,
 * cells within the lethal radius of the start that are lethal only because of
 * inflation become passable at a high cost. Obstacle and steep cells stay
 * blocked, and the verifier still checks the whole path. Used only when the
 * normal search finds nothing. Returns 1 if any cell was opened. */
static int escape_bubble(const as_params_t *p, int start)
{
    int sx0 = start % N, sy0 = start / N, opened = 0;
    int r = (int)ceilf(p->lethal_r_m / p->cell_m) + 1;
    for (int dy = -r; dy <= r; dy++) {
        for (int dx = -r; dx <= r; dx++) {
            int xx = sx0 + dx, yy = sy0 + dy;
            if (xx < 0 || yy < 0 || xx >= N || yy >= N || dx * dx + dy * dy > r * r)
                continue;
            int i = yy * N + xx;
            uint8_t c = p->cls[i];
            if (s_cost[i] < 0 && c != EM_OBSTACLE && c != EM_STEEP) {
                s_cost[i] = 2.0f * p->margin_cost * (c == EM_UNKNOWN ? p->unknown_cost : 1.0f);
                opened = 1;
            }
        }
    }
    return opened;
}

/* Plain A* over s_cost. 1 if the goal was reached. */
static int search(int start, int goal, as_report_t *rep)
{
    memset(s_state, 0, sizeof s_state);
    s_hn = 0;
    s_g[start] = 0.0f;
    s_f[start] = octile(start, goal);
    s_parent[start] = -1;
    s_state[start] = 1;
    heap_push(start);

    static const int ddx[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int ddy[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    while (s_hn > 0) {
        int32_t cur = heap_pop();
        s_state[cur] = 2;
        rep->expanded++;
        if (cur == goal)
            break;
        int cx = cur % N, cy = cur / N;
        for (int k = 0; k < 8; k++) {
            int nx = cx + ddx[k], ny = cy + ddy[k];
            if (nx < 0 || ny < 0 || nx >= N || ny >= N)
                continue;
            int32_t nb = ny * N + nx;
            if (s_state[nb] == 2 || s_cost[nb] < 0)
                continue;
            if (k >= 4 && (s_cost[cy * N + nx] < 0 || s_cost[ny * N + cx] < 0))
                continue; /* no corner cutting past lethal cells */
            float step = (k < 4 ? 1.0f : 1.41421356f) * s_cost[nb];
            float g = s_g[cur] + step;
            if (s_state[nb] == 0) {
                s_g[nb] = g;
                s_f[nb] = g + octile(nb, goal);
                s_parent[nb] = cur;
                s_state[nb] = 1;
                heap_push(nb);
            } else if (g < s_g[nb]) {
                s_g[nb] = g;
                s_f[nb] = g + octile(nb, goal);
                s_parent[nb] = cur;
                heap_up(s_pos[nb]);
            }
        }
    }
    return s_state[goal] == 2;
}

as_report_t as_plan(const as_params_t *p, float sx, float sy, float gx, float gy,
                    as_pt_t *out, int max_out)
{
    as_report_t rep = { AS_NO_PATH, 0, 0.0f, 0 };
    int start = cell_of(p, sx, sy), goal = cell_of(p, gx, gy);
    if (start < 0) { rep.result = AS_START_OUTSIDE; return rep; }
    if (goal < 0)  { rep.result = AS_GOAL_OUTSIDE; return rep; }

    build_costs(p);
    if (s_cost[goal] < 0) { rep.result = AS_GOAL_BLOCKED; return rep; }
    /* Let the rover leave its own cell even if that cell became lethal. */
    if (s_cost[start] < 0)
        s_cost[start] = p->margin_cost;

    if (!search(start, goal, &rep) && !(escape_bubble(p, start) && search(start, goal, &rep)))
        return rep;

    /* Walk back from the goal, then emit start, every stride-th cell, goal. */
    int len = 0;
    for (int32_t c = goal; c != -1; c = s_parent[c])
        s_trace[len++] = c;
    int stride = p->stride > 0 ? p->stride : 1;
    float plen = 0.0f;
    for (int i = len - 1; i > 0; i--) {
        int a = s_trace[i], b = s_trace[i - 1];
        plen += ((a % N != b % N) && (a / N != b / N)) ? 1.41421356f : 1.0f;
    }
    rep.length_m = plen * p->cell_m;

    int n = 0;
    if (n < max_out)
        out[n++] = (as_pt_t){ sx, sy };
    for (int i = len - 1 - stride; i > 0 && n < max_out - 1; i -= stride) {
        int c = s_trace[i];
        out[n++] = (as_pt_t){ p->x0 + ((c % N) + 0.5f) * p->cell_m, p->y0 + ((c / N) + 0.5f) * p->cell_m };
    }
    if (n < max_out)
        out[n++] = (as_pt_t){ gx, gy };
    rep.n = n;
    rep.result = AS_OK;
    return rep;
}
