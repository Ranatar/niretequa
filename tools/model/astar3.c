/* rev. 0.17a: A* on a voxel grid (26 neighbours) for the Bowden housings (sheathroute.py).
   astar(cost, nx, ny, nz, start, goal, out, maxout) -> path length (cells) or -1
   cost[i] < 0: blocked; the step's cost = length * (cost[a] + cost[b]) / 2 */
#include <stdlib.h>
#include <math.h>
#include <string.h>

typedef struct { float f; int i; } HN;
static HN *heap; static int hn, hcap;
static void push(float f, int i) {
    if (hn == hcap) { hcap = hcap ? hcap * 2 : 1 << 16; heap = realloc(heap, hcap * sizeof(HN)); }
    int k = hn++;
    while (k > 0) { int p = (k - 1) / 2; if (heap[p].f <= f) break; heap[k] = heap[p]; k = p; }
    heap[k].f = f; heap[k].i = i;
}
static HN pop(void) {
    HN top = heap[0], last = heap[--hn];
    int k = 0;
    for (;;) { int c = 2 * k + 1; if (c >= hn) break; if (c + 1 < hn && heap[c + 1].f < heap[c].f) c++;
        if (heap[c].f >= last.f) break; heap[k] = heap[c]; k = c; }
    heap[k] = last; return top;
}

int astar(const float *cost, int nx, int ny, int nz, int s, int g, int *out, int maxout) {
    long n = (long)nx * ny * nz;
    float *gs = malloc(n * sizeof(float)); int *par = malloc(n * sizeof(int)); unsigned char *cl = calloc(n, 1);
    for (long i = 0; i < n; i++) gs[i] = INFINITY;
    hn = 0;
    int gx = g / (ny * nz), gy = (g / nz) % ny, gz = g % nz;
    gs[s] = 0; par[s] = -1;
    push(0, s);
    int found = 0;
    while (hn) {
        HN h = pop(); int a = h.i;
        if (cl[a]) continue; cl[a] = 1;
        if (a == g) { found = 1; break; }
        int ax = a / (ny * nz), ay = (a / nz) % ny, az = a % nz;
        for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++) {
            if (!dx && !dy && !dz) continue;
            int bx = ax + dx, by = ay + dy, bz = az + dz;
            if (bx < 0 || by < 0 || bz < 0 || bx >= nx || by >= ny || bz >= nz) continue;
            int b = (bx * ny + by) * nz + bz;
            if (cl[b] || cost[b] < 0) continue;
            float L = sqrtf((float)(dx * dx + dy * dy + dz * dz));
            float ng = gs[a] + L * 0.5f * (cost[a] + cost[b]);
            if (ng < gs[b]) {
                gs[b] = ng; par[b] = a;
                float hx = bx - gx, hy = by - gy, hz = bz - gz;
                push(ng + sqrtf(hx * hx + hy * hy + hz * hz), b);
            }
        }
    }
    int m = -1;
    if (found) {
        m = 0; int c = g;
        while (c != -1 && m < maxout) { out[m++] = c; c = par[c]; }
    }
    free(gs); free(par); free(cl);
    return m;
}
