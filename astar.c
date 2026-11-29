// Octilinear multi-layer A* over a cost raster.
//
// Cells are flat indices l*H*W + y*W + x. cost < 0 is blocked; otherwise it multiplies
// the step length. A layer change at (y,x) is a through via and needs viaok[y*W+x].
// tvia (optional): placing a via there completes the route (a plane connection).
// Turns: 45 deg costs turn45, 90 deg costs turn90, sharper turns are not allowed.
// dirCost (optional, 4 floats per cell): extra cost of entering a cell along each axis
// (0 horizontal, 1 diagonal \, 2 vertical, 3 diagonal /), e.g. for crossing other wiring.
// layerDir (optional, 4 floats per layer): extra cost per unit of length along each axis on
// each layer, e.g. a layer's main routing direction.
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct { float f; int32_t n; } HeapItem;

typedef struct { HeapItem *a; int64_t len, cap; } Heap;

static void heapPush(Heap *h, float f, int32_t n) {
  if (h->len == h->cap) {
    h->cap = h->cap ? h->cap * 2 : 1 << 16;
    h->a = (HeapItem *)realloc(h->a, (size_t)h->cap * sizeof(HeapItem));
  }
  int64_t i = h->len++;
  while (i > 0) {
    int64_t p = (i - 1) >> 1;
    if (h->a[p].f <= f) break;
    h->a[i] = h->a[p];
    i = p;
  }
  h->a[i].f = f;
  h->a[i].n = n;
}

static HeapItem heapPop(Heap *h) {
  HeapItem top = h->a[0];
  HeapItem last = h->a[--h->len];
  int64_t i = 0;
  for (;;) {
    int64_t c = 2 * i + 1;
    if (c >= h->len) break;
    if (c + 1 < h->len && h->a[c + 1].f < h->a[c].f) c++;
    if (h->a[c].f >= last.f) break;
    h->a[i] = h->a[c];
    i = c;
  }
  if (h->len > 0) h->a[i] = last;
  return top;
}

// The open list: unsorted buckets, eight per unit of f, and a heap for the bucket being worked
// on. Cells still far from being expanded cost one append; only the few thousand entries of
// the current bucket are ever sorted, so the sorting stays in the processor's cache however
// large the search grows. Entries come out in order of f exactly as from one big heap
// (entries of equal f in no particular order).
typedef struct { HeapItem *a; int32_t len, cap; } Bucket;

static Bucket *buckets = NULL;
static int64_t nBuckets = 0;      // allocated headers
static int64_t curBucket = 0, maxBucket = -1;
static int64_t bucketBytes = 0;   // memory held by bucket arrays
static Heap heap = {0};
#define MAX_BUCKETS ((int64_t)1 << 22)  // f past this shares the last bucket (still in order)
#define BUCKETS_PER_UNIT 8.0f  // measured: 8 per unit of f is ~20 % faster than 1; 128 is slower
#define KEEP_BUCKET_BYTES ((int64_t)256 << 20)

// Empties the open list; its arrays are kept for the next search unless they have grown large.
static void openReset(void) {
  for (int64_t i = 0; i <= maxBucket; i++) buckets[i].len = 0;
  if (bucketBytes + heap.cap * (int64_t)sizeof(HeapItem) > KEEP_BUCKET_BYTES) {
    for (int64_t i = 0; i < nBuckets; i++) free(buckets[i].a);
    free(buckets);
    free(heap.a);
    buckets = NULL;
    heap.a = NULL;
    heap.cap = 0;
    nBuckets = 0;
    bucketBytes = 0;
  }
  heap.len = 0;
  curBucket = 0;
  maxBucket = -1;
}

static void openPush(float f, int32_t n) {
  int64_t i = f > 0 ? (int64_t)(f * BUCKETS_PER_UNIT) : 0;
  if (i >= MAX_BUCKETS) i = MAX_BUCKETS - 1;
  if (i <= curBucket) {  // the current bucket (or, the estimate not being consistent, before it)
    heapPush(&heap, f, n);
    return;
  }
  if (i >= nBuckets) {
    int64_t want = nBuckets ? nBuckets : 1 << 12;
    while (want <= i) want *= 2;
    if (want > MAX_BUCKETS) want = MAX_BUCKETS;
    buckets = (Bucket *)realloc(buckets, (size_t)want * sizeof(Bucket));
    memset(buckets + nBuckets, 0, (size_t)(want - nBuckets) * sizeof(Bucket));
    nBuckets = want;
  }
  Bucket *b = buckets + i;
  if (b->len == b->cap) {
    int32_t cap = b->cap ? b->cap * 2 : 64;
    b->a = (HeapItem *)realloc(b->a, (size_t)cap * sizeof(HeapItem));
    bucketBytes += (int64_t)(cap - b->cap) * (int64_t)sizeof(HeapItem);
    b->cap = cap;
  }
  b->a[b->len].f = f;
  b->a[b->len].n = n;
  b->len++;
  if (i > maxBucket) maxBucket = i;
}

// 0 when the open list is empty
static int openPop(HeapItem *out) {
  while (heap.len == 0) {
    int64_t i = curBucket + 1;
    while (i <= maxBucket && buckets[i].len == 0) i++;
    if (i > maxBucket) return 0;
    curBucket = i;
    // the bucket's array becomes the heap's (and the heap's old one the bucket's)
    Bucket *b = buckets + i;
    HeapItem *a = heap.a;
    int64_t cap = heap.cap;
    heap.a = b->a;
    heap.len = b->len;
    heap.cap = b->cap;
    bucketBytes += (cap - b->cap) * (int64_t)sizeof(HeapItem);
    b->a = a;
    b->cap = (int32_t)cap;
    b->len = 0;
    for (int64_t k = heap.len / 2 - 1; k >= 0; k--) {  // make it a heap
      HeapItem v = heap.a[k];
      int64_t p = k;
      for (;;) {
        int64_t c = 2 * p + 1;
        if (c >= heap.len) break;
        if (c + 1 < heap.len && heap.a[c + 1].f < heap.a[c].f) c++;
        if (heap.a[c].f >= v.f) break;
        heap.a[p] = heap.a[c];
        p = c;
      }
      heap.a[p] = v;
    }
  }
  *out = heapPop(&heap);
  return 1;
}

static const int DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};

static inline float octile(int x, int y, int x0, int y0, int x1, int y1) {
  int dx = x < x0 ? x0 - x : (x > x1 ? x - x1 : 0);
  int dy = y < y0 ? y0 - y : (y > y1 ? y - y1 : 0);
  int mn = dx < dy ? dx : dy, mx = dx < dy ? dy : dx;
  return (float)(mx - mn) + 1.41421356f * (float)mn;
}

// Search state per cell, kept between calls: a cell belongs to the current search only if its
// stamp is the search's number, so starting a search costs nothing per window cell.
typedef struct { float g; int32_t par; uint32_t stamp; int8_t dir; uint8_t closed; } Node;

static Node *nodes = NULL;
static int64_t nodeCap = 0;
static uint32_t searchNo = 0;
// a buffer larger than this many cells (a near-whole-board window) is given back after the call
#define KEEP_NODES ((int64_t)24 << 20)

static int nodesFor(int64_t n) {
  if (n > nodeCap) {
    free(nodes);
    nodes = (Node *)calloc((size_t)n, sizeof(Node));
    nodeCap = nodes ? n : 0;
    searchNo = 0;
    if (!nodes) return 0;
  }
  if (++searchNo == 0) {  // the counter wrapped: every old stamp must go
    memset(nodes, 0, (size_t)nodeCap * sizeof(Node));
    searchNo = 1;
  }
  return 1;
}

static void nodesDone(void) {
  if (nodeCap > KEEP_NODES) {
    free(nodes);
    nodes = NULL;
    nodeCap = 0;
  }
}

// Returns path length written to outPath (source first); 0 = no path; -1 = outPath too small;
// -2 = out of memory. If the route ends in a terminal via, the last entry is -1.
int astar(int L, int H, int W, const float *cost, const uint8_t *viaok, float viaCost,
          const uint8_t *target, const uint8_t *tvia, const int32_t *src, int nsrc,
          float turn45, float turn90, float hweight, int tx0, int ty0, int tx1, int ty1,
          int32_t *outPath, int maxPath, int64_t maxExpand, int64_t *expandedOut,
          const float *dirCost, float viaCostFar, const float *layerDir) {
  const int64_t plane = (int64_t)H * W;
  const int64_t N = plane * L;
  const int32_t TERM = (int32_t)N;  // pseudo node: terminal via
  if (!nodesFor(N + 1)) return -2;
  Node *const nd = nodes;
  const uint32_t no = searchNo;
  openReset();
  const int useH = tvia == NULL;
  const int64_t off[8] = {1, W + 1, W, W - 1, -1, -W - 1, -W, -W + 1};
  for (int i = 0; i < nsrc; i++) {
    int32_t n = src[i];
    if (n < 0 || n >= N || cost[n] < 0) continue;
    nd[n].g = 0;
    nd[n].par = -1;
    nd[n].dir = 8;
    nd[n].closed = 0;
    nd[n].stamp = no;
    int yx = (int)(n % plane), y = yx / W, x = yx % W;
    openPush(useH ? hweight * octile(x, y, tx0, ty0, tx1, ty1) : 0, n);
  }
  int32_t end = -1;
  int64_t expanded = 0;
  HeapItem it;
  while (openPop(&it)) {
    int32_t n = it.n;
    Node *cur = nd + n;  // on the heap, so of this search
    if (cur->closed) continue;
    cur->closed = 1;
    if (n == TERM || target[n]) { end = n; break; }
    if (++expanded > maxExpand) break;
    int l = (int)(n / plane);
    int yx = (int)(n - l * plane), y = yx / W, x = yx - y * W;
    float gn = cur->g, cn = cost[n];
    int dn = cur->dir;
    for (int d = 0; d < 8; d++) {
      float tc = 0;
      if (dn < 8) {
        int dd = abs(d - dn);
        if (dd > 4) dd = 8 - dd;
        if (dd >= 3) continue;
        tc = dd == 1 ? turn45 : (dd == 2 ? turn90 : 0);
      }
      int nx = x + DX[d], ny = y + DY[d];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      int32_t m = (int32_t)(n + off[d]);
      float c = cost[m];
      if (c < 0) continue;
      Node *o = nd + m;
      const int seen = o->stamp == no;
      if (seen && o->closed) continue;
      float step = (d & 1) ? 1.41421356f : 1.0f;
      float ng = gn + step * 0.5f * (c + cn) + tc;
      if (dirCost) ng += dirCost[(int64_t)m * 4 + (d & 3)];
      if (layerDir) ng += step * layerDir[l * 4 + (d & 3)];
      if (!seen || ng < o->g) {
        o->g = ng;
        o->par = n;
        o->dir = (int8_t)d;
        o->closed = 0;
        o->stamp = no;
        openPush(ng + (useH ? hweight * octile(nx, ny, tx0, ty0, tx1, ty1) : 0), m);
      }
    }
    if (viaok[yx]) {
      const float vc = viaok[yx] == 2 ? viaCostFar : viaCost;
      for (int k = 0; k < L; k++) {
        if (k == l) continue;
        int32_t m = (int32_t)(k * plane + yx);
        if (cost[m] < 0) continue;
        Node *o = nd + m;
        const int seen = o->stamp == no;
        if (seen && o->closed) continue;
        float ng = gn + vc;
        if (!seen || ng < o->g) {
          o->g = ng;
          o->par = n;
          o->dir = 8;
          o->closed = 0;
          o->stamp = no;
          openPush(ng + (useH ? hweight * octile(x, y, tx0, ty0, tx1, ty1) : 0), m);
        }
      }
      if (tvia && tvia[yx]) {
        Node *o = nd + TERM;
        float ng = gn + vc;
        if (o->stamp != no || ng < o->g) {
          o->g = ng;
          o->par = n;
          o->closed = 0;
          o->stamp = no;
          openPush(ng, TERM);
        }
      }
    }
  }
  if (expandedOut) *expandedOut = expanded;
  int len = 0;
  if (end >= 0) {
    // count, then fill reversed
    int32_t c = end;
    while (c >= 0) { len++; c = nd[c].par; }
    if (len > maxPath) {
      len = -1;
    } else {
      c = end;
      for (int i = len - 1; i >= 0; i--) {
        outPath[i] = c == TERM ? -1 : c;
        c = nd[c].par;
      }
    }
  }
  nodesDone();
  openReset();
  return len;
}

// Exact Euclidean distance transform (Felzenszwalb & Huttenlocher), squared, in cells.
// feat[i] != 0 marks a feature cell; out[i] = squared distance to the nearest one.
static void dt1d(const double *f, int n, double *d, int *v, double *z) {
  int k = 0;
  v[0] = 0;
  z[0] = -1e300;
  z[1] = 1e300;
  for (int q = 1; q < n; q++) {
    double s = ((f[q] + (double)q * q) - (f[v[k]] + (double)v[k] * v[k])) / (2.0 * (q - v[k]));
    while (s <= z[k]) {
      k--;
      s = ((f[q] + (double)q * q) - (f[v[k]] + (double)v[k] * v[k])) / (2.0 * (q - v[k]));
    }
    k++;
    v[k] = q;
    z[k] = s;
    z[k + 1] = 1e300;
  }
  k = 0;
  for (int q = 0; q < n; q++) {
    while (z[k + 1] < (double)q) k++;
    d[q] = (double)(q - v[k]) * (q - v[k]) + f[v[k]];
  }
}

void edt2d(const uint8_t *feat, int H, int W, float *out) {
  const double INF = 1e20;
  int n = H > W ? H : W;
  double *f = (double *)malloc(sizeof(double) * n);
  double *d = (double *)malloc(sizeof(double) * n);
  int *v = (int *)malloc(sizeof(int) * n);
  double *z = (double *)malloc(sizeof(double) * (n + 1));
  for (int x = 0; x < W; x++) {
    for (int y = 0; y < H; y++) f[y] = feat[(int64_t)y * W + x] ? 0 : INF;
    dt1d(f, H, d, v, z);
    for (int y = 0; y < H; y++) out[(int64_t)y * W + x] = (float)d[y];
  }
  for (int y = 0; y < H; y++) {
    float *row = out + (int64_t)y * W;
    for (int x = 0; x < W; x++) f[x] = row[x];
    dt1d(f, W, d, v, z);
    for (int x = 0; x < W; x++) row[x] = d[x];
  }
  free(f); free(d); free(v); free(z);
}

// Which end of a search is walled in. Floods the cells that can be reached from the sources
// and from the targets, a ring at a time in turn, ignoring turn limits (so each flood covers
// at least what a search from that end could reach), until the two meet or one runs out.
// With tvia (a plane connection: any via cell under the plane is a target) only the source
// side can be walled in. openSides: bit 0 top (y = 0), 1 left, 2 bottom, 3 right: the window
// edges a larger window would move outwards; a flood that reaches one may get further there.
// maxVisit (0 = no limit): give up after this many cells; both ends then have room, which is
// all a caller about to search needs to know.
// Returns flags: 1 the floods met; 2 the source flood ran out; 4 it reached an open edge;
// 8 the target flood ran out; 16 it reached an open edge; 32 gave up at maxVisit (the other
// flags then say nothing). -2 = out of memory.
static int32_t *ring = NULL;
static int64_t ringCap = 0;

int reach(int L, int H, int W, const float *cost, const uint8_t *viaok, const uint8_t *tvia,
          const int32_t *src, int nsrc, const int32_t *dst, int ndst, int openSides,
          int64_t maxVisit, int64_t *visitedOut) {
  const int64_t plane = (int64_t)H * W;
  const int64_t N = plane * L;
  if (!nodesFor(N + 1)) return -2;
  const uint32_t no[2] = {searchNo, 0};
  if (++searchNo == 0) {
    memset(nodes, 0, (size_t)nodeCap * sizeof(Node));
    searchNo = 1;
  }
  const uint32_t noT = searchNo;
  if (N > ringCap) {
    free(ring);
    ring = (int32_t *)malloc((size_t)N * sizeof(int32_t));
    ringCap = ring ? N : 0;
    if (!ring) return -2;
  }
  Node *const nd = nodes;
  const uint32_t mark[2] = {no[0], noT};
  // the source's queue grows up from the start of `ring`, the target's down from its end:
  // a cell is queued at most once, so they never run into each other
  int64_t head[2] = {0, N - 1}, tail[2] = {0, N - 1};
  for (int i = 0; i < nsrc; i++) {
    int32_t n = src[i];
    if (n < 0 || n >= N || cost[n] < 0 || nd[n].stamp == mark[0]) continue;
    nd[n].stamp = mark[0];
    ring[tail[0]++] = n;
  }
  int met = 0;
  for (int i = 0; i < ndst && !met; i++) {
    int32_t n = dst[i];
    if (n < 0 || n >= N || cost[n] < 0 || nd[n].stamp == mark[1]) continue;
    if (nd[n].stamp == mark[0]) { met = 1; break; }
    nd[n].stamp = mark[1];
    ring[tail[1]--] = n;
  }
  const int64_t off[8] = {1, W + 1, W, W - 1, -1, -W - 1, -W, -W + 1};
  int border[2] = {0, 0}, done[2] = {0, 0};
  int64_t visited = 0;
  int gaveUp = 0;
  while (!met) {
    int progressed = 0;
    for (int s = 0; s < 2 && !met; s++) {
      const int64_t stepQ = s ? -1 : 1;
      const int64_t end = tail[s];
      if (head[s] == end) { done[s] = 1; continue; }
      if (tvia) {
        if (s == 1) continue;  // a plane connection has targets everywhere: only the source side counts
      } else if (done[1 - s] && border[s]) {
        continue;  // a side that has reached an open edge proves nothing once the other has run out
      }
      progressed = 1;
      const uint32_t mine = mark[s], theirs = mark[1 - s];
      for (int64_t q = head[s]; q != end && !met; q += stepQ) {
        const int32_t n = ring[q];
        visited++;
        const int l = (int)(n / plane);
        const int yx = (int)(n - l * plane), y = yx / W, x = yx - y * W;
        if ((y == 0 && (openSides & 1)) || (x == 0 && (openSides & 2)) ||
            (y == H - 1 && (openSides & 4)) || (x == W - 1 && (openSides & 8)))
          border[s] = 1;
        for (int d = 0; d < 8; d++) {
          const int nx = x + DX[d], ny = y + DY[d];
          if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
          const int32_t m = (int32_t)(n + off[d]);
          if (cost[m] < 0) continue;
          const uint32_t st = nd[m].stamp;
          if (st == mine) continue;
          if (st == theirs) { met = 1; break; }
          nd[m].stamp = mine;
          ring[tail[s]] = m;
          tail[s] += stepQ;
        }
        if (viaok[yx]) {
          if (s == 0 && tvia && tvia[yx]) met = 1;
          for (int k = 0; k < L && !met; k++) {
            if (k == l) continue;
            const int32_t m = (int32_t)(k * plane + yx);
            if (cost[m] < 0) continue;
            const uint32_t st = nd[m].stamp;
            if (st == mine) continue;
            if (st == theirs) { met = 1; break; }
            nd[m].stamp = mine;
            ring[tail[s]] = m;
            tail[s] += stepQ;
          }
        }
      }
      head[s] = end;
    }
    if (!progressed) break;
    if (maxVisit > 0 && visited > maxVisit) { gaveUp = 1; break; }
    // without a plane to land on, either side running out settles it; the other side is
    // then only followed to see whether it is walled in too (it stops at an open edge)
    if (done[0] && done[1]) break;
    if (tvia && done[0]) break;
  }
  if (visitedOut) *visitedOut = visited;
  if (ringCap > KEEP_NODES) {
    free(ring);
    ring = NULL;
    ringCap = 0;
  }
  nodesDone();
  if (met) return 1;
  if (gaveUp) return 32;
  return (done[0] ? 2 : 0) | (border[0] ? 4 : 0) | (done[1] ? 8 : 0) | (border[1] ? 16 : 0);
}

// Distance to the nearest feature cell, exact up to `cap` cells; anything further reads
// cap + 1. For tests of the form "at least r away" with r <= cap, which is all the cost
// raster asks, this is a fraction of the work of the full transform: the distance down each
// column, then for each cell the best of the columns within cap of it.
// Writes the h x w part that starts at (y0, x0), as sqrt(squared distance) * scale (scale 0:
// the squared distance itself).
static void capCore(const uint8_t *feat, int H, int W, int cap, float *out, int y0, int x0,
                    int h, int w, float scale) {
  if (cap > 180) cap = 180;  // (cap+1)^2 + cap^2 must fit 16 bits
  const int P = cap, Wp = W + 2 * P;
  const uint16_t far = (uint16_t)(cap + 1), FAR2 = (uint16_t)((cap + 1) * (cap + 1));
  const int cap2 = cap * cap;
  uint16_t *vd = (uint16_t *)malloc((size_t)H * W * sizeof(uint16_t));
  uint16_t *row = (uint16_t *)malloc((size_t)Wp * sizeof(uint16_t));
  uint16_t *acc = (uint16_t *)malloc((size_t)W * sizeof(uint16_t));
  for (int x = 0; x < W; x++) vd[x] = feat[x] ? 0 : far;
  for (int y = 1; y < H; y++) {
    const uint8_t *f = feat + (int64_t)y * W;
    uint16_t *v = vd + (int64_t)y * W;
    const uint16_t *u = v - W;
    for (int x = 0; x < W; x++) {
      uint16_t a = (uint16_t)(u[x] + 1);
      a = a < far ? a : far;
      v[x] = f[x] ? 0 : a;
    }
  }
  for (int y = H - 2; y >= 0; y--) {
    uint16_t *v = vd + (int64_t)y * W;
    const uint16_t *u = v + W;
    for (int x = 0; x < W; x++) {
      uint16_t a = (uint16_t)(u[x] + 1);
      v[x] = v[x] < a ? v[x] : a;
    }
  }
  for (int x = 0; x < P; x++) row[x] = row[P + W + x] = FAR2;
  const float farOut = scale > 0 ? sqrtf((float)FAR2) * scale : (float)FAR2;
  for (int y = y0; y < y0 + h; y++) {
    const uint16_t *v = vd + (int64_t)y * W;
    float *o = out + (int64_t)(y - y0) * w;
    uint16_t *c = row + P;
    uint16_t vmin = far;
    for (int x = 0; x < W; x++) {
      c[x] = (uint16_t)(v[x] * v[x]);
      vmin = v[x] < vmin ? v[x] : vmin;
    }
    if (vmin > cap) {
      for (int x = 0; x < w; x++) o[x] = farOut;
      continue;
    }
    memcpy(acc, c, (size_t)W * sizeof(uint16_t));
    const int room = cap2 - (int)vmin * vmin;  // a column further than this cannot be within cap
    for (int dx = 1; dx <= cap && dx * dx <= room; dx++) {
      const uint16_t add = (uint16_t)(dx * dx);
      const uint16_t *a = c - dx, *b = c + dx;
      for (int x = 0; x < W; x++) {
        uint16_t m = a[x] < b[x] ? a[x] : b[x];
        m = (uint16_t)(m + add);
        acc[x] = acc[x] < m ? acc[x] : m;
      }
    }
    const uint16_t *ac = acc + x0;
    if (scale > 0) {
      for (int x = 0; x < w; x++) o[x] = ac[x] > cap2 ? farOut : sqrtf((float)ac[x]) * scale;
    } else {
      for (int x = 0; x < w; x++) o[x] = ac[x] > cap2 ? farOut : (float)ac[x];
    }
  }
  free(vd); free(row); free(acc);
}

// Squared distance to the nearest feature cell, exact up to `cap` cells, (cap + 1)^2 beyond.
void edtCap(const uint8_t *feat, int H, int W, int cap, float *out) {
  capCore(feat, H, W, cap, out, 0, 0, H, W, 0);
}

// Distance (cells * scale) from each cell of a window to the nearest copper that is not the
// searching net's, exact up to `cap` cells. occ: the ownership raster, layers x Hf x Wf; the
// window is rows I0..I1 and columns J0..J1 of layer `layer`, or of every layer at once
// (layer < 0: a through via). A cell is foreign copper when its owner is not 0 and not one
// of `own`. fine + fineMode: 1 counts only copper marked fine, 2 only copper not marked.
// The h x w part starting at (y0, x0) of the window is written. Returns 0 when the window
// holds no foreign copper at all (out is then left alone).
int foreignDist(const int16_t *occ, int layers, int Hf, int Wf, int layer, int I0, int J0, int I1,
                int J1, const int16_t *own, int nOwn, const uint8_t *fine, int fineMode, int cap,
                float scale, float *out, int y0, int x0, int h, int w) {
  const int H = I1 - I0, W = J1 - J0;
  const int64_t planeF = (int64_t)Hf * Wf;
  uint8_t *taken = (uint8_t *)calloc((size_t)H * W, 1);
  const int16_t o0 = nOwn > 0 ? own[0] : 0, o1 = nOwn > 1 ? own[1] : o0;
  int any = 0;
  for (int l = layer < 0 ? 0 : layer; l < (layer < 0 ? layers : layer + 1); l++) {
    for (int y = 0; y < H; y++) {
      const int16_t *r = occ + l * planeF + (int64_t)(I0 + y) * Wf + J0;
      const uint8_t *fr = fine ? fine + l * planeF + (int64_t)(I0 + y) * Wf + J0 : NULL;
      uint8_t *t = taken + (int64_t)y * W;
      uint8_t rowAny = 0;
      for (int x = 0; x < W; x++) {
        const int16_t v = r[x];
        uint8_t f = (uint8_t)(v != 0 && v != o0 && v != o1);
        if (f && nOwn > 2)
          for (int k = 2; k < nOwn; k++)
            if (v == own[k]) f = 0;
        if (fr) f &= (uint8_t)(fineMode == 1 ? fr[x] != 0 : fr[x] == 0);
        t[x] |= f;
        rowAny |= f;
      }
      any |= rowAny;
    }
  }
  if (any) capCore(taken, H, W, cap, out, y0, x0, h, w, scale);
  free(taken);
  return any;
}

// One layer of a search's cost raster, in one pass over the window. A cell is open when the
// track fits (dist >= rW, or >= rN inside a neck zone) and nothing keeps it out; its cost is
// the layer's multiplier plus history plus thermal-spoke cost, times the discounts and
// penalties that apply; a closed cell costs -1. dFix (negotiation): open is judged against
// fixed copper only, and cells that are open only because of that pay softMult. Optional
// rasters are NULL when they do not apply. Rasters with a stride are windows of whole-board
// arrays (the stride is the board's width).
void layerCost(int h, int w, const float *dAll, const float *dFix, float rW, float rN,
               const uint8_t *neck, const uint8_t *trackKeep, int64_t keepStride,
               const uint8_t *frontNear, const uint8_t *bodyKeep, int64_t bodyStride,
               const uint8_t *escape, const float *thermal, int64_t thermalStride, int thermalHard,
               const uint8_t *nearPad, float mult, const float *hist, int64_t histStride,
               const uint8_t *hugOwn, const uint8_t *hugOther, float attractMult, float hugMult,
               const uint8_t *pair, float pairMult, const uint8_t *inside, float corridorOut,
               float softMult, float *cost, uint8_t *wideOk) {
  for (int y = 0; y < h; y++) {
    const int64_t o = (int64_t)y * w;
    const uint8_t *tk = trackKeep + y * keepStride;
    const uint8_t *bk = bodyKeep ? bodyKeep + y * bodyStride : NULL;
    const float *th = thermal ? thermal + y * thermalStride : NULL;
    const float *hi = hist + y * histStride;
    for (int x = 0; x < w; x++) {
      const int64_t i = o + x;
      const int nk = neck && neck[i];
      const float d = dAll[i];
      int ok = d >= rW || (nk && d >= rN);
      int wide = d >= rW;
      int soft = 0;
      if (dFix) {
        const float f = dFix[i];
        const int okFix = f >= rW || (nk && f >= rN);
        soft = okFix && !ok;
        ok = okFix;
        wide = f >= rW;
      }
      wideOk[i] = (uint8_t)wide;
      if (tk[x]) ok = 0;
      if (frontNear && frontNear[i]) ok = 0;
      const int esc = escape[i];
      if (bk && bk[x] && !esc) ok = 0;
      if (th && thermalHard && th[x] > 0 && !nearPad[i]) ok = 0;
      if (!ok) {
        cost[i] = -1;
        continue;
      }
      float c = mult;
      c += hi[x];
      if (th) c += th[x];
      if (hugOwn) {
        if (hugOwn[i]) c *= attractMult;
        else if (hugOther[i]) c *= hugMult;
      }
      if (pair && pair[i]) c *= pairMult;
      if (inside && !inside[i] && !esc) c *= corridorOut;
      if (soft) c *= softMult;
      cost[i] = c;
    }
  }
}

// The smallest value above 0 in a (the cheapest free cell of a cost raster); 0 if there is none.
float minPositive(const float *a, int64_t n) {
  float m = INFINITY;
  for (int64_t i = 0; i < n; i++) {
    const float v = a[i] > 0 ? a[i] : INFINITY;
    m = v < m ? v : m;
  }
  return m == INFINITY ? 0 : m;
}
