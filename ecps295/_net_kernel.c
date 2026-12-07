/* C kernels of the cage-net detector (ecps295/ecps_net.py).
 *
 * The two hot stages of the detector -- the line integration (along_line) and the cell search (cells_along_rows) --
 * are numpy loops over many small arrays, which on the Orange Pi's A55 core cost 20 ms and 21 ms per frame, almost
 * all of it numpy's per-call overhead. The C versions below compute the same numbers, bit for bit: the same order of
 * operations, float32 arithmetic, no fused multiply-add (the build uses -ffp-contract=off).
 *
 * Built by ecps295/_net_c.py (gcc -O3 -funroll-loops -shared -fPIC -ffp-contract=off -fno-fast-math). The python code never calls
 * this file directly.
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ along_line
 *
 * mean of r over `length` pixels along near-vertical lines through each pixel, best of the slopes.
 *
 * r:    float32, H x W, C order
 * dx:   n_slopes * (2*half+1) shifts, one row per slope (computed in python, where round() is half to even)
 * out:  float32, H x W
 *
 * The numpy version pads r with zeros and adds the shifted rows one after the other (k = -half .. half) into an
 * accumulator; the best slope wins and the sum is divided by the number of rows. Same here, pixel by pixel: the
 * accumulator is a float32, the rows are added in the same order, the maximum is taken over the slopes and the sum
 * is divided by (2*half+1) in float32.
 */
void net_along_line(const float *restrict r, int32_t H, int32_t W, int32_t half, const int32_t *restrict dx,
                    int32_t n_slopes, float *restrict out)
{
    /* Row by row (2026-12-07): one output row is finished for all slopes while its row buffers stay in L1. Per pixel
     * the order of the float32 operations is the numpy one: per slope the rows k = -half .. half are added in turn to
     * a zeroed accumulator, the slopes are folded with numpy's maximum, then the division. Rows and columns outside
     * the frame are zeros in numpy: adding +0.0 to an accumulator that started at +0.0 changes nothing, so they are
     * skipped. The whole-frame version of the first C port ran 91 passes over the frame and was slower than numpy
     * on the A55. */
    const int32_t nk = 2 * half + 1;
    const float div = (float)nk;
    float *restrict acc = (float *)malloc((size_t)2 * W * sizeof(float));
    if (!acc) {
        for (int64_t i = 0; i < (int64_t)H * W; i++)
            out[i] = 0.0f;
        return;
    }
    float *restrict best = acc + W;
    /* a finite input gives finite sums: the slope maximum then needs no NaN test and vectorizes (ties keep the
     * earlier value, as numpy's maximum does) */
    int finite = 1;
    for (int64_t i = 0; i < (int64_t)H * W; i++)
        finite &= isfinite(r[i]) ? 1 : 0;
    for (int32_t y = 0; y < H; y++) {
        for (int32_t x = 0; x < W; x++)
            best[x] = 0.0f;
        for (int32_t s = 0; s < n_slopes; s++) {
            const int32_t *d = dx + (size_t)s * nk;
            for (int32_t x = 0; x < W; x++)
                acc[x] = 0.0f;
            for (int32_t k = -half; k <= half; k++) {
                const int32_t yy = y + k;
                if (yy < 0 || yy >= H)
                    continue;
                const int32_t dxs = d[k + half];
                const int32_t x0 = dxs < 0 ? -dxs : 0;
                const int32_t x1 = (W - dxs) < W ? (W - dxs) : W;
                const float *restrict src = r + (size_t)yy * W + dxs;
                for (int32_t x = x0; x < x1; x++)
                    acc[x] += src[x];
            }
            if (finite) {
                for (int32_t x = 0; x < W; x++)
                    best[x] = acc[x] > best[x] ? acc[x] : best[x];
                continue;
            }
            for (int32_t x = 0; x < W; x++) {  /* numpy maximum: NaN propagates */
                const float ac = acc[x];
                float mx = best[x];
                if (ac > mx)
                    mx = ac;
                if (isnan(ac) || isnan(mx))
                    mx = ac + mx;
                best[x] = mx;
            }
        }
        float *restrict o = out + (size_t)y * W;
        for (int32_t x = 0; x < W; x++)
            o[x] = best[x] / div;
    }
    free(acc);
}

/* ------------------------------------------------------------------ thin_dark
 *
 * contrast of thin dark vertical lines: how much darker a pixel is than both pixels w to its left and right.
 * The borders repeat the edge pixel (numpy pads with mode="edge").
 */
void net_thin_dark(const float *g, int32_t H, int32_t W, int32_t w, float *out)
{
    for (int32_t y = 0; y < H; y++) {
        const float *row = g + (size_t)y * W;
        float *o = out + (size_t)y * W;
        for (int32_t x = 0; x < W; x++) {
            int32_t xl = x - w, xr = x + w;
            if (xl < 0)
                xl = 0;
            if (xr > W - 1)
                xr = W - 1;
            const float l = row[xl], r = row[xr];
            const float mn = l < r ? l : r;
            const float d = mn - row[x];
            o[x] = d > 0.0f ? d : 0.0f;
        }
    }
}

/* ------------------------------------------------------------------ box median
 *
 * median of every b x b block of a, expanded back to the size of a (the edge blocks repeat the last full block).
 * numpy's median of an even number of values is the mean of the two middle ones, computed in float32: the sum of
 * the two float32 values, divided by two.
 */
/* the k-th smallest of a[0..n-1] (0 based), in place: a Hoare partition, as numpy's partition does */
static void net_select(float *a, int32_t n, int32_t k)
{
    int32_t lo = 0, hi = n - 1;
    while (lo < hi) {
        const int32_t mid = lo + (hi - lo) / 2;
        const float x = a[lo], y = a[mid], z = a[hi];
        float p;  /* the median of the three */
        if (x < y)
            p = (y < z) ? y : ((x < z) ? z : x);
        else
            p = (x < z) ? x : ((y < z) ? z : y);
        int32_t i = lo, j = hi;
        while (i <= j) {
            while (a[i] < p)
                i++;
            while (a[j] > p)
                j--;
            if (i <= j) {
                const float t = a[i];
                a[i] = a[j];
                a[j] = t;
                i++;
                j--;
            }
        }
        if (k <= j)
            hi = j;
        else if (k >= i)
            lo = i;
        else
            return;
    }
}

void net_box_median(const float *a, int32_t H, int32_t W, int32_t b, float *out)
{
    int32_t hb = H / b, wb = W / b;
    if (hb < 1)
        hb = 1;
    if (wb < 1)
        wb = 1;
    const int32_t nb = b * b;
    float *vals = (float *)malloc((size_t)nb * sizeof(float));
    float *med = (float *)malloc((size_t)hb * wb * sizeof(float));
    if (!vals || !med) {
        free(vals);
        free(med);
        return;
    }
    for (int32_t by = 0; by < hb; by++) {
        for (int32_t bx = 0; bx < wb; bx++) {
            int32_t i = 0;
            for (int32_t y = 0; y < b; y++) {
                const float *row = a + (size_t)(by * b + y) * W + (size_t)bx * b;
                for (int32_t x = 0; x < b; x++)
                    vals[i++] = row[x];
            }
            net_select(vals, nb, nb / 2 - 1);  /* the smaller of the two middle values */
            const float lo = vals[nb / 2 - 1];
            float hi = vals[nb / 2];
            for (int32_t j = nb / 2 + 1; j < nb; j++)
                if (vals[j] < hi)
                    hi = vals[j];
            const float s = lo + hi;             /* float32 sum, as numpy's mean does */
            med[by * wb + bx] = s / 2.0f;       /* float32 division */
        }
    }
    for (int32_t y = 0; y < H; y++) {
        int32_t by = y / b;
        if (by > hb - 1)
            by = hb - 1;
        for (int32_t x = 0; x < W; x++) {
            int32_t bx = x / b;
            if (bx > wb - 1)
                bx = wb - 1;
            out[(size_t)y * W + x] = med[by * wb + bx];
        }
    }
    free(vals);
    free(med);
}

/* ------------------------------------------------------------------ cells_along_rows
 *
 * m: mask of vertical strands (uint8, H x W). Per pixel: the width of its cell (the distance between the strands
 * left and right of it, 0 = none) and how many cells of a similar width stand side by side there, itself included
 * (two looked at on each side).
 * w_out: int32, H x W; n_out: int8, H x W
 *
 * The numpy version marks the first pixel of every strand, takes the last mark on the left and the first on the
 * right (xl, xr), and compares the widths with similar (in float64, as numpy does for int32 arrays): a <= similar*b
 * and b <= similar*a, both widths above zero.
 */
static inline int net_sim(double similar, int32_t a, int32_t b)
{
    if (a <= 0 || b <= 0)
        return 0;
    const double fa = (double)a, fb = (double)b;
    return (fa <= similar * fb) && (fb <= similar * fa);
}

void net_cells_along_rows(const uint8_t *m, int32_t H, int32_t W, double similar, int32_t *w_out, int8_t *n_out)
{
    int32_t *xl = (int32_t *)malloc((size_t)W * sizeof(int32_t));
    int32_t *xr = (int32_t *)malloc((size_t)W * sizeof(int32_t));
    int32_t *il = (int32_t *)malloc((size_t)W * sizeof(int32_t));
    int32_t *ir = (int32_t *)malloc((size_t)W * sizeof(int32_t));
    int32_t *wl = (int32_t *)malloc((size_t)W * sizeof(int32_t));
    int32_t *wr = (int32_t *)malloc((size_t)W * sizeof(int32_t));
    if (!xl || !xr || !il || !ir || !wl || !wr) {
        free(xl); free(xr); free(il); free(ir); free(wl); free(wr);
        return;
    }
    for (int32_t y = 0; y < H; y++) {
        const uint8_t *row = m + (size_t)y * W;
        int32_t *w = w_out + (size_t)y * W;
        int8_t *n = n_out + (size_t)y * W;
        int32_t last = -1;
        for (int32_t x = 0; x < W; x++) {  /* one mark per strand and row */
            if (row[x] && !(x > 0 && row[x - 1]))
                last = x;
            xl[x] = last;
        }
        int32_t nxt = 1000000;
        for (int32_t x = W - 1; x >= 0; x--) {
            if (row[x] && !(x > 0 && row[x - 1]))
                nxt = x;
            xr[x] = nxt;
        }
        for (int32_t x = 0; x < W; x++) {  /* the width of the cell of every pixel */
            const int32_t ok = (xl[x] >= 0) && (xr[x] < W) && (xr[x] > xl[x]);
            w[x] = ok ? (xr[x] - xl[x]) : 0;
        }
        for (int32_t x = 0; x < W; x++) {  /* the width of the neighbouring cells (the whole row is known now) */
            const int32_t ok = (xl[x] >= 0) && (xr[x] < W) && (xr[x] > xl[x]);
            int32_t a = xl[x] - 1, b2 = xr[x] + 1;
            if (a < 0)
                a = 0;
            if (a > W - 1)
                a = W - 1;
            if (b2 < 0)
                b2 = 0;
            if (b2 > W - 1)
                b2 = W - 1;
            il[x] = a;
            ir[x] = b2;
            wl[x] = (ok && xl[x] >= 1) ? w[il[x]] : 0;
            wr[x] = (ok && xr[x] + 1 < W) ? w[ir[x]] : 0;
        }
        for (int32_t x = 0; x < W; x++) {
            const int32_t l1 = net_sim(similar, w[x], wl[x]);
            const int32_t r1 = net_sim(similar, w[x], wr[x]);
            const int32_t l2 = l1 && net_sim(similar, wl[x], l1 ? wl[il[x]] : 0);
            const int32_t r2 = r1 && net_sim(similar, wr[x], r1 ? wr[ir[x]] : 0);
            const int32_t cnt = 1 + l1 + l2 + r1 + r2;
            n[x] = (w[x] > 0) ? (int8_t)cnt : (int8_t)0;
        }
    }
    free(xl); free(xr); free(il); free(ir); free(wl); free(wr);
}
