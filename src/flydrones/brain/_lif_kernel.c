/* C kernel for LIFNetwork.run() (see lif.py), bit-identical to the numpy step().
 *
 * Every float operation below mirrors one numpy operation of LIFNetwork.step() /
 * _propagate(), in the same precision and the same order:
 *   - elementwise float32 ops are done for every neuron, like the numpy vector ops
 *     (this keeps even the sign of zero identical);
 *   - sparse propagation = np.bincount(weights=...): float64 accumulation in spike
 *     order then csc order, cast to float32, then a float32 add into the delay buffer;
 *   - dense propagation = scipy csc_matvec on float32 raw counts (float32 accumulator,
 *     column by column, Yx[i] += Ax[ii] * Xx[j]), then * float32(w_syn).
 *
 * Build with -ffp-contract=off -fno-fast-math: a fused multiply-add would change results.
 * Plain C99, no dependencies.
 */
#include <stdint.h>
#include <string.h>

#if defined(_WIN32)
#define LIF_EXPORT __declspec(dllexport)
#else
#define LIF_EXPORT __attribute__((visibility("default")))
#endif

#ifdef __clang__
#pragma clang fp contract(off)
#endif

LIF_EXPORT int lif_kernel_version(void) { return 1; }

/* Runs up to `steps` steps. Before each step it checks that spk_flat has room for n more
 * spikes (the worst case of one step); if not it stops at that step boundary. Returns the
 * number of steps done; *nflat_out = number of spikes written to spk_flat. */
LIF_EXPORT int64_t lif_run(
    int64_t n, int64_t steps, int64_t delay_steps, int64_t ref_steps,
    int64_t *t_io, double *t_ms_io, double dt_ms,
    float *v, float *g, float *buf, float *tmp, const float *bias, int32_t *ref_left,
    float v_rest, float v_reset, float v_th, float k_v, float decay_g,
    const int64_t *indptr, const int64_t *indices, const float *data_raw, const float *data_ws,
    int64_t nnz, float w_syn,
    int64_t n_in, const int64_t *in_idx, const float *in_rate, float dt_s, float amp,
    const float *uniforms,
    double *acc, float *dense_x, float *dense_y,
    int32_t *counts, int32_t *spk_flat, int64_t spk_cap, int32_t *step_nspk, double *step_t,
    int64_t *syn_events_io, int64_t *nflat_out)
{
    int64_t t = *t_io;
    double t_ms = *t_ms_io;
    int64_t nflat = 0;
    int64_t syn_events = *syn_events_io;
    const double dense_limit = 0.25 * (double)nnz;

    int64_t s = 0;
    for (; s < steps; s++) {
        if (spk_cap - nflat < n) break;
        const int64_t slot = t % delay_steps;
        float *arr = buf + slot * n;

        /* g += arriving; arriving.fill(0) */
        for (int64_t i = 0; i < n; i++) {
            g[i] = g[i] + arr[i];
            arr[i] = 0.0f;
        }

        /* Poisson input: rand < rate * float32(dt/1000); np.add.at sequential in index order */
        if (n_in > 0) {
            const float *u = uniforms + s * n_in;
            for (int64_t k = 0; k < n_in; k++) {
                const float thr = in_rate[k] * dt_s;
                if (u[k] < thr) {
                    const int64_t j = in_idx[k];
                    g[j] = g[j] + amp;
                }
            }
        }

        /* tmp = (v_rest - v) + g + bias, * k_v; v += tmp; g *= decay_g;
         * refractory neurons: v = v_reset, g keeps its pre-decay value, counter - 1;
         * spike when v > v_th: v = v_reset, g = 0, refractory for ref_steps. */
        int64_t nspk = 0;
        int32_t *spk = spk_flat + nflat;
        for (int64_t i = 0; i < n; i++) {
            float x = v_rest - v[i];
            x = x + g[i];
            x = x + bias[i];
            x = x * k_v;
            tmp[i] = x;
            if (ref_left[i] > 0) {
                v[i] = v_reset;
                ref_left[i] -= 1;
            } else {
                const float vn = v[i] + x;
                v[i] = vn;
                g[i] = g[i] * decay_g;
                if (vn > v_th) {
                    spk[nspk++] = (int32_t)i;
                    v[i] = v_reset;
                    g[i] = 0.0f;
                    ref_left[i] = (int32_t)ref_steps;
                    counts[i] += 1;
                }
            }
        }

        if (nspk > 0) {
            int64_t total = 0;
            for (int64_t a = 0; a < nspk; a++) total += indptr[spk[a] + 1] - indptr[spk[a]];
            if (total > 0) {
                syn_events += total;
                if ((double)total > dense_limit) {
                    /* (W @ s) with s[spk] = 1: scipy csc_matvec, float32 accumulator */
                    memset(dense_x, 0, (size_t)n * sizeof(float));
                    memset(dense_y, 0, (size_t)n * sizeof(float));
                    for (int64_t a = 0; a < nspk; a++) dense_x[spk[a]] = 1.0f;
                    for (int64_t j = 0; j < n; j++) {
                        const float xj = dense_x[j];
                        for (int64_t ii = indptr[j]; ii < indptr[j + 1]; ii++) {
                            const int64_t r = indices[ii];
                            const float prod = data_raw[ii] * xj;
                            dense_y[r] = dense_y[r] + prod;
                        }
                    }
                    for (int64_t i = 0; i < n; i++) {
                        const float o = dense_y[i] * w_syn;
                        arr[i] = arr[i] + o;
                    }
                } else {
                    /* np.bincount(indices[offs], weights=data_ws[offs]): float64, spike then csc order */
                    memset(acc, 0, (size_t)n * sizeof(double));
                    for (int64_t a = 0; a < nspk; a++) {
                        const int64_t j = spk[a];
                        for (int64_t ii = indptr[j]; ii < indptr[j + 1]; ii++) {
                            const int64_t r = indices[ii];
                            acc[r] = acc[r] + (double)data_ws[ii];
                        }
                    }
                    for (int64_t i = 0; i < n; i++) {
                        const float o = (float)acc[i];
                        arr[i] = arr[i] + o;
                    }
                }
            }
        }

        nflat += nspk;
        t += 1;
        t_ms = t_ms + dt_ms;
        step_nspk[s] = (int32_t)nspk;
        step_t[s] = t_ms;
    }

    *t_io = t;
    *t_ms_io = t_ms;
    *syn_events_io = syn_events;
    *nflat_out = nflat;
    return s;
}
