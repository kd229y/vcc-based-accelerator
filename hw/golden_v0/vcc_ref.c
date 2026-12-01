#include <math.h>
#include <string.h>
#include "vcc_ref.h"

uint32_t vcc_cull_radial(float *x, float *y, float *z, uint32_t n)
{
    uint32_t m = 0;
    for (uint32_t i = 0; i < n; ++i) {
        int keep = 1;
        if (isfinite(x[i]) && isfinite(y[i]) && isfinite(z[i])) {
            double vx = floor((double)x[i] * 16384.0), vy = floor((double)y[i] * 16384.0),
                   vz = floor((double)z[i] * 16384.0);           // exact: power-of-two scale
            keep = vx * vx + vy * vy + vz * vz < (double)VCC_R2;  // exact in double (< 2^53)
        }
        if (keep) { x[m] = x[i]; y[m] = y[i]; z[m] = z[i]; ++m; }
    }
    return m;
}

void vcc_pc_sample(const problem_t *p, points_t *out)
{
    pc_sample(p, out);
    out->n = vcc_cull_radial(out->x, out->y, out->z, out->n);
}

void vcc_bank_counts(const float *x, const float *y, const float *z, uint32_t n, int nb, uint32_t pts[4],
                     uint32_t cells[4])
{
    static unsigned char seen[128 * 128 * 128], qseen[8000];
    memset(seen, 0, sizeof seen);
    memset(qseen, 0, sizeof qseen);
    for (int b = 0; b < 4; ++b) pts[b] = cells[b] = 0;
    for (uint32_t i = 0; i < n; ++i) {
        if (!(isfinite(x[i]) && isfinite(y[i]) && isfinite(z[i]))) continue;
        int q[3];
        const float *p[3] = {&x[i], &y[i], &z[i]};
        for (int a = 0; a < 3; ++a) q[a] = (int)floor((double)*p[a] * 16384.0) + 19497;   /* inside the cube */
        int b = (q[0] >> 11) % nb;
        int f = ((q[2] >> 9) * 128 + (q[1] >> 9)) * 128 + (q[0] >> 9);
        int qc = ((q[2] >> 11) * 20 + (q[1] >> 11)) * 20 + (q[0] >> 11);
        if (!seen[f]) { seen[f] = 1; ++pts[b]; }
        if (!qseen[qc]) { qseen[qc] = 1; ++cells[b]; }
    }
}

int vcc_over_capacity(const float *x, const float *y, const float *z, uint32_t n, uint32_t n_pts,
                      uint32_t n_cells, int nb)
{
    uint32_t bp[4], bc[4];
    if (n_pts > VCC_MAXPTS || n_cells > VCC_MAXCELLS) return 1;
    vcc_bank_counts(x, y, z, n, nb, bp, bc);
    for (int b = 0; b < nb; ++b)
        if (bp[b] > (nb == 4 ? VCC_BANKMAX4 : VCC_BANKMAX) || bc[b] > VCC_MAXCELLS / nb) return 1;
    return 0;
}
