// Reference-model changes of our build engine relative to PLE-CSE's fx_env_build (used by every golden tool):
//   radial cull: a point is kept only if vx^2 + vy^2 + vz^2 < 19497^2, v = floor(p * 2^14)
//   (1.19 m around the robot base, VCC CenterVox); the rest of fx_env_build is unchanged.
#ifndef VCC_REF_H
#define VCC_REF_H
#include <stdint.h>
#include "env.h"
#include "problems.h"
#define VCC_R2 (19497LL * 19497LL)
#define VCC_MAXPTS 10240        // kept points per environment (hash 12288 slots, PTS depth)
#define VCC_MAXCELLS 1024       // occupied query cells (CELL depth)
#define VCC_BANKMAX 5632        // 2 banks: kept points of one hash bank (bank = x mod 2 of the query cell)
#define VCC_BANKMAX4 3584       // 4 banks: kept points of one hash bank (bank = x mod 4)
// Compacts the cloud in place (keeps order); returns the new count. Non-finite points are kept (fx rejects them).
uint32_t vcc_cull_radial(float *x, float *y, float *z, uint32_t n);
// Kept points (occupied fine cells) and occupied query cells per hash bank (bank = x mod nb of the query
// cell, nb = 2 or 4) of a culled cloud (finite points only).
void vcc_bank_counts(const float *x, const float *y, const float *z, uint32_t n, int nb, uint32_t pts[4],
                     uint32_t cells[4]);
// 1 if the cloud exceeds the capacity of the nb-bank build engine (total, per bank points, per bank cells).
int vcc_over_capacity(const float *x, const float *y, const float *z, uint32_t n, uint32_t n_pts,
                      uint32_t n_cells, int nb);
// pc_sample followed by the radial cull (fx_ref.c is compiled with -Dpc_sample=vcc_pc_sample)
void vcc_pc_sample(const problem_t *p, points_t *out);
#endif
