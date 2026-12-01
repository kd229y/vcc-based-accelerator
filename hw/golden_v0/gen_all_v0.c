// Golden data of every MBM problem for the board regression (our reference: radial cull + fx_env_build,
// planning = fx_ref_solve on that environment).
//   gen_all_v0 <seed> <max_iter> <out_dir> [first last]
// Writes <out_dir>/plan/p<i>.txt (gen_plan_v0 layout) and <out_dir>/meta/p<i>.txt ("n_raw kept cells").
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "env.h"
#include "problems.h"
#include "fx.h"
#include "fx_pose.h"
#include "fx_env.h"
#include "vcc_ref.h"
int fx_ref_env_load(int i, int flat);
int fx_ref_solve(int i, int seed, int max_iter, int range_h, int *stats, short *sg, int *shift, short *path);
static fx_env_t e;
int main(int argc, char **argv)
{
    if (argc != 4 && argc != 6) { fprintf(stderr, "usage: gen_all_v0 <seed> <max_iter> <dir> [first last]\n"); return 1; }
    int seed = atoi(argv[1]), it = atoi(argv[2]);
    int first = argc == 6 ? atoi(argv[4]) : 0, last = argc == 6 ? atoi(argv[5]) : n_problems - 1;
    void *mem = malloc(1u << 27);
    char path[1024];
    for (int i = first; i <= last; ++i) {
        points_t raw;
        arena_init(mem, 1u << 27);
        fx_pose_init(FX_DELTA_FK_MM * 1e-3, 0, 0);
        pc_sample(&problems[i], &raw);
        uint32_t n = raw.n;
        uint32_t m = vcc_cull_radial(raw.x, raw.y, raw.z, raw.n);      // arena copy, compacted in place
        fx_env_build(raw.x, raw.y, raw.z, m, fx_w_min, &e);
        snprintf(path, sizeof path, "%s/meta/p%d.txt", argv[3], i);
        FILE *f = fopen(path, "w");
        if (!f) { perror(path); return 2; }
        fprintf(f, "%u %u %u\n", n, e.n_pts, e.n_cells);
        fclose(f);
        int st[8], sh[7]; short sg[14], pth[448];
        if (fx_ref_env_load(i, 0) < 0) { fprintf(stderr, "env load failed %d\n", i); return 2; }
        fx_ref_solve(i, seed, it, 1 << 24, st, sg, sh, pth);
        snprintf(path, sizeof path, "%s/plan/p%d.txt", argv[3], i);
        f = fopen(path, "w");
        for (int k = 0; k < 14; ++k) fprintf(f, "%d\n", sg[k]);
        for (int k = 0; k < 7; ++k) fprintf(f, "%d\n", sh[k]);
        for (int k = 0; k < 8; ++k) fprintf(f, "%d\n", st[k]);
        for (int k = 0; k < st[7] * 7; ++k) fprintf(f, "%d\n", pth[k]);
        fclose(f);
        if (i % 50 == 0) { printf("p%d done\n", i); fflush(stdout); }
    }
    return 0;
}
