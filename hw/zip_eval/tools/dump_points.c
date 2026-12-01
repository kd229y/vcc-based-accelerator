// Dump pc_sample(problems[i]) for every MBM problem as raw binary32 x,y,z per point (same cloud as the zip bench).
//   dump_points <out_dir>   -> <out_dir>/p<i>.bin
#include <stdio.h>
#include <stdlib.h>
#include "env.h"
#include "problems.h"
void fatal(const char *m) { fprintf(stderr, "%s\n", m); exit(2); }
int main(int argc, char **argv)
{
    if (argc != 2) { fprintf(stderr, "usage: dump_points <dir>\n"); return 1; }
    void *mem = malloc(1u << 27);
    char path[512];
    for (int i = 0; i < n_problems; ++i) {
        points_t raw;
        arena_init(mem, 1u << 27);
        pc_sample(&problems[i], &raw);
        snprintf(path, sizeof path, "%s/p%d.bin", argv[1], i);
        FILE *f = fopen(path, "wb");
        if (!f) fatal("open");
        for (uint32_t k = 0; k < raw.n; ++k) {
            float v[3] = {raw.x[k], raw.y[k], raw.z[k]};
            fwrite(v, sizeof v, 1, f);
        }
        fclose(f);
    }
    printf("%d problems\n", n_problems);
    return 0;
}
