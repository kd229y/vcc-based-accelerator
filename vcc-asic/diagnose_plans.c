// Offline only. Use the same FK, CSE and fixed-point planner as the RTL reference.
#include "fx_ref.c"

void panda_pose(int i, short *sg) {
    for (int j=0;j<7;j++) {
        sg[j]=fx_q_from_float(problems[i].start[j]);
        sg[j+7]=fx_q_from_float(problems[i].goal[j]);
    }
}

int load_cloud(const void *input, int count, int packed) {
    float *a=malloc(3*count*sizeof(float));
    if (!a) return -1;
    fx_pose_init(FX_DELTA_FK_MM * 1e-3,0,ref_cse);
    for (int i=0;i<count;i++) {
        for (int j=0;j<3;j++) {
            if (packed) {
                uint64_t word;
                memcpy(&word,(const char*)input+i*8,8);
                a[count*j+i]=((int)((word>>(16*j))&65535)+fx_w_min)/16384.0f;
            } else memcpy(a+count*j+i,(const char*)input+12*i+4*j,4);
        }
    }
    int n=packed ? count : vcc_cull_radial(a,a+count,a+2*count,count);
    fx_env_build(a,a+count,a+2*count,n,fx_w_min,&ref_env);
    free(a);
    if (!ref_env.valid || ref_env.err) return -2;
    if (packed) {
        if (ref_env.n_pts != count) return -3;
        for (int i=0;i<count;i++) {
            uint64_t word;
            memcpy(&word,(const char*)input+i*8,8);
            if (word != ((uint64_t)ref_env.px[i] | ((uint64_t)ref_env.py[i]<<16)
                     | ((uint64_t)ref_env.pz[i]<<32))) return -4;
        }
    }
    return ref_env.n_pts;
}

// Signed distance to the nearest fine-sphere collision threshold (mm).
double inspect_pose(const short *q, int *details) {
    int32_t centers[FX_N_SPHERES][3];
    fx_fk_ws(q,centers);
    details[0]=fx_self_ok(centers);
    details[1]=fx_env_ok(centers);
    double margin=1e9;
    for (int s=0;s<FX_N_SPHERES-FX_N_OUTER;s++) {
        int64_t best=INT64_MAX;
        int idx=-1;
        for (int i=0;i<ref_env.n_pts;i++) {
            int64_t x=centers[s][0]-ref_env.px[i], y=centers[s][1]-ref_env.py[i],
                    z=centers[s][2]-ref_env.pz[i];
            int64_t d=x*x+y*y+z*z;
            if (d<best) { best=d; idx=i; }
        }
        double gap=(sqrt((double)best)-fx_rq[s])*1000.0/16384;
        if (idx>=0 && gap<margin) {
            margin=gap;
            details[2]=s;
            details[3]=ref_env.px[idx]; details[4]=ref_env.py[idx]; details[5]=ref_env.pz[idx];
        }
    }
    return margin;
}

int try_plan(short *sg, int seed, int limit, int *stats) {
    fx_settings_t settings;
    fx_result_t result;
    fx_default_settings(&settings);
    settings.seed=seed;
    settings.max_iterations=limit;
    fx_solve(sg,sg+7,&settings,fx_pose_ok,&result);
    stats[0]=result.iterations; stats[1]=result.size_start; stats[2]=result.size_goal;
    stats[3]=result.dd_rejects; stats[4]=result.path_len;
    return result.status;
}
