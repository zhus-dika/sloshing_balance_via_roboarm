/* Independent free decay, BOX 100 x 70 x 100 mm, bottom at z=0.
   Fluent 3D double, transient, two-phase VOF, secondary phase = water.
   Compile this file alone. Initialization hook: box_init_x OR box_init_y.
   Execute At End: box_decay_log. A fresh run uses decay.csv or decay_NNN.csv.
   Optional: Execute On Demand -> box_start_segment logs CURRENT data in a
   new decay_segment*.csv. Only use after initialization or loading case+data.
   It cannot reconstruct earlier samples. Change no hooks during calculation.
   No moving mesh, no Simulink hooks. Set gravity separately in Fluent. */
#include "udf.h"
#include <math.h>
#include <stdio.h>
#if !RP_3D
#error This test requires a 3D solver.
#endif
#define BOX_RHO_W 998.2  /* kg/m^3, must equal the constant material density */
#define BOX_FILL 0.068
#define BOX_SLOPE 0.05240777928304121 /* tan(3 degrees) */
#if !RP_NODE
#include <errno.h>
#include <string.h>
#ifdef _WIN32
#include <direct.h>
#define box_getcwd _getcwd
#else
#include <unistd.h>
#define box_getcwd getcwd
#endif
#endif

#if !RP_HOST
/* Primitive of clamp(h-zmin,0,dz) for h-zmin = q. */
static double box_primitive(double q, double dz)
{
    if (q <= 0.0) return 0.0;
    if (q >= dz) return dz*(q-0.5*dz);
    return 0.5*q*q;
}
/* Exact average liquid fraction for a plane cutting an axis-aligned box. */
static double box_vof(double lo, double hi, double zlo, double zhi)
{
    const double p = BOX_FILL + BOX_SLOPE*lo - zlo;
    const double q = BOX_FILL + BOX_SLOPE*hi - zlo;
    const double dz = zhi-zlo;
    double a;
    if (p >= dz) return 1.0;
    if (q <= 0.0) return 0.0;
    a = (box_primitive(q,dz)-box_primitive(p,dz))/((q-p)*dz);
    return a < 0.0 ? 0.0 : (a > 1.0 ? 1.0 : a);
}
static void box_fill_cells(Domain *mix, int axis)
{
    Thread *tm, *tw;
    cell_t c;
    int n;
    thread_loop_c(tm, mix)
    {
        if (!FLUID_THREAD_P(tm)) continue;
        tw = THREAD_SUB_THREAD(tm,1);
        if (tw == NULL) continue;
        begin_c_loop(c,tm)
        {
            double lo=1.e10, hi=-1.e10, zlo=1.e10, zhi=-1.e10;
            c_node_loop(c,tm,n)
            {
                Node *nd = C_NODE(c,tm,n);
                double s = (axis == 0) ? NODE_X(nd) : NODE_Y(nd);
                double z = NODE_Z(nd);
                if (s < lo) lo=s;
                if (s > hi) hi=s;
                if (z < zlo) zlo=z;
                if (z > zhi) zhi=z;
            }
            if (hi>lo && zhi>zlo) C_VOF(c,tw) = box_vof(lo,hi,zlo,zhi);
        }
        end_c_loop(c,tm)
    }
}
#endif

#if !RP_NODE
/* The host creates each record exclusively. Keep the absolute pathname
   even when the working directory later changes. Close after each row. */
static char box_path[4352];
static long box_bytes = 0;
static double box_prev_time = -1.0;
static int box_logging = 0;

static void box_error(const char *action, int code)
{
    box_logging=-1;
    Message("\nBOX v2: %s failed, path=%s, errno=%d (%s). LOG OFF.\n",
            action,box_path,code,code ? strerror(code) : "no OS error code");
}

static FILE *box_create(int segment)
{
    char here[4096];
    const char *base = segment ? "decay_segment" : "decay";
    FILE *fp;
    int i, code;
    box_path[0]='\0';
    if (!box_getcwd(here,sizeof(here))) {
        code=errno;
        box_error("getcwd",code);
        return NULL;
    }
    for (i=0;i<=9999;i++) {
        if (i==0) snprintf(box_path,sizeof(box_path),"%s/%s.csv",here,base);
        else snprintf(box_path,sizeof(box_path),"%s/%s_%03d.csv",here,base,i);
        errno=0;
        fp=fopen(box_path,"wbx");
        if (fp!=NULL) return fp;
        code=errno;
        if (code!=EEXIST) {
            box_error("create",code);
            return NULL;
        }
    }
    box_error("no free name",EEXIST);
    return NULL;
}

/* mode 0: ordinary sample, 1: initial field, 2: new segment at current t */
static void box_row(int mode, double ts, double v, double sx, double sy, double sz)
{
    FILE *fp;
    int code=0;
    long pos;
    if (!mode && box_logging!=1) {
        if (!box_logging) {
            Message("\nBOX v2: log inactive. Initialize once or execute box_start_segment on existing data.\n");
            box_logging=-1;
        }
        return;
    }
    if (!(v>0.0) || !(ts>=-1.e-10) || (mode==1 && (fabs(ts)>1.e-10 || fabs(v-0.000476)>1.e-8))) {
        Message("\nBOX v2: check time, mesh and water phase. t=%g Vwater=%g. LOG OFF.\n",ts,v);
        box_logging=-1;
        return;
    }
    if (mode) {
        fp=box_create(mode==2);
        if (!fp) return;
    } else {
        if (fabs(ts-box_prev_time)<1.e-12) return;
        if (ts<box_prev_time) {
            Message("\nBOX v2: time moved backward. Start another segment. LOG OFF.\n");
            box_logging=-1;
            return;
        }
        fp=fopen(box_path,"r+b");
        if (!fp) { code=errno; box_error("reopen for append",code); return; }
        if (fseek(fp,0L,SEEK_END)!=0 || (pos=ftell(fp))<0) {
            code=errno;
            fclose(fp);
            box_error("seek",code);
            return;
        }
        if (pos!=box_bytes) {
            fclose(fp);
            Message("\nBOX v2: file length changed externally, %s. LOG OFF.\n",box_path);
            box_logging=-1;
            return;
        }
    }
    errno=0;
    if (mode && fprintf(fp,"time_s,mass_kg,cx_m,cy_m,cz_m\n")<0) code=errno ? errno : EIO;
    if (!code && fprintf(fp,"%.15g,%.16g,%.16g,%.16g,%.16g\n",
                         ts,BOX_RHO_W*v,sx/v,sy/v,sz/v)<0) code=errno ? errno : EIO;
    pos=ftell(fp);
    if (!code && pos<0) code=errno ? errno : EIO;
    if (fclose(fp)!=0 && !code) code=errno ? errno : EIO;
    if (code) { box_error("write or close",code); return; }
    box_bytes=pos;
    box_logging=1;
    box_prev_time=ts;
    if (mode) Message("\nBOX v2: t=%.10g s, m=%.9g kg, COM mm=(%.7g, %.7g, %.7g). Log: %s\n",
                      ts,BOX_RHO_W*v,1000.0*sx/v,1000.0*sy/v,1000.0*sz/v,box_path);
}
#endif

static void box_measure(Domain *mix, int init)
{
    real vw=0.0,sx=0.0,sy=0.0,sz=0.0;
    int ready=1;
#if !RP_HOST
    Thread *tm,*tw;
    cell_t c;
    real pos[ND_ND];
    if (init==2) ready=Data_Valid_P() ? 1 : 0;
#if RP_NODE
    if (init==2) ready=PRF_GILOW1(ready);
#endif
#endif
    if (init==2) {
        node_to_host_int_1(ready);
        if (!ready) {
#if !RP_NODE
            Message("\nBOX v2: initialize or read valid solution data first. No segment started.\n");
#endif
            return;
        }
    }
#if !RP_HOST
    thread_loop_c(tm,mix)
    {
        if (!FLUID_THREAD_P(tm)) continue;
        tw=THREAD_SUB_THREAD(tm,1);
        if (tw == NULL) continue;
        /* Owned cells only. Keep all phase fractions, including the interface. */
        begin_c_loop_int(c,tm)
        {
            real dv=C_VOF(c,tw)*C_VOLUME(c,tm);
            C_CENTROID(pos,c,tm);
            vw+=dv;
            sx+=pos[0]*dv;
            sy+=pos[1]*dv;
            sz+=pos[2]*dv;
        }
        end_c_loop_int(c,tm)
    }
#if RP_NODE
    vw=PRF_GRSUM1(vw);
    sx=PRF_GRSUM1(sx);
    sy=PRF_GRSUM1(sy);
    sz=PRF_GRSUM1(sz);
#endif
#endif
    node_to_host_real_4(vw,sx,sy,sz);
#if !RP_NODE
    box_row(init,(double)CURRENT_TIME,vw,sx,sy,sz);
#endif
}

DEFINE_INIT(box_init_x,domain)
{
#if !RP_HOST
    box_fill_cells(domain,0);
#endif
    box_measure(domain,1);
}

DEFINE_INIT(box_init_y,domain)
{
#if !RP_HOST
    box_fill_cells(domain,1);
#endif
    box_measure(domain,1);
}

DEFINE_EXECUTE_AT_END(box_decay_log)
{
    Domain *mix=NULL;
#if !RP_HOST
    mix=Get_Domain(1);
#endif
    box_measure(mix,0);
}

/* Read-only measurement of the current field. Does not re-patch the water. */
DEFINE_ON_DEMAND(box_start_segment)
{
    Domain *mix=NULL;
#if !RP_HOST
    mix=Get_Domain(1);
#endif
    box_measure(mix,2);
}
