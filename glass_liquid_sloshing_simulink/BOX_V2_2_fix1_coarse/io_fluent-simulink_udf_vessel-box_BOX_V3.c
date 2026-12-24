/* BOX_V2_2 — 2026-11-13. Closed rigid rectangular vessel, 3D double precision.
 * Based on the supplied BOX_V2_1. See README_RU.md for assumptions and checks.
 * Changes: explicit operating density; measured wall axes without pose fallback;
 * fatal geometry faults; richer diagnostics and consistent 30-field decoding.
 * Hooks unchanged: cup_ext, read_pose_from_simulink, write_props_to_simulink.
 * Fields 4-6 remain LIQUID COM; use decode_feed_box_v2_2.m for GVM with a shell.
 * Compile this C source with box_case_config.h in the same working directory.
 * Math and synthetic-log tests are supplied; Fluent SDK/solver not run here.
 */
#include "udf.h"
#include "sg.h"
#include "mem.h"
#include "box_case_config.h"

#include <sys/stat.h>
#include <unistd.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <errno.h>
#include <stdlib.h>
#include <time.h>

/* ----------- настройки/пути ---------- */
#ifndef UDF_EXCHANGE_STEPS
#define UDF_EXCHANGE_STEPS 20
#endif
#define SKIP UDF_EXCHANGE_STEPS
#define MAX_ATTEMPTS   1000
#define WAIT_US        200000   /* 0.2 s; MAX_ATTEMPTS=1000 -> about 2000 s */

#define DEFAULT_FLAG_IN        "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/rlKinova_marsRover_fluent_via_files/data/work_dir/pose.ok"
#define DEFAULT_POSE_IN        "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/rlKinova_marsRover_fluent_via_files/data/work_dir/pose.dat"
#define DEFAULT_FLAG_OUT       "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/rlKinova_marsRover_fluent_via_files/data/work_dir/feed.ok"
#define DEFAULT_FEED_OUT       "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/rlKinova_marsRover_fluent_via_files/data/work_dir/feed.dat"
#define DEFAULT_RESET_UDF_FLAG "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/glass_liquid_sloshing_simulink/BOX_V2_2_fix1_coarse/reset/reset_udf.ok"
#define DEFAULT_RESET_CASE_FLAG "/home/dika/Documents/liquid_sloshing/sloshing_balance_via_roboarm/glass_liquid_sloshing_simulink/BOX_V2_2_fix1_coarse/reset/reset_case.ok"

/* ENV override:
 * UDF_FLAG_IN, UDF_POSE_IN, UDF_FLAG_OUT, UDF_FEED_OUT,
 * UDF_RESET_UDF_FLAG, UDF_RESET_CASE_FLAG, UDF_DIAG_OUT, UDF_DIAG_ENABLE
 */
static const char* resolve_path_env(const char *env_key, const char *fallback)
{
    const char *s = getenv(env_key);
    return (s && s[0] != '\0') ? s : fallback;
}

/* Mesh work and collectives must not run on the Fluent host process.
 * In serial the single process also owns all filesystem operations. */
#if RP_NODE
# define UDF_IO_NODE_P I_AM_NODE_ZERO_P
# define UDF_GSUM(x) PRF_GRSUM1(x)
# define UDF_GMIN(x) PRF_GRLOW1(x)
# define UDF_GMAX(x) PRF_GRHIGH1(x)
# define UDF_BCAST_INT(p,n) PRF_BCAST_INT(p,n,0)
# define UDF_BCAST_REAL(p,n) PRF_BCAST_REAL(p,n,0)
#else
# define UDF_IO_NODE_P 1
# define UDF_GSUM(x) (x)
# define UDF_GMIN(x) (x)
# define UDF_GMAX(x) (x)
# define UDF_BCAST_INT(p,n) ((void)0)
# define UDF_BCAST_REAL(p,n) ((void)0)
#endif

#define TIME_EPS 1.0e-12
#define UDF_PATH_CAP 4096
#if !RP_3D
# error M16_FRAME_GUARD_V2 requires a 3D Fluent solver.
#endif

/* ----------- геометрия/материал ---------- */
#define ZONE_VESSEL_LIQ    2      /* BOX_V1: cell zone "fluid" of vessel_box_*.msh (was 16) */
#define WATER_PHASE_IDX    1
#define VOF_THR        1.0e-3
#ifndef RHO_W
#define RHO_W 998.2
#endif
/* BOX_V2_1: vessel shell in feed.dat fields 2 and 7-12 (m_tot, I_tot).
 * 0 (default): the feed carries liquid only; model shell mass separately if needed.
 *   m_tot = m_liq, I_tot = liquid about its COM. A separate shell is NOT verified here.
 * 1: the GVM block stands for shell + liquid. Define SHELL_M (kg), SHELL_IXX/IYY/IZZ
 *   (kg*m^2 about the shell COM, vessel axes) and SHELL_COM_Z (m above the inner
 *   bottom), e.g. from the derived mass properties of the Brick Solid in Simscape.
 * The old values (0.035 kg; 1.2e-3, 1.2e-3, 2.3e-3 kg*m^2) were from the old vessel
 * and inconsistent (radius of gyration 0.19-0.26 m for 35 g). */
#ifndef UDF_SHELL_IN_FEED
#define UDF_SHELL_IN_FEED 0
#endif
#if UDF_SHELL_IN_FEED
# if !defined(SHELL_M) || !defined(SHELL_IXX) || !defined(SHELL_IYY) || !defined(SHELL_IZZ) || !defined(SHELL_COM_Z)
#  error "UDF_SHELL_IN_FEED 1: define SHELL_M, SHELL_IXX, SHELL_IYY, SHELL_IZZ, SHELL_COM_Z (box shell)"
# endif
# define M_VESSEL     (SHELL_M)
# define I_VES_XX     (SHELL_IXX)
# define I_VES_YY     (SHELL_IYY)
# define I_VES_ZZ     (SHELL_IZZ)
# define VESSEL_COM_Z (SHELL_COM_Z)
#else
# define M_VESSEL     0.0
# define I_VES_XX     0.0
# define I_VES_YY     0.0
# define I_VES_ZZ     0.0
# define VESSEL_COM_Z 0.0
#endif
/* численный порог, чтобы гасить шум */
#define FLOW_EPS   1e-12

/* если STL не в своём CoM — задать смещение локального COM сосуда */
static const real vessel_offset[3] = {0.0, 0.0, VESSEL_COM_Z};   /* BOX_V2_1: shell COM */

/* Coordinates of the SAME GVM datum in the original/golden Fluent mesh.
 * Default inherited from the submitted FRAMEFIX; verify with the geometry.
 * Initial body axes must coincide with Fluent axes for this version. */
static const real P_GOLDEN[3] = {0.0, 0.0, 0.0};
/* Mars gravity in Simulink World axes; used only to report required case g. */
static const real GRAVITY_WORLD[3] = {0.0, 0.0, -3.71};

/* Gravity in Fluent for each episode.
 * 0 = print the required vector only, 1 = compare with Fluent's gravity and
 * warn, 2 = set Fluent's gravity (M_gravity) to R(Q0)^T * GRAVITY_WORLD.
 * Modes 1-2 use Fluent's internal M_gravity; if Build fails on it, set 0. */
#ifndef UDF_GRAVITY_MODE
#define UDF_GRAVITY_MODE   2
#endif
#define GRAVITY_TOL_DEG    0.5
#define UDF_RAD2DEG        57.29577951308232

/* BOX_V1: volume centroid of the cavity in vessel/GVM axes. For
 * vessel_box_mesh.py it is (0, 0, z0 + H/2); default box: z0 = 0, H = 0.1 m. */
static const real MESH_CENTER_B[3] = {0.0, 0.0, 0.05};
#define MESH_CHECK_TOL     5.0e-3   /* m: warning, cavity centroid off its place */
#define MESH_FIRST_TOL     1.0e-4   /* m: at the first output (mesh still at golden) */

/* Report liquid COM relative to measured walls. Required in BOX_V2_2. */
#ifndef UDF_COM_MESH_CORRECTION
#define UDF_COM_MESH_CORRECTION 1
#endif

/* ----- BOX_V2: loads of the liquid on the vessel walls ----- */
#ifndef UDF_WALL_LOADS
#define UDF_WALL_LOADS 1            /* required: 30-field BOX_V2_2 packet */
#endif
/* wall_bottom, wall_lid, wall_xneg, wall_xpos, wall_yneg, wall_ypos: together
 * they must close the cavity (checked every step, see wall_closure). */
static const int WALL_IDS[] = { 4, 5, 6, 7, 8, 9 };
#define N_WALLS ((int)(sizeof(WALL_IDS)/sizeof(WALL_IDS[0])))
/* BOX_V2_1: outward normal of each wall in vessel axes (+-1 = x, +-2 = y, +-3 = z).
 * The actual vessel axes are measured from them every step (the mesh lags the
 * commanded pose in rotation as well, by about omega*T/2). */
static const int WALL_ROLE[] = { -3, +3, -1, +1, -2, +2 };
#define AXES_WARN_DEG 2.0    /* diagnostic only; NEVER changes the coordinate frame */
#define AXES_GEOM_TOL 1.0e-5 /* orthogonality and plane-normal coherence */
#ifndef UDF_WALL_SHEAR
#define UDF_WALL_SHEAR 1            /* 1: add the viscous force (SV_WALL_SHEAR) */
#endif
#ifndef UDF_WALL_SHEAR_SIGN
#define UDF_WALL_SHEAR_SIGN (-1.0)  /* force of the liquid on a face = SIGN * SV_WALL_SHEAR */
#endif
#ifndef UDF_RHO_OPERATING
#define UDF_RHO_OPERATING (-1.0) /* UNSET: loads invalid until explicitly configured */
#endif
#define WALL_CLOSURE_TOL 1.0e-3      /* |sum A| / sum |A| of the walls */
#if !UDF_WALL_LOADS || !UDF_COM_MESH_CORRECTION
#error "BOX_V2_2 requires wall loads and measured-wall COM correction (both = 1)."
#endif
#if defined(RP_DOUBLE) && !RP_DOUBLE
#error "BOX_V2_2 requires Fluent double precision (3ddp)."
#endif

/* --- spill metrics --- */
static real vol_initial      = -1.0;  /* фиксация суммарного объёма в домене на первом шаге эпизода */
static real spill_out_total  = 0.0;   /* кумулятивный реальный слив наружу (м^3) */
static real prev_vol_outside = 0.0;   /* для Δ внутри-домена перелива */
static real spill_in_step    = 0.0;   /* положительное Δ объёма вне зоны сосуда за текущий output */

/* BOX_V1: closed box, no overflow face (ID 6 is wall_xneg in vessel_box_*.msh).
 * The outflow loop below runs 0 times; field 13 of feed.dat stays 0. */
static const int OVERFLOW_BC_IDS[] = { 0 };
static const int N_OVERFLOW = 0;

/* ----------- состояние ---------- */
static int  step_cnt_in  = 0;
static int  step_cnt_out = 0;
static real t_prev = -1.0;
static real t_prev_out = -1.0;
static int motion_time_valid = 0;
static int motion_fault = 0; /* local callback fault, reduced before collective work */
static real motion_last_time = -1.0;
static int motion_calls_at_time = 0;
static int motion_calls_window = 0;
static int motion_updates_window = 0;
static int motion_repeats_window = 0;
static int motion_rewinds_window = 0;
static int motion_max_calls_window = 0;
static int pose_after_motion_window = 0;
static int pose_seq = 0;
static int reset_seq = 0;
static real pose_correction_m = 0.0;
static real pose_correction_rad = 0.0;
static real outflow_window = 0.0;
static real backflow_mix_window = 0.0; /* kg of mixture entering monitored BCs */
static real prev_total_full = -1.0;
static real prev_diag_time = -1.0;
static real prev_com_local[3] = {0,0,0};
static real mesh_ref_local[3] = {0,0,0};
static real mesh_ref_volume = -1.0;
static int diagnostic_warning_shown = 0;
static int startup_message_shown = 0;

/* BOX_V1 */
static real g_target_F[3] = {0.0, 0.0, 0.0};  /* R(Q0)^T * GRAVITY_WORLD, this episode */
static int  g_target_valid = 0;
static int  mesh_warning_shown = 0;
static int  gravity_warning_shown = 0;

/* BOX_V2 */
static real   applied_vF[3] = {0,0,0};   /* mesh velocity Fluent used in the last step */
static real   applied_wF[3] = {0,0,0};   /* (Fluent axes, returned by cup_ext) */
static double ld_Fp[3] = {0,0,0};        /* time integrals over the window: pressure force, */
static double ld_Fv[3] = {0,0,0};        /* viscous force, moment about O (Fluent axes) */
static double ld_M[3]  = {0,0,0};
static double ld_T = 0.0;                /* integrated time, s */
static int    ld_steps = 0;
static double ld_dO[3] = {0,0,0};        /* actual datum O minus cgF at the last step */
static double ld_area = 0.0, ld_closure = 0.0;
static int    ld_walls = 0, ld_shear_missing = 0;
static double win_vO_prev[3] = {0,0,0};  /* velocity of O at the end of the previous window */
static double win_w_prev[3]  = {0,0,0};
static double mom_P_prev[3] = {0,0,0}, mom_H_prev[3] = {0,0,0}, mom_mrc_prev[3] = {0,0,0};
static double mom_m_prev = 0.0;
static double mom_S2_prev[6] = {0,0,0,0,0,0};  /* BOX_V2_1: second moments about O, previous window end */
static int    ld_bad_steps = 0;                /* BOX_V2_1: steps of this window with incomplete loads */
static double mesh_R[9] = {1,0,0, 0,1,0, 0,0,1}; /* BOX_V2_1: measured vessel axes, columns in Fluent axes */
static int    mesh_R_valid = 0;
static double mesh_rot_lag_deg = 0.0;          /* measured axes vs commanded pose */
static int    axes_warning_shown = 0;
static int    mom_prev_valid = 0;
static int    load_warning_shown = 0;
static int    load_first_shown = 0;
static double mesh_axes_error = 0.0;
static double ld_cB[3] = {0,0,0}; /* integral of actual cavity arm, pressure correction */
static double ld_bad_faces = 0.0;
static int rho_warning_shown = 0;
static long run_start_wall_s = 0;


/* поза/скорости GVM-в-мире (из pose.dat) */
static real CX=0, CY=0, CZ=0;
static real Q[4] = {1.0, 0.0, 0.0, 0.0};    /* [w,x,y,z] */
static real VELOCITY[3] = {0.0, 0.0, 0.0};
static real OMEGA[3]    = {0.0, 0.0, 0.0};
static real pose[13];

static real C0[3] = {0,0,0};
static real Q0[4] = {1,0,0,0};
static int  pose_inited = 0;  /* C0/Q0 зафиксированы из первого pose нового эпизода */
static int  pose_valid  = 0;  /* разрешает применять pose/velocity к Dynamic Mesh */

/* ----------- утилиты ---------- */

/* умножение кватернионов: out = a ⊗ b, формат [w x y z] */
static void quat_mul(const real a[4], const real b[4], real out[4])
{
    real aw=a[0], ax=a[1], ay=a[2], az=a[3];
    real bw=b[0], bx=b[1], by=b[2], bz=b[3];
    out[0] = aw*bw - ax*bx - ay*by - az*bz;  // w
    out[1] = aw*bx + ax*bw + ay*bz - az*by;  // x
    out[2] = aw*by - ax*bz + ay*bw + az*bx;  // y
    out[3] = aw*bz + ax*by - ay*bx + az*bw;  // z
}
static int flag_exists(const char *f) { struct stat st; return !stat(f, &st); }

static void quat_normalize(real q[4])
{
    real n = sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    if (n > 1e-12) { q[0]/=n; q[1]/=n; q[2]/=n; q[3]/=n; }
    else { q[0]=1.0; q[1]=q[2]=q[3]=0.0; }
}

static void quat_to_rot_matrix(const real Q[4], real R[9])
{
    real w=Q[0], x=Q[1], y=Q[2], z=Q[3];
    R[0]=1-2*y*y-2*z*z; R[1]=2*x*y-2*w*z;   R[2]=2*x*z+2*w*y;
    R[3]=2*x*y+2*w*z;   R[4]=1-2*x*x-2*z*z; R[5]=2*y*z-2*w*x;
    R[6]=2*x*z-2*w*y;   R[7]=2*y*z+2*w*x;   R[8]=1-2*x*x-2*y*y;
}

static void quat_rotate(const real Q[4], const real v[3], real out[3])
{
    /* вращает локальный вектор v в мир: out = R_WL * v */
    real R[9]; quat_to_rot_matrix(Q, R);
    out[0] = R[0]*v[0] + R[1]*v[1] + R[2]*v[2];
    out[1] = R[3]*v[0] + R[4]*v[1] + R[5]*v[2];
    out[2] = R[6]*v[0] + R[7]*v[1] + R[8]*v[2];
}

/* вращение симм. тензора из лок. в мир: I_rot = R I R^T */
static void rotate_tensor(const real R[9], const real I_local[6], real I_rot[6])
{
    real I[9] = { I_local[0], I_local[3], I_local[5],
                  I_local[3], I_local[1], I_local[4],
                  I_local[5], I_local[4], I_local[2] };
    real tmp[9]={0}, Ir[9]={0};
    for(int i=0;i<3;i++) for(int j=0;j<3;j++)
        for(int k=0;k<3;k++) tmp[i*3+j] += R[i*3+k]*I[k*3+j];
    for(int i=0;i<3;i++) for(int j=0;j<3;j++)
        for(int k=0;k<3;k++) Ir[i*3+j] += tmp[i*3+k]*R[j*3+k];
    I_rot[0]=Ir[0]; I_rot[1]=Ir[4]; I_rot[2]=Ir[8];
    I_rot[3]=Ir[1]; I_rot[4]=Ir[5]; I_rot[5]=Ir[2];
}

/* перенос по параллельным осям: I += m (||d||^2 I - d d^T) */
static void parallel_axis_shift(real I[6], real m, const real d[3])
{
    real dx=d[0], dy=d[1], dz=d[2];
    real dx2=dx*dx, dy2=dy*dy, dz2=dz*dz;
    I[0] += m*(dy2+dz2);
    I[1] += m*(dx2+dz2);
    I[2] += m*(dx2+dy2);
    I[3] -= m*(dx*dy);
    I[4] -= m*(dy*dz);
    I[5] -= m*(dx*dz);
}

static void quat_conjugate(const real Q_in[4], real Q_out[4])
{
    Q_out[0] =  Q_in[0];
    Q_out[1] = -Q_in[1];
    Q_out[2] = -Q_in[2];
    Q_out[3] = -Q_in[3];
}

/* вращает мировой вектор v в локальный: out = R_WL^T * v = R_LW * v */
static void quat_rotate_inverse(const real Q[4], const real v[3], real out[3])
{
    real Q_conj[4];
    quat_conjugate(Q, Q_conj);
    quat_rotate(Q_conj, v, out); // Используем существующую функцию с сопряженным кватернионом
}


/* Fixed map of World vectors into Fluent axes for this episode. */
static void world_vector_to_fluent(const real v_W[3], real v_F[3])
{
    quat_rotate_inverse(Q0, v_W, v_F);
}

/* BOX_V1: angle between two vectors, degrees (0 if either is ~zero). */
static real angle_between_deg(const real a[3], const real b[3])
{
    real na = sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    real nb = sqrt(b[0]*b[0] + b[1]*b[1] + b[2]*b[2]);
    real c;
    if (!(na > 1.0e-12) || !(nb > 1.0e-12)) return 0.0;
    c = (a[0]*b[0] + a[1]*b[1] + a[2]*b[2]) / (na*nb);
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    return acos(c) * UDF_RAD2DEG;
}

#if UDF_WALL_LOADS
/* BOX_V2_1: I v for the inertia I = tr(S) E - S of the second moments
 * S = sum m r r^T stored as (xx yy zz xy yz xz). */
static void inertia_times(const double S[6], const double v[3], double out[3])
{
    const double Ixx = S[1] + S[2], Iyy = S[0] + S[2], Izz = S[0] + S[1];
    const double Ixy = -S[3], Iyz = -S[4], Ixz = -S[5];
    out[0] = Ixx*v[0] + Ixy*v[1] + Ixz*v[2];
    out[1] = Ixy*v[0] + Iyy*v[1] + Iyz*v[2];
    out[2] = Ixz*v[0] + Iyz*v[1] + Izz*v[2];
}

/* BOX_V2_1: second moments turned back by -w*T (rigid rotation: dS/dt = W S - S W). */
static void second_moments_back(const double S[6], const double w[3], double T, double out[6])
{
    const double M[3][3] = {{S[0], S[3], S[5]}, {S[3], S[1], S[4]}, {S[5], S[4], S[2]}};
    const double W[3][3] = {{0.0, -w[2], w[1]}, {w[2], 0.0, -w[0]}, {-w[1], w[0], 0.0}};
    double D[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            D[i][j] = 0.0;
            for (int k = 0; k < 3; ++k) D[i][j] += W[i][k]*M[k][j] - M[i][k]*W[k][j];
        }
    out[0] = M[0][0] - T*D[0][0]; out[1] = M[1][1] - T*D[1][1]; out[2] = M[2][2] - T*D[2][2];
    out[3] = M[0][1] - T*D[0][1]; out[4] = M[1][2] - T*D[1][2]; out[5] = M[0][2] - T*D[0][2];
}
#endif

/* P_GOLDEN is the initial vessel datum in the mesh. Q0 maps B0 -> World. */
static void fluent_frame_pose(real cgF[3], real qF[4])
{
    real dC[3];
    real Q0c[4];

    dC[0] = CX - C0[0];
    dC[1] = CY - C0[1];
    dC[2] = CZ - C0[2];
    quat_rotate_inverse(Q0, dC, cgF);
    cgF[0] += P_GOLDEN[0];
    cgF[1] += P_GOLDEN[1];
    cgF[2] += P_GOLDEN[2];

    Q0c[0] =  Q0[0];
    Q0c[1] = -Q0[1];
    Q0c[2] = -Q0[2];
    Q0c[3] = -Q0[3];
    quat_mul(Q0c, Q, qF);
    quat_normalize(qF);
}


/* BOX22_PURE_BEGIN: solver-independent routines exercised by the tests. */
static int box22_rho_valid(double rho)
{
    return isfinite(rho) && rho >= 0.0;
}

static int box22_axes(const double ax9[9], const double area[3],
                      double R[9], double *error)
{
    double u[3][3], maxerr = 0.0;
    *error = 1.0;
    for (int j=0; j<9; ++j) R[j] = NAN;
    for (int a=0; a<3; ++a) {
        double n2 = 0.0;
        if (!isfinite(area[a]) || area[a] <= 0.0) return 0;
        for (int j=0; j<3; ++j) {
            if (!isfinite(ax9[3*a+j])) return 0;
            n2 += ax9[3*a+j]*ax9[3*a+j];
        }
        const double n = sqrt(n2);
        if (!isfinite(n) || n <= 0.0) return 0;
        const double coherence_error = fabs(n/area[a]-1.0);
        if (coherence_error > maxerr) maxerr = coherence_error;
        for (int j=0; j<3; ++j) u[a][j] = ax9[3*a+j]/n;
    }
    for (int a=0; a<3; ++a)
        for (int b=a+1; b<3; ++b) {
            double dp = 0.0;
            for (int j=0; j<3; ++j) dp += u[a][j]*u[b][j];
            if (fabs(dp) > maxerr) maxerr = fabs(dp);
        }
    double ey[3] = {u[2][1]*u[0][2]-u[2][2]*u[0][1],
                    u[2][2]*u[0][0]-u[2][0]*u[0][2],
                    u[2][0]*u[0][1]-u[2][1]*u[0][0]};
    const double handedness = ey[0]*u[1][0]+ey[1]*u[1][1]+ey[2]*u[1][2];
    if (fabs(1.0-handedness) > maxerr) maxerr = fabs(1.0-handedness);
    *error = maxerr;
    if (maxerr > AXES_GEOM_TOL) return 0;
    /* Remove rounding-scale nonorthogonality only after validating all axes. */
    const double dp = u[0][0]*u[2][0]+u[0][1]*u[2][1]+u[0][2]*u[2][2];
    double nx2 = 0.0;
    for (int j=0; j<3; ++j) { u[0][j] -= dp*u[2][j]; nx2 += u[0][j]*u[0][j]; }
    const double nx = sqrt(nx2);
    if (!(nx > 0.0)) return 0;
    for (int j=0; j<3; ++j) u[0][j] /= nx;
    ey[0] = u[2][1]*u[0][2]-u[2][2]*u[0][1];
    ey[1] = u[2][2]*u[0][0]-u[2][0]*u[0][2];
    ey[2] = u[2][0]*u[0][1]-u[2][1]*u[0][0];
    for (int j=0; j<3; ++j) { R[3*j]=u[0][j]; R[3*j+1]=ey[j]; R[3*j+2]=u[2][j]; }
    return 1;
}
/* BOX22_PURE_END */

static int box22_fault_reported = 0;
/* fix1: IO rank only. A failed feed publication is reported at once, but the
 * stop (pose_valid = 0, motion_fault = 1) waits for the next global reduction,
 * so that every compute rank stops the mesh at the same CFD step. */
static int box22_publish_failed = 0;
static void box22_clear_error(void)
{
    box22_fault_reported = 0;
    if (UDF_IO_NODE_P) {
        char path[UDF_PATH_CAP];
        const char *feed = resolve_path_env("UDF_FEED_OUT", DEFAULT_FEED_OUT);
        int n = snprintf(path, sizeof(path), "%s.error", feed);
        if (n > 0 && (size_t)n < sizeof(path)) remove(path);
    }
}

static void box22_report(const char *reason)
{
    if (!UDF_IO_NODE_P || box22_fault_reported) return;
    box22_fault_reported = 1;
    const char *feed = resolve_path_env("UDF_FEED_OUT", DEFAULT_FEED_OUT);
    const char *flag = resolve_path_env("UDF_FLAG_OUT", DEFAULT_FLAG_OUT);
    char path[UDF_PATH_CAP];
    remove(flag); /* never leave an old successful packet ready after a fatal fault */
    int n = snprintf(path, sizeof(path), "%s.error", feed);
    if (n > 0 && (size_t)n < sizeof(path)) {
        FILE *f = fopen(path, "w");
        if (f) { fprintf(f, "BOX_V2_2 t=%.12g reset=%d: %s\n", CURRENT_TIME, reset_seq, reason); fclose(f); }
    }
    n = snprintf(path, sizeof(path), "%s.faults.csv", feed);
    if (n > 0 && (size_t)n < sizeof(path)) {
        struct stat st;
        int header = stat(path, &st) != 0 || st.st_size == 0;
        FILE *f = fopen(path, "a");
        if (f) {
            if (header) fputs("time_wall_s,pid,run_start_wall_s,reset_seq,t_s,reason\n", f);
            fprintf(f, "%ld,%ld,%ld,%d,%.12e,%s\n", (long)time(NULL), (long)getpid(),
                    run_start_wall_s, reset_seq, CURRENT_TIME, reason);
            fclose(f);
        }
    }
    Message("BOX_V2_2 FATAL: %s at t=%.9g; no feed published. Inspect %s.error and reset.\n",
            reason, CURRENT_TIME, feed);
}

/* Call only where every compute rank takes the same branch. */
static void box22_fault(const char *reason)
{
    pose_valid = 0;
    motion_fault = 1;
    box22_report(reason);
}

/* Полный сброс UDF-состояния между эпизодами.
 * Вызывается на всех compute-процессах после broadcast reset_udf.ok.
 * Следующий валидный pose заново задаст CX/CY/CZ/Q и базу C0/Q0.
 */
static void reset_udf_state(void)
{
    step_cnt_in  = 0;
    step_cnt_out = 0;
    t_prev       = -1.0;
    t_prev_out   = -1.0;
    motion_time_valid = 0;
    motion_fault = 0;
    box22_publish_failed = 0;   /* fix1 */
    motion_last_time = -1.0;
    motion_calls_at_time = 0;
    motion_calls_window = motion_updates_window = motion_repeats_window = 0;
    motion_rewinds_window = motion_max_calls_window = pose_after_motion_window = 0;
    pose_seq = 0;
    ++reset_seq;
    pose_correction_m = pose_correction_rad = 0.0;
    outflow_window = backflow_mix_window = 0.0;
    prev_total_full = prev_diag_time = -1.0;
    prev_com_local[0] = prev_com_local[1] = prev_com_local[2] = 0.0;
    mesh_ref_local[0] = mesh_ref_local[1] = mesh_ref_local[2] = 0.0;
    mesh_ref_volume = -1.0;

    CX = 0.0;
    CY = 0.0;
    CZ = 0.0;

    Q[0] = 1.0;
    Q[1] = 0.0;
    Q[2] = 0.0;
    Q[3] = 0.0;

    VELOCITY[0] = VELOCITY[1] = VELOCITY[2] = 0.0;
    OMEGA[0]    = OMEGA[1]    = OMEGA[2]    = 0.0;

    memset(pose, 0, sizeof(pose));
    pose[3] = 1.0;  /* quaternion w in pose = [r(3), q(wxyz), v(3), w(3)] */

    C0[0] = C0[1] = C0[2] = 0.0;
    Q0[0] = 1.0;
    Q0[1] = 0.0;
    Q0[2] = 0.0;
    Q0[3] = 0.0;

    pose_inited = 0;
    pose_valid  = 0;

    vol_initial      = -1.0;
    spill_out_total  = 0.0;
    prev_vol_outside = 0.0;
    spill_in_step    = 0.0;

    /* BOX_V1: gravity of the next episode is set at its first pose. */
    g_target_valid = 0;
    mesh_warning_shown = 0;
    gravity_warning_shown = 0;

    /* BOX_V2: the golden case is at rest; loads restart with the episode. */
    for (int j = 0; j < 3; ++j) {
        applied_vF[j] = applied_wF[j] = 0.0;
        ld_Fp[j] = ld_Fv[j] = ld_M[j] = ld_dO[j] = 0.0;
        win_vO_prev[j] = win_w_prev[j] = 0.0;
        mom_P_prev[j] = mom_H_prev[j] = mom_mrc_prev[j] = 0.0;
    }
    ld_T = 0.0; ld_steps = 0; ld_area = ld_closure = 0.0;
    ld_walls = ld_shear_missing = 0;
    mom_m_prev = 0.0;
    for (int j = 0; j < 6; ++j) mom_S2_prev[j] = 0.0;
    ld_bad_steps = 0;
    ld_bad_faces = 0.0;
    ld_cB[0] = ld_cB[1] = ld_cB[2] = 0.0;
    mesh_axes_error = 0.0;
    rho_warning_shown = 0;
    box22_clear_error();
    mesh_R_valid = 0;
    mesh_rot_lag_deg = 0.0;
    axes_warning_shown = 0;
    mom_prev_valid = 0;
    load_warning_shown = 0;
    load_first_shown = 0;
}

DEFINE_CG_MOTION(cup_ext, dt, vel, omega, time, dtime)
{
    /* После reset и до первого нового pose не применять состояние прошлого эпизода. */
    if (!pose_valid || motion_fault) {
        NV_S(vel,   =, 0.0);
        NV_S(omega, =, 0.0);
        NV_S(applied_vF, =, 0.0);   /* BOX_V2 */
        NV_S(applied_wF, =, 0.0);
        return;
    }

    /* A zero-length preview must not consume the first real update. */
    if (!isfinite(time) || !isfinite(dtime) || dtime < 0.0) {
        motion_fault = 1;
        NV_S(vel, =, 0.0);
        NV_S(omega, =, 0.0);
        if (UDF_IO_NODE_P) Message("UDF ERROR: invalid motion time/step.\n");
        return;
    }
    if (dtime == 0.0) {
        world_vector_to_fluent(VELOCITY, vel);
        world_vector_to_fluent(OMEGA, omega);
        return;
    }

    ++motion_calls_window;
    if (!motion_time_valid || time > motion_last_time + TIME_EPS) {
        motion_time_valid = 1;
        motion_last_time = time;
        motion_calls_at_time = 1;
        ++motion_updates_window;

    /* 1) Интегрируем положение (ZOH: скорости постоянны между пакетами) */
    CX += VELOCITY[0]*dtime;
    CY += VELOCITY[1]*dtime;
    CZ += VELOCITY[2]*dtime;

    /* 2) Интегрируем ориентацию через экспоненту угла */
    real wnorm = sqrt(OMEGA[0]*OMEGA[0] + OMEGA[1]*OMEGA[1] + OMEGA[2]*OMEGA[2]);
    real half  = 0.5*wnorm*dtime;
    real dq[4];
    if (wnorm > 1e-12) {
        real s = sin(half)/wnorm;
        dq[0] = cos(half);
        dq[1] = OMEGA[0]*s;
        dq[2] = OMEGA[1]*s;
        dq[3] = OMEGA[2]*s;
    } else {
        dq[0]=1.0; dq[1]=dq[2]=dq[3]=0.0;
    }
    real qnew[4];  /* q_{k+1} = dq ⊗ q_k */
    qnew[0] = dq[0]*Q[0] - dq[1]*Q[1] - dq[2]*Q[2] - dq[3]*Q[3];
    qnew[1] = dq[0]*Q[1] + dq[1]*Q[0] + dq[2]*Q[3] - dq[3]*Q[2];
    qnew[2] = dq[0]*Q[2] - dq[1]*Q[3] + dq[2]*Q[0] + dq[3]*Q[1];
    qnew[3] = dq[0]*Q[3] + dq[1]*Q[2] - dq[2]*Q[1] + dq[3]*Q[0];
    /* нормализация */
    real n = sqrt(qnew[0]*qnew[0]+qnew[1]*qnew[1]+qnew[2]*qnew[2]+qnew[3]*qnew[3]);
    if (n>1e-12){ Q[0]=qnew[0]/n; Q[1]=qnew[1]/n; Q[2]=qnew[2]/n; Q[3]=qnew[3]/n; }
    else { Q[0]=1; Q[1]=Q[2]=Q[3]=0; }

    } else if (fabs(time - motion_last_time) <= TIME_EPS) {
        ++motion_calls_at_time;
        ++motion_repeats_window;
    } else {
        /* A time rollback needs a proper episode reset. Never integrate it
         * silently as an additional forward step. Stop packet publication. */
        ++motion_rewinds_window;
        motion_fault = 1;
        NV_S(vel, =, 0.0);
        NV_S(omega, =, 0.0);
        NV_S(applied_vF, =, 0.0);   /* BOX_V2 */
        NV_S(applied_wF, =, 0.0);
        if (UDF_IO_NODE_P)
            Message("UDF ERROR: motion time moved backwards (%g -> %g); "
                    "request normal episode reset.\n", motion_last_time, time);
        return;
    }
    if (motion_calls_at_time > motion_max_calls_window)
        motion_max_calls_window = motion_calls_at_time;

    /* All prescribed quantities now use Fluent axes and the same datum.
     * The direct DT assignment path is inherited; verify actual mesh motion. */
    real cgF[3], qF[4], vF[3], wF[3];
    fluent_frame_pose(cgF, qF);
    world_vector_to_fluent(VELOCITY, vF);
    world_vector_to_fluent(OMEGA, wF);

    DT_CG(dt)[0]=cgF[0]; DT_CG(dt)[1]=cgF[1]; DT_CG(dt)[2]=cgF[2];
    DT_Q(dt)[0]=qF[1]; DT_Q(dt)[1]=qF[2]; DT_Q(dt)[2]=qF[3]; DT_Q(dt)[3]=qF[0];
    NV_V(vel, =, vF);
    NV_V(omega, =, wF);
    NV_V(applied_vF, =, vF);   /* BOX_V2: what the mesh moves with in this step */
    NV_V(applied_wF, =, wF);
}




/* ------------- 2) читаем pose.dat ------------- */
DEFINE_ADJUST(read_pose_from_simulink, domain)
{
#if !RP_HOST
    const char *flag_in =
        resolve_path_env("UDF_FLAG_IN", DEFAULT_FLAG_IN);
    const char *pose_in =
        resolve_path_env("UDF_POSE_IN", DEFAULT_POSE_IN);
    const char *reset_udf_flag =
        resolve_path_env("UDF_RESET_UDF_FLAG", DEFAULT_RESET_UDF_FLAG);
    const char *reset_case_flag =
        resolve_path_env("UDF_RESET_CASE_FLAG", DEFAULT_RESET_CASE_FLAG);

    int do_reset = 0;
    int case_reset_pending = 0;
    int got_pose = 0;
    if (run_start_wall_s == 0) run_start_wall_s = (long)time(NULL);
    if (!startup_message_shown && UDF_IO_NODE_P) {
        Message("BOX_V2_2-fix1 (explicit density, measured axes, diagnostics) loaded; SKIP=%d; zone %d; "
                "gravity mode %d; wall loads %d (walls %d, shear %d); shell in feed %d; "
                "%d-column feed; diagnostic CSV feed.dat.box_v2_2.csv unless UDF_DIAG_ENABLE=0.\n",
                SKIP, ZONE_VESSEL_LIQ, UDF_GRAVITY_MODE, UDF_WALL_LOADS, N_WALLS,
                UDF_WALL_SHEAR, UDF_SHELL_IN_FEED, UDF_WALL_LOADS ? 30 : 16);
        startup_message_shown = 1;
    }

    /* =========================================================
     * 0. RESET ИМЕЕТ АБСОЛЮТНЫЙ ПРИОРИТЕТ.
     * Проверяем ДО CURRENT_TIME и ДО SKIP, чтобы reset не мог
     * застрять из-за duplicate-time guard или decimation.
     * ========================================================= */
    if (UDF_IO_NODE_P) {
        do_reset = flag_exists(reset_udf_flag) ? 1 : 0;
    }
    UDF_BCAST_INT(&do_reset, 1);

    if (do_reset) {
        /* Сбросить статическое состояние на всех процессах. */
        reset_udf_state();

        /* reset_udf.ok является acknowledgement:
         * удаляем его только ПОСЛЕ выполнения reset_udf_state()
         * на node zero и после broadcast команды reset.
         */
        if (UDF_IO_NODE_P) {
            /* Отбросить незабранный pose прошлого эпизода ДО reset ACK.
             * pose.dat может остаться: без pose.ok он не будет прочитан,
             * а kinovaResetFcn удалит dat-файлы после обоих reset ACK.
             */
            if (flag_exists(flag_in)) {
                if (remove(flag_in) != 0 && errno != ENOENT) {
                    Message("Warning: can't remove stale %s (errno=%d)\n",
                            flag_in, errno);
                }
            }

            if (remove(reset_udf_flag) == 0) {
                Message("reset_udf.ok processed: UDF state reset.\n");
            } else if (errno != ENOENT) {
                Message("Warning: can't remove %s (errno=%d)\n",
                        reset_udf_flag, errno);
            }
        }
        return;
    }

    /* Пока SCM ещё держит reset_case.ok, не входить в ожидание pose.
     * Это позволяет Fluent закончить/reload golden case без deadlock.
     * Файл reset_case.ok удаляет только SCM, UDF его НЕ трогает.
     */
    if (UDF_IO_NODE_P) {
        case_reset_pending = flag_exists(reset_case_flag) ? 1 : 0;
    }
    UDF_BCAST_INT(&case_reset_pending, 1);
    if (case_reset_pending) return;
    /* fix2: first pose of an episode only in a fresh time step after the golden case is read */
    if (!pose_inited && CURRENT_TIME < 0.5*RP_Get_Real("physical-time-step")) return;

#if UDF_GRAVITY_MODE == 2
    /* BOX_V1: keep this episode's gravity in Fluent on every call. */
    if (g_target_valid) {
        M_gravity[0] = g_target_F[0];
        M_gravity[1] = g_target_F[1];
        M_gravity[2] = g_target_F[2];
    }
#endif

    /* All ranks must take the same branch before later collectives. */
    if (UDF_GSUM((real)(motion_fault || box22_publish_failed)) > 0.0) {   /* fix1 */
        box22_fault("motion_fault");
        return;
    }

    /* Один вызов на новый physical time. */
    {
        real t = CURRENT_TIME;
        if (fabs(t - t_prev) < 1e-12) return;
        t_prev = t;
    }

    /* Первый pose после reset читаем НЕМЕДЛЕННО.
     *
     * После первого pose step_cnt_in остаётся 0. Поэтому:
     *   first pose -> 20 CFD steps -> first feed
     *              -> next CFD step reads next pose
     *
     * Это сохраняет правильную фазировку handshake и не создаёт
     * deadlock "Fluent ждёт pose / Simulink ждёт feed" на 20-м шаге.
     */
    if (pose_valid) {
        if (++step_cnt_in % SKIP != 0) return;
        step_cnt_in = 0;
    } else {
        step_cnt_in = 0;
    }

    /* =========================================================
     * 1. Ждать pose.ok, но ВНУТРИ polling снова проверять reset.
     * Это критично: localResetFcn должен иметь возможность
     * вытащить Fluent из ожидания pose.ok.
     * ========================================================= */
    if (UDF_IO_NODE_P) {
        int k;

        for (k = 0; k < MAX_ATTEMPTS; ++k) {

            /* reset_udf.ok приоритетнее любого старого pose.ok */
            if (flag_exists(reset_udf_flag)) {
                do_reset = 1;
                break;
            }

            /* Если SCM начал/продолжает reload case — уступить управление. */
            if (flag_exists(reset_case_flag)) {
                case_reset_pending = 1;
                break;
            }

            if (flag_exists(flag_in)) {
                FILE *fp = fopen(pose_in, "r");

                if (fp) {
                    double incoming[13];
                    int ok = fscanf(
                        fp,
                        "%lf %lf %lf %lf %lf %lf %lf "
                        "%lf %lf %lf %lf %lf %lf",
                        &incoming[0], &incoming[1], &incoming[2],
                        &incoming[3], &incoming[4], &incoming[5], &incoming[6],
                        &incoming[7], &incoming[8], &incoming[9],
                        &incoming[10], &incoming[11], &incoming[12]);

                    fclose(fp);

                    int packet_ok = (ok == 13);
                    if (packet_ok) {
                        double qnorm = 0.0;
                        for (int j=0; j<13; ++j) {
                            if (!isfinite(incoming[j]) || !isfinite((real)incoming[j]))
                                packet_ok = 0;
                        }
                        for (int j=3; j<7; ++j) qnorm += incoming[j]*incoming[j];
                        if (!isfinite(qnorm) || qnorm < 1.0e-24) packet_ok = 0;
                    }
                    if (packet_ok) {
                        for (int j=0; j<13; ++j) pose[j] = (real)incoming[j];
                        got_pose = 1;
                    } else {
                        Message("Warning: pose.dat invalid (%d/13, check finite values/quaternion); "
                                "pose rejected.\n", ok);
                    }

                    /* pose.ok снимаем после завершения попытки чтения.
                     * Если pose повреждён, feed не будет опубликован:
                     * Simulink завершит эпизод по своему timeout.
                     */
                    if (remove(flag_in) != 0 && errno != ENOENT) {
                        Message("Warning: can't remove %s (errno=%d)\n",
                                flag_in, errno);
                    }
                    break;
                }
                else {
                    Message("Warning: cannot open %s; pose rejected.\n",
                            pose_in);

                    if (remove(flag_in) != 0 && errno != ENOENT) {
                        Message("Warning: can't remove %s (errno=%d)\n",
                                flag_in, errno);
                    }
                    break;
                }
            }

            usleep(WAIT_US);
        }

        if (!got_pose && !do_reset && !case_reset_pending &&
            k >= MAX_ATTEMPTS) {
            Message("ERROR: timeout waiting for pose.ok (~%.1f s).\n",
                    ((real)MAX_ATTEMPTS * (real)WAIT_US) / 1.0e6);
        }
    }

    /* Reset мог появиться уже ПОСЛЕ входа в polling. */
    UDF_BCAST_INT(&do_reset, 1);

    if (do_reset) {
        reset_udf_state();

        if (UDF_IO_NODE_P) {
            if (flag_exists(flag_in)) {
                if (remove(flag_in) != 0 && errno != ENOENT) {
                    Message("Warning: can't remove stale %s (errno=%d)\n",
                            flag_in, errno);
                }
            }

            if (remove(reset_udf_flag) == 0) {
                Message("reset_udf.ok processed while waiting pose: "
                        "UDF state reset.\n");
            } else if (errno != ENOENT) {
                Message("Warning: can't remove %s (errno=%d)\n",
                        reset_udf_flag, errno);
            }
        }
        return;
    }

    UDF_BCAST_INT(&case_reset_pending, 1);
    if (case_reset_pending) return;

    UDF_BCAST_INT(&got_pose, 1);

    if (!got_pose) {
        /* Не продолжать CFD/output со старой кинематикой.
         * Simulink timeout затем завершит эпизод и вызовет ResetFcn.
         */
        pose_valid = 0;
        return;
    }

    UDF_BCAST_REAL(pose, 13);

    /* =========================================================
     * 2. Принять новый pose.
     * ========================================================= */
    /* Log the correction before adopting the next external pose. It is not
     * smoothed: changing the commanded trajectory would hide the cause. */
    pose_correction_m = pose_correction_rad = 0.0;
    if (pose_inited) {
        real dx=pose[0]-CX, dy=pose[1]-CY, dz=pose[2]-CZ;
        real qincoming[4] = {pose[3],pose[4],pose[5],pose[6]};
        real dotq;
        quat_normalize(qincoming);
        dotq = fabs(Q[0]*qincoming[0]+Q[1]*qincoming[1]+
                    Q[2]*qincoming[2]+Q[3]*qincoming[3]);
        if (dotq > 1.0) dotq = 1.0;
        pose_correction_m = sqrt(dx*dx+dy*dy+dz*dz);
        pose_correction_rad = 2.0*acos(dotq);
        if (motion_time_valid && fabs(CURRENT_TIME-motion_last_time)<=TIME_EPS)
            ++pose_after_motion_window;
    }
    ++pose_seq;
    CX = pose[0];
    CY = pose[1];
    CZ = pose[2];

    memcpy(Q, &pose[3], 4*sizeof(real));
    quat_normalize(Q);

    memcpy(VELOCITY, &pose[7], 3*sizeof(real));
    memcpy(OMEGA, &pose[10], 3*sizeof(real));

    pose_valid = 1;

    /* Первый валидный pose каждого эпизода задаёт новую базу COM_loc. */
    if (!pose_inited) {
        C0[0] = CX;
        C0[1] = CY;
        C0[2] = CZ;

        memcpy(Q0, Q, 4*sizeof(real));

        pose_inited = 1;

        /* BOX_V1: gravity in Fluent axes for this episode, on every rank. */
        world_vector_to_fluent(GRAVITY_WORLD, g_target_F);
        g_target_valid = 1;
#if UDF_GRAVITY_MODE > 0
        real g_case0[3] = {M_gravity[0], M_gravity[1], M_gravity[2]};
#endif
#if UDF_GRAVITY_MODE == 2
        M_gravity[0] = g_target_F[0];
        M_gravity[1] = g_target_F[1];
        M_gravity[2] = g_target_F[2];
#endif

        if (UDF_IO_NODE_P) {
            const real down_F[3] = {0.0, 0.0, -1.0};
            real start_tilt = angle_between_deg(g_target_F, down_F);
            Message("First pose accepted after reset: C0/Q0 reinitialized.\n");
            Message("FRAME V2: C0_W=(%.9g %.9g %.9g), Q0_WB=(%.9g %.9g %.9g %.9g).\n",
                    C0[0],C0[1],C0[2],Q0[0],Q0[1],Q0[2],Q0[3]);
            Message("FRAME V2: P_GOLDEN=(%.9g %.9g %.9g), initial axes assumed aligned.\n",
                    P_GOLDEN[0],P_GOLDEN[1],P_GOLDEN[2]);
            Message("FRAME V2: required case gravity_F=(%.9g %.9g %.9g) m/s^2.\n",
                    g_target_F[0],g_target_F[1],g_target_F[2]);
            Message("BOX_V1: vessel axis at the first pose is %.2f deg from vertical.\n",
                    start_tilt);
#if UDF_GRAVITY_MODE == 2
            Message("BOX_V1: Fluent gravity (%.6g %.6g %.6g) -> (%.6g %.6g %.6g) "
                    "for this episode.\n",
                    g_case0[0],g_case0[1],g_case0[2],
                    g_target_F[0],g_target_F[1],g_target_F[2]);
#elif UDF_GRAVITY_MODE == 1
            if (angle_between_deg(g_case0, g_target_F) > GRAVITY_TOL_DEG)
                Message("UDF WARNING: Fluent gravity (%.6g %.6g %.6g) is %.2f deg off "
                        "the required vector; the liquid sees wrong gravity in this "
                        "episode.\n", g_case0[0],g_case0[1],g_case0[2],
                        angle_between_deg(g_case0, g_target_F));
#else
            if (start_tilt > GRAVITY_TOL_DEG)
                Message("UDF WARNING: start tilt %.2f deg; Fluent gravity must equal "
                        "the required vector above (mode 0 does not set it).\n",
                        start_tilt);
#endif
        }
    }
#endif /* !RP_HOST */
}


DEFINE_EXECUTE_AT_END(write_props_to_simulink)
{
#if !RP_HOST
    const char *flag_out =
        resolve_path_env("UDF_FLAG_OUT", DEFAULT_FLAG_OUT);
    const char *feed_out =
        resolve_path_env("UDF_FEED_OUT", DEFAULT_FEED_OUT);

    if (UDF_GSUM((real)(motion_fault || box22_publish_failed)) > 0.0) {   /* fix1 */
        box22_fault("motion_fault");
        return;
    }

    /* После reset не публиковать stale feed до первого нового pose/C0/Q0. */
    if (!pose_valid || !pose_inited) return;

    if (fabs(CURRENT_TIME - t_prev_out) <= TIME_EPS) return;
    if (t_prev_out >= 0.0 && CURRENT_TIME < t_prev_out - TIME_EPS) {
        box22_fault("output_time_rewind");
        return;
    }
    t_prev_out = CURRENT_TIME;

    Domain *d = Get_Domain(1);
    Thread *t; cell_t c;

	/* ---------- 0) Реальный отток наружу через overflow-грань(и), VOF-safe ---------- */
	real outflow_step_vol = 0.0;  /* m^3 during this CFD step */
    real backflow_mix_step = 0.0; /* kg of mixture during this CFD step */
	const real dt = RP_Get_Real("physical-time-step");
    if (!isfinite(dt) || dt <= 0.0) { box22_fault("invalid_time_step"); return; }

	for (int i = 0; i < N_OVERFLOW; ++i) {
	    Thread *tf = Lookup_Thread(d, OVERFLOW_BC_IDS[i]);  /* ЭТО face-thread СМЕСИ */
	    if (!tf) continue;

	    face_t f;
	    begin_f_loop(f, tf) {
		/* F_FLUX is positive OUTWARD (opposite to the GUI flux report). */
		real mdot_mix = F_FLUX(f, tf);
		if (mdot_mix < -FLOW_EPS) backflow_mix_step += (-mdot_mix)*dt;
        if (mdot_mix > FLOW_EPS) {
		    /* внутренняя ячейка и её тред смеси */
		    cell_t  c0    = F_C0(f, tf);
		    Thread *tmix0 = THREAD_T0(tf);
		    if (tmix0) {
		        /* объёмная доля воды в ячейке (под-тред воды у ЯЧЕЙКИ) */
		        Thread *twc = THREAD_SUB_THREAD(tmix0, WATER_PHASE_IDX);
		        real alpha = 0.0;
		        if (twc) alpha = C_VOF(c0, twc);

		        /* плотность смеси в ячейке */
		        real rho_mix = C_R(c0, tmix0);
		        if (rho_mix < 1e-12) rho_mix = 1e-12;

		        /* масса воды (кг/с) и её объём за шаг (м^3) */
		        real mdot_w = mdot_mix * alpha * (RHO_W / rho_mix);
		        outflow_step_vol += mdot_w / RHO_W * dt;
		    }
		}
	    } end_f_loop(f, tf)
	}
	outflow_step_vol = UDF_GSUM(outflow_step_vol);
    backflow_mix_step = UDF_GSUM(backflow_mix_step);
    spill_out_total += outflow_step_vol;
    outflow_window += outflow_step_vol;
    backflow_mix_window += backflow_mix_step;

#if UDF_WALL_LOADS
    /* ---------- 0b) BOX_V2: force and moment of the liquid on the walls ----------
     * Every CFD step, all compute nodes. Arms are taken from the commanded
     * datum cgS (small numbers also in single precision), then moved to the
     * actual datum O = wall-area centroid - R(q) MESH_CENTER_B. */
    {
        real cgS[3], qS[4];
        fluent_frame_pose(cgS, qS);
        double sw[16];          /* Fp(3) Fv(3) Mp(3) Mv(3) about cgS, sum |A| r (3), sum |A| */
        double sa[3] = {0.0, 0.0, 0.0};   /* sum of area vectors: closure check */
        int found = 0;
        double wall_area[N_WALLS];
        double axis_area[3] = {0,0,0};
        double geometry_bad_faces = 0.0, load_bad_faces = 0.0;
        for (int i=0; i<N_WALLS; ++i) wall_area[i] = 0.0;
        double shear_missing_faces = 0.0;   /* BOX_V2_1: wall faces without SV_WALL_SHEAR */
        double ax9[9] = {0,0,0, 0,0,0, 0,0,0}; /* BOX_V2_1: sum of +-A per vessel axis */
        for (int j = 0; j < 16; ++j) sw[j] = 0.0;
        for (int i = 0; i < N_WALLS; ++i) {
            Thread *tf = Lookup_Thread(d, WALL_IDS[i]);
            if (!tf) continue;
            /* found is computed from globally present wall faces below. */
            const int ax_k = abs(WALL_ROLE[i]) - 1;
            const double ax_s = (WALL_ROLE[i] > 0) ? 1.0 : -1.0;
#if UDF_WALL_SHEAR
            const int shear_ok = NNULLP(THREAD_STORAGE(tf, SV_WALL_SHEAR)) ? 1 : 0;
#endif
            face_t f;
            begin_f_loop(f, tf) {
                if (!PRINCIPAL_FACE_P(f, tf)) continue;
#if UDF_WALL_SHEAR
                if (!shear_ok) shear_missing_faces += 1.0;
#endif
                real A[ND_ND], xf[ND_ND];
                F_AREA(A, f, tf);           /* outward: from the liquid into the wall */
                F_CENTROID(xf, f, tf);
                const double p = F_P(f, tf);
                const double r[3] = {xf[0]-cgS[0], xf[1]-cgS[1], xf[2]-cgS[2]};
                const double am = sqrt((double)A[0]*A[0] + (double)A[1]*A[1] + (double)A[2]*A[2]);
                if (!isfinite(am) || am <= 0.0 || !isfinite(xf[0]) ||
                    !isfinite(xf[1]) || !isfinite(xf[2])) { geometry_bad_faces += 1.0; continue; }
                wall_area[i] += am;
                const double pg = isfinite(p) ? p : 0.0;
                if (!isfinite(p)) load_bad_faces += 1.0;
                const double fp[3] = {pg*A[0], pg*A[1], pg*A[2]};
                double fv[3] = {0.0, 0.0, 0.0};
#if UDF_WALL_SHEAR
                if (shear_ok)
                    for (int j = 0; j < 3; ++j)
                        fv[j] = UDF_WALL_SHEAR_SIGN * F_STORAGE_R_N3V(f, tf, SV_WALL_SHEAR)[j];
#endif
                for (int j=0; j<3; ++j) {
                    if (!isfinite(fv[j])) { load_bad_faces += 1.0; fv[j] = 0.0; }
                }
                for (int j = 0; j < 3; ++j) {
                    sw[j] += fp[j]; sw[3+j] += fv[j]; sa[j] += A[j];
                    ax9[3*ax_k + j] += ax_s*A[j];
                }
                sw[6]  += r[1]*fp[2] - r[2]*fp[1];
                sw[7]  += r[2]*fp[0] - r[0]*fp[2];
                sw[8]  += r[0]*fp[1] - r[1]*fp[0];
                sw[9]  += r[1]*fv[2] - r[2]*fv[1];
                sw[10] += r[2]*fv[0] - r[0]*fv[2];
                sw[11] += r[0]*fv[1] - r[1]*fv[0];
                sw[12] += am*r[0]; sw[13] += am*r[1]; sw[14] += am*r[2];
                sw[15] += am;
            } end_f_loop(f, tf)
        }
        for (int j = 0; j < 16; ++j) sw[j] = UDF_GSUM(sw[j]);
        for (int j = 0; j < 3; ++j) sa[j] = UDF_GSUM(sa[j]);
        shear_missing_faces = UDF_GSUM(shear_missing_faces);
        for (int j = 0; j < 9; ++j) ax9[j] = UDF_GSUM(ax9[j]);
        geometry_bad_faces = UDF_GSUM(geometry_bad_faces);
        load_bad_faces = UDF_GSUM(load_bad_faces);
        ld_bad_faces += load_bad_faces;
        for (int i=0; i<N_WALLS; ++i) {
            wall_area[i] = UDF_GSUM(wall_area[i]);
            if (wall_area[i] > 0.0) ++found;
            axis_area[abs(WALL_ROLE[i])-1] += wall_area[i];
        }
        /* Geometric validity is independent of the commanded pose. */
        mesh_R_valid = box22_axes(ax9, axis_area, mesh_R, &mesh_axes_error);
        const double closure = (sw[15] > 0.0)
            ? sqrt(sa[0]*sa[0]+sa[1]*sa[1]+sa[2]*sa[2])/sw[15] : 1.0;
        if (found != N_WALLS || geometry_bad_faces > 0.0 || !mesh_R_valid ||
            !isfinite(closure) || closure > WALL_CLOSURE_TOL) {
            box22_fault("invalid_wall_geometry_or_axes");
            return; /* no replacement by the pose axes, and no invalid COM packet */
        }
        {
            real Rq[9];
            quat_to_rot_matrix(qS, Rq);
            double tr = 0.0;
            for (int j=0; j<9; ++j) tr += mesh_R[j]*Rq[j];
            double ca = 0.5*(tr-1.0);
            if (ca > 1.0) ca = 1.0;
            if (ca < -1.0) ca = -1.0;
            mesh_rot_lag_deg = acos(ca)*UDF_RAD2DEG;
        }
        ld_walls = found;
        ld_shear_missing = (int)(shear_missing_faces + 0.5);
        {   /* BOX_V2_1: is this step's load complete? (same answer on every rank) */
            const double clos = (sw[15] > 0.0)
                ? sqrt(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2])/sw[15] : 1.0;
            if (found != N_WALLS || sw[15] <= 0.0 || clos > WALL_CLOSURE_TOL ||
                shear_missing_faces > 0.5 || load_bad_faces > 0.0)
                ++ld_bad_steps;
        }
        if (sw[15] > 0.0 && dt > 0.0) {
            double cB[3], dO[3], F[3], M[3];
            for (int a = 0; a < 3; ++a)   /* BOX_V2_1: measured axes */
                cB[a] = mesh_R[3*a]*MESH_CENTER_B[0] + mesh_R[3*a+1]*MESH_CENTER_B[1] + mesh_R[3*a+2]*MESH_CENTER_B[2];
            for (int j = 0; j < 3; ++j) {
                dO[j] = sw[12+j]/sw[15] - cB[j];
                F[j]  = sw[j] + sw[3+j];
            }
            M[0] = sw[6] + sw[9]  - (dO[1]*F[2] - dO[2]*F[1]);
            M[1] = sw[7] + sw[10] - (dO[2]*F[0] - dO[0]*F[2]);
            M[2] = sw[8] + sw[11] - (dO[0]*F[1] - dO[1]*F[0]);
            for (int j = 0; j < 3; ++j) {
                ld_Fp[j] += sw[j]*dt;
                ld_Fv[j] += sw[3+j]*dt;
                ld_M[j]  += M[j]*dt;
                ld_dO[j]  = dO[j];
                ld_cB[j] += cB[j]*dt;
            }
            ld_T += dt;
            ++ld_steps;
            ld_area = sw[15];
            ld_closure = sqrt(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2])/sw[15];
        }
    }
#endif

    if (++step_cnt_out % SKIP != 0) return;
    step_cnt_out = 0;

    /* ---------- 1) Масса/первый момент в ЛОКАЛЬНЫХ координатах ---------- */
    real m_liq = 0.0;
    real M1_local[3] = {0.0, 0.0, 0.0};
    real M1_fluent[3] = {0.0, 0.0, 0.0};
    real vol_total_full = 0.0;  /* before the legacy alpha >= VOF_THR filter */
    real discarded_vof_vol = 0.0;
    real bad_cells = 0.0;
    real out_of_range_vof_cells = 0.0;
    real vessel_cells = 0.0;
    real vessel_mesh_volume = 0.0;
    real vessel_mesh_moment[3] = {0,0,0};
    real vol_outside = 0.0; /* объём воды вне cell-зоны сосуда, но внутри домена */
#if UDF_WALL_LOADS
    /* BOX_V2: liquid+gas of the vessel zone about the actual datum O (Fluent axes):
     * mass, m*r, second moments (xx yy zz xy yz xz), momentum, angular
     * momentum about O, kinetic energy relative to the mesh, phase densities. */
    double mx_m = 0.0, mx_S1[3] = {0,0,0}, mx_S2[6] = {0,0,0,0,0,0};
    double mx_P[3] = {0,0,0}, mx_H[3] = {0,0,0}, mx_Ek = 0.0;
    double ph_rv[2] = {0.0, 0.0}, ph_v[2] = {0.0, 0.0};
    double ph_min[2] = {1.0e30, 1.0e30}, ph_max[2] = {-1.0e30, -1.0e30};   /* BOX_V2_1 */
#endif

    /* Same frame mapping as in cup_ext, for mass moments AND inertia. */
    real cgF[3], qF[4];
    fluent_frame_pose(cgF, qF);

    thread_loop_c(t, d) {
        if (!FLUID_THREAD_P(t)) continue;
        Thread *tw = THREAD_SUB_THREAD(t, WATER_PHASE_IDX);
        if (!tw) continue;

        begin_c_loop_int(c, t) {
            real vf = C_VOF(c, tw);
            real cell_vol = C_VOLUME(c, t);
            real xc_world[ND_ND]; C_CENTROID(xc_world, c, t);
            const bool inside = (THREAD_ID(t) == ZONE_VESSEL_LIQ);
            if (!isfinite(vf) || !isfinite(cell_vol) || cell_vol <= 0.0 ||
                !isfinite(xc_world[0]) || !isfinite(xc_world[1]) ||
                !isfinite(xc_world[2])) { bad_cells += 1.0; continue; }
            if (vf < -1.0e-6 || vf > 1.0+1.0e-6) out_of_range_vof_cells += 1.0;
            if (inside) {
                vessel_cells += 1.0;
                vessel_mesh_volume += cell_vol;
                for (int j=0; j<3; ++j) vessel_mesh_moment[j] += cell_vol*xc_world[j];
#if UDF_WALL_LOADS
                {
                    const double rho_mix = (double)C_R(c, t);
                    if (!isfinite(rho_mix) || rho_mix <= 0.0 || !isfinite(C_U(c,t)) ||
                        !isfinite(C_V(c,t)) || !isfinite(C_W(c,t))) { bad_cells += 1.0; continue; }
                    const double dmc = rho_mix*cell_vol;
                    const double r[3] = {xc_world[0]-cgF[0]-ld_dO[0],
                                         xc_world[1]-cgF[1]-ld_dO[1],
                                         xc_world[2]-cgF[2]-ld_dO[2]};
                    const double u[3] = {C_U(c, t), C_V(c, t), C_W(c, t)};
                    /* velocity of the mesh here: v + w x (x - cgF) = v + w x (dO + r) */
                    const double rm[3] = {r[0]+ld_dO[0], r[1]+ld_dO[1], r[2]+ld_dO[2]};
                    const double ur[3] = {
                        u[0] - applied_vF[0] - (applied_wF[1]*rm[2] - applied_wF[2]*rm[1]),
                        u[1] - applied_vF[1] - (applied_wF[2]*rm[0] - applied_wF[0]*rm[2]),
                        u[2] - applied_vF[2] - (applied_wF[0]*rm[1] - applied_wF[1]*rm[0])};
                    mx_m += dmc;
                    for (int j=0; j<3; ++j) { mx_S1[j] += dmc*r[j]; mx_P[j] += dmc*u[j]; }
                    mx_S2[0] += dmc*r[0]*r[0]; mx_S2[1] += dmc*r[1]*r[1]; mx_S2[2] += dmc*r[2]*r[2];
                    mx_S2[3] += dmc*r[0]*r[1]; mx_S2[4] += dmc*r[1]*r[2]; mx_S2[5] += dmc*r[0]*r[2];
                    mx_H[0] += dmc*(r[1]*u[2] - r[2]*u[1]);
                    mx_H[1] += dmc*(r[2]*u[0] - r[0]*u[2]);
                    mx_H[2] += dmc*(r[0]*u[1] - r[1]*u[0]);
                    mx_Ek += 0.5*dmc*(ur[0]*ur[0] + ur[1]*ur[1] + ur[2]*ur[2]);
                    for (int q = 0; q < 2; ++q) {
                        Thread *tq = THREAD_SUB_THREAD(t, q);
                        if (!tq) continue;
                        const double a = C_VOF(c, tq);
                        const double rq_cell = C_R(c, tq);
                        if (!isfinite(a) || !isfinite(rq_cell) || rq_cell <= 0.0) {
                            bad_cells += 1.0; continue;
                        }
                        ph_rv[q] += a*rq_cell*cell_vol;
                        ph_v[q]  += a*cell_vol;
                        if (a > 1.0e-6) {   /* BOX_V2_1: density spread of the phase */
                            const double rq = C_R(c, tq);
                            if (rq < ph_min[q]) ph_min[q] = rq;
                            if (rq > ph_max[q]) ph_max[q] = rq;
                        }
                    }
                }
#endif
            }
            vol_total_full += cell_vol*vf;
            if (vf < VOF_THR) { discarded_vof_vol += cell_vol*vf; continue; }
            real vol = cell_vol * vf;
            if (!inside) { vol_outside += vol; continue; }

            real dm = RHO_W * vol;
            for (int j=0; j<3; ++j) M1_fluent[j] += dm*xc_world[j];

            /* Fluent coordinates -> vessel/GVM coordinates */
            real xc_rel_world[3] = { xc_world[0]-cgF[0], xc_world[1]-cgF[1], xc_world[2]-cgF[2] };
            real xc_local[3]; quat_rotate_inverse(qF, xc_rel_world, xc_local);

            m_liq       += dm;
            M1_local[0] += dm * xc_local[0];
            M1_local[1] += dm * xc_local[1];
            M1_local[2] += dm * xc_local[2];
        } end_c_loop_int(c, t)
    }

    m_liq       = UDF_GSUM(m_liq);
    M1_local[0] = UDF_GSUM(M1_local[0]);
    M1_local[1] = UDF_GSUM(M1_local[1]);
    M1_local[2] = UDF_GSUM(M1_local[2]);
    vol_outside = UDF_GSUM(vol_outside);
    vol_total_full = UDF_GSUM(vol_total_full);
    discarded_vof_vol = UDF_GSUM(discarded_vof_vol);
    bad_cells = UDF_GSUM(bad_cells);
    out_of_range_vof_cells = UDF_GSUM(out_of_range_vof_cells);
    vessel_cells = UDF_GSUM(vessel_cells);
    vessel_mesh_volume = UDF_GSUM(vessel_mesh_volume);
    for (int j=0; j<3; ++j) {
        M1_fluent[j] = UDF_GSUM(M1_fluent[j]);
        vessel_mesh_moment[j] = UDF_GSUM(vessel_mesh_moment[j]);
    }
#if UDF_WALL_LOADS
    mx_m = UDF_GSUM(mx_m);
    mx_Ek = UDF_GSUM(mx_Ek);
    for (int j=0; j<3; ++j) {
        mx_S1[j] = UDF_GSUM(mx_S1[j]);
        mx_P[j]  = UDF_GSUM(mx_P[j]);
        mx_H[j]  = UDF_GSUM(mx_H[j]);
    }
    for (int j=0; j<6; ++j) mx_S2[j] = UDF_GSUM(mx_S2[j]);
    for (int q=0; q<2; ++q) {
        ph_rv[q] = UDF_GSUM(ph_rv[q]); ph_v[q] = UDF_GSUM(ph_v[q]);
        ph_min[q] = UDF_GMIN(ph_min[q]); ph_max[q] = UDF_GMAX(ph_max[q]);
    }
#endif
    if (bad_cells > 0.0 || vessel_cells < 1.0) {
        if (UDF_IO_NODE_P)
            Message("UDF ERROR: bad cells=%g, vessel cells=%g; "
                    "feed suppressed, inspect mesh/zone %d.\n",
                    bad_cells, vessel_cells, ZONE_VESSEL_LIQ);
        box22_fault("bad_cells_or_empty_vessel");
        return;
    }

    /* Actual cavity centroid and measured wall axes on every compute rank.
     * Position/angle discrepancies are diagnostics, never frame-switch gates. */
    real com_mesh_corr[3] = {0.0, 0.0, 0.0};
    real mesh_first_err = -1.0;   /* BOX_V2_1: cavity centroid vs MESH_CENTER_B, first output */
    double R_use[9], x_cav[3];    /* BOX_V2_1: actual vessel axes (columns) and cavity centroid */
    int orient_measured = 0;
    if (!mesh_R_valid) { box22_fault("no_measured_axes_for_COM"); return; }
    for (int j=0; j<9; ++j) R_use[j] = mesh_R[j];
    orient_measured = 1;
    {
        real mc[3], rel[3], loc[3];
        for (int j=0; j<3; ++j) {
            mc[j] = vessel_mesh_moment[j]/vessel_mesh_volume;
            rel[j] = mc[j] - cgF[j];
            x_cav[j] = mc[j];
        }
        quat_rotate_inverse(qF, rel, loc);
        if (mesh_ref_volume < 0.0) {
            mesh_ref_volume = vessel_mesh_volume;
            for (int j=0; j<3; ++j) mesh_ref_local[j] = loc[j];
            mesh_first_err = sqrt((loc[0]-MESH_CENTER_B[0])*(loc[0]-MESH_CENTER_B[0]) +
                                  (loc[1]-MESH_CENTER_B[1])*(loc[1]-MESH_CENTER_B[1]) +
                                  (loc[2]-MESH_CENTER_B[2])*(loc[2]-MESH_CENTER_B[2]));
        }
        /* BOX_V2_1: the COM below is referred to the actual walls, always: cavity
         * centroid minus MESH_CENTER_B, in the measured vessel axes (the same datum
         * and axes as the wall loads). No gate, no reference to the first output. */
    }

    /* ---------- 2) Внутренний перелив (Δ объёма вне зоны сосуда) ---------- */
    if (UDF_IO_NODE_P) {
        real delta = vol_outside - prev_vol_outside;
        spill_in_step = (delta > FLOW_EPS) ? delta : 0.0;
        prev_vol_outside = vol_outside;
    }
    UDF_BCAST_REAL(&spill_in_step, 1);

    /* ---------- 3) Потерянный из домена объём (диагностика дрейфа) ---------- */
    real vol_liq = (m_liq > 1e-12) ? m_liq / RHO_W : 0.0;
    real current_total = vol_liq + vol_outside;  /* в домене */
    if (vol_initial < 0.0) vol_initial = current_total;
    real vol_spill = (vol_initial > current_total) ? (vol_initial - current_total) : 0.0;

    /* ---------- 4) COM жидкости (локально) ---------- */
    real com_liq_L[3] = {0.0, 0.0, 0.0};
    if (m_liq > 1e-12) {
#if UDF_COM_MESH_CORRECTION
        /* BOX_V2_1: R^T (x_com - x_cavity) + MESH_CENTER_B */
        double dc[3];
        for (int j=0; j<3; ++j) dc[j] = M1_fluent[j]/m_liq - x_cav[j];
        for (int j=0; j<3; ++j) {
            com_liq_L[j] = R_use[j]*dc[0] + R_use[3+j]*dc[1] + R_use[6+j]*dc[2] + MESH_CENTER_B[j];
            com_mesh_corr[j] = M1_local[j]/m_liq - com_liq_L[j];   /* diagnostic: pose frame - walls */
        }
#else
        com_liq_L[0] = M1_local[0] / m_liq;
        com_liq_L[1] = M1_local[1] / m_liq;
        com_liq_L[2] = M1_local[2] / m_liq;
#endif
    }
    UDF_BCAST_REAL(com_liq_L, 3);

    /* ---------- 5) Инерция жидкости (локально, относительно com_liq_L) ---------- */
    real I_liq_L[6] = {0,0,0,0,0,0};
    thread_loop_c(t, d) {
        if (!FLUID_THREAD_P(t) || THREAD_ID(t) != ZONE_VESSEL_LIQ) continue;
        Thread *tw = THREAD_SUB_THREAD(t, WATER_PHASE_IDX);
        if (!tw) continue;

        begin_c_loop_int(c, t) {
            real vf = C_VOF(c, tw);
            if (vf < VOF_THR) continue;

            real dm = RHO_W * C_VOLUME(c, t) * vf;

            real xc_world[ND_ND]; C_CENTROID(xc_world, c, t);
            real xc_rel_world[3] = { xc_world[0]-cgF[0], xc_world[1]-cgF[1], xc_world[2]-cgF[2] };
            real xc_local[3];
#if UDF_COM_MESH_CORRECTION
            {   /* BOX_V2_1: same frame as com_liq_L (actual walls, measured axes) */
                const double dx[3] = {xc_world[0]-x_cav[0], xc_world[1]-x_cav[1], xc_world[2]-x_cav[2]};
                (void)xc_rel_world;
                for (int j=0; j<3; ++j)
                    xc_local[j] = R_use[j]*dx[0] + R_use[3+j]*dx[1] + R_use[6+j]*dx[2] + MESH_CENTER_B[j];
            }
#else
            quat_rotate_inverse(qF, xc_rel_world, xc_local);
#endif

            real xr[3] = { xc_local[0]-com_liq_L[0], xc_local[1]-com_liq_L[1], xc_local[2]-com_liq_L[2] };
            I_liq_L[0] += dm*(xr[1]*xr[1] + xr[2]*xr[2]);
            I_liq_L[1] += dm*(xr[0]*xr[0] + xr[2]*xr[2]);
            I_liq_L[2] += dm*(xr[0]*xr[0] + xr[1]*xr[1]);
            I_liq_L[3] -= dm*(xr[0]*xr[1]);
            I_liq_L[4] -= dm*(xr[1]*xr[2]);
            I_liq_L[5] -= dm*(xr[0]*xr[2]);
        } end_c_loop_int(c, t)
    }
    for (int i=0;i<6;i++) I_liq_L[i] = UDF_GSUM(I_liq_L[i]);

    /* BOX_V1: liquid COM relative to the actual walls (see above). */
    /* BOX_V2_1: com_liq_L is already relative to the actual walls (section 4). */

    /* ---------- 5b) BOX_V2: wall loads of this window (all ranks) ---------- */
    real F_wall_B[3] = {0,0,0}, M_wall_B[3] = {0,0,0};
    real F_slosh_B[3] = {0,0,0}, M_slosh_B[3] = {0,0,0};
    double E_slosh_kin = 0.0;
    int n_load = 0;
#if !UDF_WALL_LOADS
    (void)F_wall_B; (void)M_wall_B; (void)F_slosh_B; (void)M_slosh_B; (void)E_slosh_kin; (void)n_load;
#else
    double F_wall_F[3] = {0,0,0}, M_wall_F[3] = {0,0,0}, F_p_raw[3] = {0,0,0}, F_visc[3] = {0,0,0};
    double F_rig_F[3] = {0,0,0}, M_rig_F[3] = {0,0,0};
    double F_mom_F[3] = {NAN,NAN,NAN}, M_mom_F[3] = {NAN,NAN,NAN};
    double a_O[3] = {0,0,0}, alpha_F[3] = {0,0,0}, O_F[3], g_used[3], rho0 = 0.0, T_load = ld_T;
    const int steps_win = ld_steps, bad_win = ld_bad_steps;   /* BOX_V2_1 */
    const int rho_config_valid = box22_rho_valid((double)UDF_RHO_OPERATING);
    const double bad_faces_win = ld_bad_faces;
    {
#if UDF_GRAVITY_MODE > 0
        for (int j=0; j<3; ++j) g_used[j] = M_gravity[j];
#else
        /* fix1: mode 0 leaves Fluent gravity as saved in the golden case,
         * (0,0,-3.71) = GRAVITY_WORLD; the reference must use what Fluent uses. */
        for (int j=0; j<3; ++j) g_used[j] = GRAVITY_WORLD[j];
#endif
        /* No inference from C_R spread. An unset value disables load publication. */
        rho0 = rho_config_valid ? (double)UDF_RHO_OPERATING : 0.0;
        for (int j=0; j<3; ++j) O_F[j] = cgF[j] + ld_dO[j];
        double rc[3] = {0,0,0}, mrc[3] = {0,0,0}, vO[3];
        const double w[3] = {applied_wF[0], applied_wF[1], applied_wF[2]};
        /* velocity of the actual datum: the mesh turns about cgF */
        vO[0] = applied_vF[0] + (w[1]*ld_dO[2] - w[2]*ld_dO[1]);
        vO[1] = applied_vF[1] + (w[2]*ld_dO[0] - w[0]*ld_dO[2]);
        vO[2] = applied_vF[2] + (w[0]*ld_dO[1] - w[1]*ld_dO[0]);
        if (mx_m > 0.0) for (int j=0; j<3; ++j) { mrc[j] = mx_S1[j]; rc[j] = mx_S1[j]/mx_m; }
        if (ld_steps > 0 && T_load > 0.0 && mx_m > 0.0) {
            const double T = T_load, m = mx_m, V = vessel_mesh_volume;
            double cB[3];
            for (int a=0; a<3; ++a) cB[a] = ld_cB[a]/T; /* window mean, not end orientation */
            n_load = (bad_win == 0 && steps_win == SKIP && rho_config_valid) ? steps_win : 0;   /* BOX_V2_1: complete in every step */
            for (int j=0; j<3; ++j) {
                F_p_raw[j] = ld_Fp[j]/T;
                F_visc[j]  = ld_Fv[j]/T;
                F_wall_F[j] = F_p_raw[j] + F_visc[j] + rho0*V*g_used[j];
                a_O[j] = (vO[j] - win_vO_prev[j])/T;
                alpha_F[j] = (w[j] - win_w_prev[j])/T;
            }
            /* moment about O; the rho_0 field acts at the cavity centroid O + R cB */
            M_wall_F[0] = ld_M[0]/T + rho0*V*(cB[1]*g_used[2] - cB[2]*g_used[1]);
            M_wall_F[1] = ld_M[1]/T + rho0*V*(cB[2]*g_used[0] - cB[0]*g_used[2]);
            M_wall_F[2] = ld_M[2]/T + rho0*V*(cB[0]*g_used[1] - cB[1]*g_used[0]);
            /* the same mass frozen in the vessel. Velocity jumps act at the start of
             * the window (ZOH packets), gravity and the centripetal term over the
             * whole window: COM taken at the start (rs), average (rb), end (rc). */
            double rs[3], rb[3], ge[3], axr[3], wxr[3], wwxr[3], Iw[3], Ia[3], wIw[3];
            if (mom_prev_valid && mom_m_prev > 0.0) {
                for (int j=0; j<3; ++j) rs[j] = mom_mrc_prev[j]/mom_m_prev;
            } else {           /* first window: the vessel started from rest */
                double wr[3] = {w[1]*rc[2] - w[2]*rc[1], w[2]*rc[0] - w[0]*rc[2], w[0]*rc[1] - w[1]*rc[0]};
                for (int j=0; j<3; ++j) rs[j] = rc[j] - T*wr[j];
            }
            for (int j=0; j<3; ++j) { rb[j] = 0.5*(rs[j] + rc[j]); ge[j] = g_used[j] - a_O[j]; }
            axr[0] = alpha_F[1]*rs[2] - alpha_F[2]*rs[1];
            axr[1] = alpha_F[2]*rs[0] - alpha_F[0]*rs[2];
            axr[2] = alpha_F[0]*rs[1] - alpha_F[1]*rs[0];
            wxr[0] = w[1]*rb[2] - w[2]*rb[1];
            wxr[1] = w[2]*rb[0] - w[0]*rb[2];
            wxr[2] = w[0]*rb[1] - w[1]*rb[0];
            wwxr[0] = w[1]*wxr[2] - w[2]*wxr[1];
            wwxr[1] = w[2]*wxr[0] - w[0]*wxr[2];
            wwxr[2] = w[0]*wxr[1] - w[1]*wxr[0];
            for (int j=0; j<3; ++j) F_rig_F[j] = m*(ge[j] - axr[j] - wwxr[j]);
            (void)ge;
            {
                /* BOX_V2_1: inertia about O at the start of the window for the jump of
                 * omega (it acts at the start of the packet), window mean for w x I w. */
                double S2s[6], S2b[6];
                if (mom_prev_valid && mom_m_prev > 0.0) {
                    for (int j=0; j<6; ++j) S2s[j] = mom_S2_prev[j];
                } else {           /* first window: the vessel started from rest */
                    second_moments_back(mx_S2, w, T, S2s);
                }
                for (int j=0; j<6; ++j) S2b[j] = 0.5*(S2s[j] + mx_S2[j]);
                inertia_times(S2s, alpha_F, Ia);
                inertia_times(S2b, w, Iw);
            }
            wIw[0] = w[1]*Iw[2] - w[2]*Iw[1];
            wIw[1] = w[2]*Iw[0] - w[0]*Iw[2];
            wIw[2] = w[0]*Iw[1] - w[1]*Iw[0];
            /* M = m rb x g - m rs x a_O - I_O(start) alpha - w x I_O(mean) w */
            M_rig_F[0] = m*(rb[1]*g_used[2] - rb[2]*g_used[1]) - m*(rs[1]*a_O[2] - rs[2]*a_O[1]) - Ia[0] - wIw[0];
            M_rig_F[1] = m*(rb[2]*g_used[0] - rb[0]*g_used[2]) - m*(rs[2]*a_O[0] - rs[0]*a_O[2]) - Ia[1] - wIw[1];
            M_rig_F[2] = m*(rb[0]*g_used[1] - rb[1]*g_used[0]) - m*(rs[0]*a_O[1] - rs[1]*a_O[0]) - Ia[2] - wIw[2];
            {
                double tmp[3];   /* BOX_V2_1: to the measured vessel axes */
                for (int j=0; j<3; ++j) tmp[j] = F_wall_F[j];
                for (int j=0; j<3; ++j) F_wall_B[j] = R_use[j]*tmp[0] + R_use[3+j]*tmp[1] + R_use[6+j]*tmp[2];
                for (int j=0; j<3; ++j) tmp[j] = M_wall_F[j];
                for (int j=0; j<3; ++j) M_wall_B[j] = R_use[j]*tmp[0] + R_use[3+j]*tmp[1] + R_use[6+j]*tmp[2];
                for (int j=0; j<3; ++j) tmp[j] = F_wall_F[j] - F_rig_F[j];
                for (int j=0; j<3; ++j) F_slosh_B[j] = R_use[j]*tmp[0] + R_use[3+j]*tmp[1] + R_use[6+j]*tmp[2];
                for (int j=0; j<3; ++j) tmp[j] = M_wall_F[j] - M_rig_F[j];
                for (int j=0; j<3; ++j) M_slosh_B[j] = R_use[j]*tmp[0] + R_use[3+j]*tmp[1] + R_use[6+j]*tmp[2];
            }
            /* cross-check (CSV only): momentum balance of the cells */
            if (mom_prev_valid) {
                double mg[3];
                for (int j=0; j<3; ++j) {
                    F_mom_F[j] = m*g_used[j] - (mx_P[j] - mom_P_prev[j])/T;
                    mg[j] = 0.5*(mrc[j] + mom_mrc_prev[j]);
                }
                M_mom_F[0] = (mg[1]*g_used[2] - mg[2]*g_used[1]) - (mx_H[0]-mom_H_prev[0])/T
                             - (vO[1]*mx_P[2] - vO[2]*mx_P[1]);
                M_mom_F[1] = (mg[2]*g_used[0] - mg[0]*g_used[2]) - (mx_H[1]-mom_H_prev[1])/T
                             - (vO[2]*mx_P[0] - vO[0]*mx_P[2]);
                M_mom_F[2] = (mg[0]*g_used[1] - mg[1]*g_used[0]) - (mx_H[2]-mom_H_prev[2])/T
                             - (vO[0]*mx_P[1] - vO[1]*mx_P[0]);
            }
            E_slosh_kin = mx_Ek;
            for (int j=0; j<3; ++j) {
                if (!isfinite(F_wall_B[j]) || !isfinite(M_wall_B[j]) ||
                    !isfinite(F_slosh_B[j]) || !isfinite(M_slosh_B[j])) n_load = 0;
            }
            if (!isfinite(E_slosh_kin) || E_slosh_kin < 0.0) n_load = 0;
            if (n_load == 0) {   /* BOX_V2_1: incomplete loads are not published as data */
                for (int j=0; j<3; ++j) F_wall_B[j] = M_wall_B[j] = F_slosh_B[j] = M_slosh_B[j] = 0.0;
                E_slosh_kin = 0.0;
            }
        }
        /* window bookkeeping, every rank */
        for (int j=0; j<3; ++j) {
            mom_P_prev[j] = mx_P[j]; mom_H_prev[j] = mx_H[j]; mom_mrc_prev[j] = mrc[j];
            mom_S2_prev[j] = mx_S2[j]; mom_S2_prev[3+j] = mx_S2[3+j];
            if (j == 0) mom_m_prev = mx_m;
            win_vO_prev[j] = vO[j]; win_w_prev[j] = w[j];
            ld_Fp[j] = ld_Fv[j] = ld_M[j] = ld_cB[j] = 0.0;
        }
        mom_prev_valid = (mx_m > 0.0);
        ld_T = 0.0;
        ld_steps = 0;
        ld_bad_steps = 0;
        ld_bad_faces = 0.0;
    }
#endif

    if (!UDF_IO_NODE_P) {
        outflow_window = backflow_mix_window = 0.0;
        motion_calls_window = motion_updates_window = motion_repeats_window = 0;
        motion_max_calls_window = motion_rewinds_window = pose_after_motion_window = 0;
        return;
    }

    /* ---------- 6) Система «сосуд+жидкость» (локально) ---------- */
    real m_tot = M_VESSEL + m_liq;
    real com_sys_L[3] = {0,0,0};
    if (m_tot > 1e-12) {
        com_sys_L[0] = (M_VESSEL*vessel_offset[0] + m_liq*com_liq_L[0]) / m_tot;
        com_sys_L[1] = (M_VESSEL*vessel_offset[1] + m_liq*com_liq_L[1]) / m_tot;
        com_sys_L[2] = (M_VESSEL*vessel_offset[2] + m_liq*com_liq_L[2]) / m_tot;
    }

    real I_v_local[6] = { I_VES_XX, I_VES_YY, I_VES_ZZ, 0.0, 0.0, 0.0 };
    real d_l[3] = { com_liq_L[0]-com_sys_L[0], com_liq_L[1]-com_sys_L[1], com_liq_L[2]-com_sys_L[2] };
    real d_v[3] = { vessel_offset[0]-com_sys_L[0], vessel_offset[1]-com_sys_L[1], vessel_offset[2]-com_sys_L[2] };

    parallel_axis_shift(I_liq_L, m_liq, d_l);
    parallel_axis_shift(I_v_local, M_VESSEL, d_v);

    real I_tot_L[6];
    for (int i=0;i<6;i++) I_tot_L[i] = I_liq_L[i] + I_v_local[i];

    /* мировой COM системы (диагностика) */
    real Rcm[9]; quat_to_rot_matrix(Q, Rcm);
    real com_sys_W[3] = {
        Rcm[0]*com_sys_L[0] + Rcm[1]*com_sys_L[1] + Rcm[2]*com_sys_L[2] + CX,
        Rcm[3]*com_sys_L[0] + Rcm[4]*com_sys_L[1] + Rcm[5]*com_sys_L[2] + CY,
        Rcm[6]*com_sys_L[0] + Rcm[7]*com_sys_L[1] + Rcm[8]*com_sys_L[2] + CZ
    };

    /* ---------- 7) Запись в feed.dat ---------- */
    char feed_tmp[UDF_PATH_CAP];
    int path_len = snprintf(feed_tmp, sizeof(feed_tmp), "%s.tmp", feed_out);
    if (path_len < 0 || (size_t)path_len >= sizeof(feed_tmp)) {
        Message("UDF ERROR: feed path too long.\n");
        box22_report("feed_path_too_long");   /* fix1 */
        box22_publish_failed = 1;
        return;
    }
    int published = 0;
    FILE *fp = fopen(feed_tmp, "w");
    if (fp) {
        int written = fprintf(fp,
            "%.9e "                               /* time */
            "%.9e %.9e "                          /* m_tot, m_liq */
            "%.9e %.9e %.9e "                     /* com_liq_L */
            "%.9e %.9e %.9e %.9e %.9e %.9e "      /* I_tot_L (xx yy zz xy yz xz) */
            "%.9e "                               /* spill_in_step */
            "%.9e %.9e %.9e",                     /* com_sys_W (diag) */
            CURRENT_TIME,
            m_tot, m_liq,
            com_liq_L[0], com_liq_L[1], com_liq_L[2],
            I_tot_L[0], I_tot_L[1], I_tot_L[2], I_tot_L[3], I_tot_L[4], I_tot_L[5],
            spill_in_step,
            com_sys_W[0], com_sys_W[1], com_sys_W[2]
        );
#if UDF_WALL_LOADS
        /* Fields 17-28: window-mean loads resolved in endpoint body axes.
         * Field 29: instantaneous endpoint kinetic energy. Field 30: valid steps. */
        if (written > 0)
            written = fprintf(fp,
                " %.9e %.9e %.9e %.9e %.9e %.9e"  /* F_wall_B, M_wall_O_B */
                " %.9e %.9e %.9e %.9e %.9e %.9e"  /* F_slosh_B, M_slosh_O_B */
                " %.9e %d",                       /* E_slosh_kin, n_steps */
                F_wall_B[0], F_wall_B[1], F_wall_B[2], M_wall_B[0], M_wall_B[1], M_wall_B[2],
                F_slosh_B[0], F_slosh_B[1], F_slosh_B[2], M_slosh_B[0], M_slosh_B[1], M_slosh_B[2],
                E_slosh_kin, n_load);
#endif
        if (written > 0) written = fprintf(fp, "\n");
        int io_bad = ferror(fp);
        int closed = fclose(fp);
        if (written > 0 && !io_bad && closed == 0 && rename(feed_tmp, feed_out) == 0) {
            FILE *fl = fopen(flag_out, "w");
            if (fl) published = (fclose(fl) == 0);
        }
        if (!published)
            Message("UDF ERROR: feed publication failed (errno=%d).\n", errno);

#if UDF_WALL_LOADS
        (void)vol_spill;
        Message("feed.dat t=%.3e  m_liq=%.3f kg  |F_slosh|=%.2f mN  |M_slosh|=%.3f mN*m  E_kin=%.3g uJ%s\n",
                CURRENT_TIME, m_liq,
                1.0e3*sqrt(F_slosh_B[0]*F_slosh_B[0] + F_slosh_B[1]*F_slosh_B[1] + F_slosh_B[2]*F_slosh_B[2]),
                1.0e3*sqrt(M_slosh_B[0]*M_slosh_B[0] + M_slosh_B[1]*M_slosh_B[1] + M_slosh_B[2]*M_slosh_B[2]),
                1.0e6*E_slosh_kin, n_load ? "" : "  (loads n/a)");
#else
        Message("feed.dat t=%.3e  m_liq=%.3f kg  dV_out_window=%.3e  V_out=%.3e  dV_in=%.3e  vol_spill=%.3e\n",
                CURRENT_TIME, m_liq, outflow_window, spill_out_total, spill_in_step, vol_spill);
#endif
    } else {
        Message("Warning: cannot open %s for writing (errno=%d)\n", feed_tmp, errno);
    }

    /* One row per output packet, raw SI values, no clipping or smoothing.
     * Motion counters describe this IO rank only, not an MPI sum.
     * time_wall_s, pid and reset_seq distinguish appended runs/episodes.
     * mesh_c* are volume-weighted centroids of the whole vessel CELL ZONE,
     * not DT_CG and not the liquid COM. Their motion helps inspect remeshing. */
    real diag_dt = (prev_diag_time >= 0.0) ? CURRENT_TIME-prev_diag_time : 0.0;
    real delta_total = (prev_total_full >= 0.0) ? vol_total_full-prev_total_full : 0.0;
    real com_fluent[3] = {0,0,0}, mesh_centroid[3] = {0,0,0};
    real delta_com[3] = {0,0,0};
    for (int j=0; j<3; ++j) {
        if (m_liq > 1.0e-12) com_fluent[j] = M1_fluent[j]/m_liq;
        if (vessel_mesh_volume > 0.0) mesh_centroid[j] = vessel_mesh_moment[j]/vessel_mesh_volume;
        if (prev_diag_time >= 0.0) delta_com[j] = com_liq_L[j]-prev_com_local[j];
    }
    real vF_diag[3], wF_diag[3], gF_required[3], mesh_local[3], mesh_delta_local[3];
    real mesh_rel_F[3] = {mesh_centroid[0]-cgF[0],mesh_centroid[1]-cgF[1],mesh_centroid[2]-cgF[2]};
    world_vector_to_fluent(VELOCITY, vF_diag);
    world_vector_to_fluent(OMEGA, wF_diag);
    world_vector_to_fluent(GRAVITY_WORLD, gF_required);
    quat_rotate_inverse(qF, mesh_rel_F, mesh_local);
    if (mesh_ref_volume < 0.0) {
        mesh_ref_volume = vessel_mesh_volume;
        for (int j=0;j<3;++j) mesh_ref_local[j] = mesh_local[j];
    }
    for (int j=0;j<3;++j) mesh_delta_local[j] = mesh_local[j]-mesh_ref_local[j];
    real mesh_volume_ratio = (mesh_ref_volume > 0.0) ? vessel_mesh_volume/mesh_ref_volume : 0.0;

    /* BOX_V1: gravity actually used by Fluent, start tilt, mesh position in
     * vessel axes, vessel velocity in vessel axes. IO rank only. */
    real gravity_case[3] = {NAN, NAN, NAN};
#if UDF_GRAVITY_MODE > 0
    gravity_case[0] = M_gravity[0];
    gravity_case[1] = M_gravity[1];
    gravity_case[2] = M_gravity[2];
#endif
    const real down_F[3] = {0.0, 0.0, -1.0};
    real gravity_tilt_deg = angle_between_deg(gF_required, down_F);
    real mesh_err_vec[3] = {mesh_local[0]-MESH_CENTER_B[0], mesh_local[1]-MESH_CENTER_B[1],
                            mesh_local[2]-MESH_CENTER_B[2]};
    real mesh_center_err = sqrt(mesh_err_vec[0]*mesh_err_vec[0] +
                                mesh_err_vec[1]*mesh_err_vec[1] +
                                mesh_err_vec[2]*mesh_err_vec[2]);
    real vB_diag[3];
    quat_rotate_inverse(qF, vF_diag, vB_diag);
#if UDF_WALL_LOADS
    if (!axes_warning_shown && mesh_rot_lag_deg > AXES_WARN_DEG) {
        Message("BOX_V2_2 WARNING: mesh/pose lag %.3f deg; measured wall axes retained.\n", mesh_rot_lag_deg);
        axes_warning_shown = 1;
    }
    if (!rho_warning_shown && !rho_config_valid) {
        Message("BOX_V2_2 ERROR: UDF_RHO_OPERATING is UNSET/invalid. Load fields are zero, "
                "field 30 = 0. Set the actual Fluent operating density using configure_case.py.\n");
        rho_warning_shown = 1;
    }
#endif
    if (mesh_first_err > MESH_FIRST_TOL)   /* BOX_V2_1: once per episode */
        Message("UDF WARNING: at the first output the cavity centroid is %.3f mm from "
                "MESH_CENTER_B in vessel axes: set MESH_CENTER_B and P_GOLDEN for this mesh "
                "(COM and wall loads are referred to it).\n", 1.0e3*mesh_first_err);
    if (mesh_center_err > MESH_CHECK_TOL && !mesh_warning_shown) {
        Message("UDF WARNING: vessel zone centroid is %.2f mm off its place in vessel "
                "axes (%.4g %.4g %.4g) m: golden case not reloaded, or the mesh does "
                "not follow the pose.\n", 1.0e3*mesh_center_err,
                mesh_local[0], mesh_local[1], mesh_local[2]);
        mesh_warning_shown = 1;
    }
#if UDF_GRAVITY_MODE > 0
    if (!gravity_warning_shown &&
        angle_between_deg(gravity_case, gF_required) > GRAVITY_TOL_DEG) {
        Message("UDF WARNING: Fluent gravity (%.6g %.6g %.6g) differs from the required "
                "(%.6g %.6g %.6g) by %.2f deg%s.\n",
                gravity_case[0], gravity_case[1], gravity_case[2],
                gF_required[0], gF_required[1], gF_required[2],
                angle_between_deg(gravity_case, gF_required),
                (UDF_GRAVITY_MODE == 2) ? " (set by the UDF, changed back by Fluent)" : "");
        gravity_warning_shown = 1;
    }
#endif

#if UDF_WALL_LOADS
    /* BOX_V2: one-time checks per episode (IO rank) */
    if (!load_warning_shown && n_load == 0) {
        Message("UDF WARNING: wall loads not available in this window, field 30 = 0 and "
                "fields 17-29 = 0 (bad steps %d of %d; wall zones found %d of %d; "
                "|sum A|/sum|A| = %.2e; faces without SV_WALL_SHEAR %d). Check WALL_IDS, "
                "or set UDF_WALL_SHEAR 0.\n",
                bad_win, steps_win, ld_walls, N_WALLS, ld_closure, ld_shear_missing);
        load_warning_shown = 1;
    }
    if (!load_first_shown && n_load > 0) {
        Message("BOX_V2_1: first window: F_wall = (%.4g %.4g %.4g) N, frozen liquid "
                "m(g - a) = (%.4g %.4g %.4g) N (Fluent axes; nearly equal if the liquid starts "
                "at rest with the vessel); wall area %.4g m^2, rho_0 %.4g kg/m^3%s.\n",
                F_wall_F[0], F_wall_F[1], F_wall_F[2],
                F_rig_F[0], F_rig_F[1], F_rig_F[2], ld_area, rho0,
                rho_config_valid ? " (explicit operating density)" : " (UNSET)");
        load_first_shown = 1;
    }
#endif

    const char *diag_enable = resolve_path_env("UDF_DIAG_ENABLE", "1");
    if (strcmp(diag_enable, "0") != 0) {
        char diag_default[UDF_PATH_CAP];
        int npath = snprintf(diag_default, sizeof(diag_default), "%s.box_v2_2.csv", feed_out);
        if (npath >= 0 && (size_t)npath < sizeof(diag_default)) {
            const char *diag_path = resolve_path_env("UDF_DIAG_OUT", diag_default);
            struct stat ds;
            int needs_header = (stat(diag_path, &ds) != 0 || ds.st_size == 0);
            FILE *df = fopen(diag_path, "a");
            if (df) {
                if (needs_header) fprintf(df,
                    "time_wall_s,pid,reset_seq,pose_seq,t_s,dt_output_s,published,"
                    "m_liq_kg,V_inside_m3,V_outside_m3,V_total_filtered_m3,V_total_full_m3,"
                    "dV_total_full_m3,V_below_vof_threshold_m3,dV_spill_signal_m3,"
                    "outflow_window_est_m3,outflow_total_est_m3,backflow_mix_window_kg,"
                    "COM_F_x_m,COM_F_y_m,COM_F_z_m,COM_L_x_m,COM_L_y_m,COM_L_z_m,"
                    "delta_COM_L_x_m,delta_COM_L_y_m,delta_COM_L_z_m,"
                    "C_x_m,C_y_m,C_z_m,Q_w,Q_x,Q_y,Q_z,"
                    "C0_x_m,C0_y_m,C0_z_m,Q0_w,Q0_x,Q0_y,Q0_z,"
                    "v_x_m_s,v_y_m_s,v_z_m_s,omega_x_rad_s,omega_y_rad_s,omega_z_rad_s,"
                    "pose_correction_m,pose_correction_rad,"
                    "motion_calls,motion_updates,motion_repeats,max_calls_same_time,"
                    "motion_rewinds,pose_after_motion_same_time,vessel_cells,"
                    "vessel_mesh_volume_m3,mesh_cx_m,mesh_cy_m,mesh_cz_m,vof_out_of_range_cells,"
                    "C_F_x_m,C_F_y_m,C_F_z_m,Q_FB_w,Q_FB_x,Q_FB_y,Q_FB_z,"
                    "v_F_x_m_s,v_F_y_m_s,v_F_z_m_s,omega_F_x_rad_s,omega_F_y_rad_s,omega_F_z_rad_s,"
                    "gravity_F_required_x,gravity_F_required_y,gravity_F_required_z,"
                    "P_GOLDEN_x_m,P_GOLDEN_y_m,P_GOLDEN_z_m,"
                    "mesh_center_L_x_m,mesh_center_L_y_m,mesh_center_L_z_m,"
                    "mesh_center_delta_L_x_m,mesh_center_delta_L_y_m,mesh_center_delta_L_z_m,mesh_volume_ratio,"
                    "gravity_case_x,gravity_case_y,gravity_case_z,gravity_tilt_deg,"
                    "mesh_center_err_m,v_B_x_m_s,v_B_y_m_s,v_B_z_m_s,"
                    "com_mesh_corr_x_m,com_mesh_corr_y_m,com_mesh_corr_z_m");
#if UDF_WALL_LOADS
                if (needs_header) fputs(
                    ",F_wall_F_x,F_wall_F_y,F_wall_F_z,M_wall_O_F_x,M_wall_O_F_y,M_wall_O_F_z,"
                    "F_p_raw_F_x,F_p_raw_F_y,F_p_raw_F_z,F_visc_F_x,F_visc_F_y,F_visc_F_z,"
                    "F_rigid_F_x,F_rigid_F_y,F_rigid_F_z,M_rigid_O_F_x,M_rigid_O_F_y,M_rigid_O_F_z,"
                    "F_mom_F_x,F_mom_F_y,F_mom_F_z,M_mom_O_F_x,M_mom_O_F_y,M_mom_O_F_z,"
                    "F_wall_B_x,F_wall_B_y,F_wall_B_z,M_wall_O_B_x,M_wall_O_B_y,M_wall_O_B_z,"
                    "F_slosh_B_x,F_slosh_B_y,F_slosh_B_z,M_slosh_O_B_x,M_slosh_O_B_y,M_slosh_O_B_z,"
                    "a_O_F_x,a_O_F_y,a_O_F_z,alpha_F_x,alpha_F_y,alpha_F_z,O_F_x,O_F_y,O_F_z,"
                    "gravity_used_F_x,gravity_used_F_y,gravity_used_F_z,"
                    "m_mix_kg,rho_operating,E_slosh_kin_J,wall_area_m2,wall_closure,"
                    "n_walls,n_load_steps,T_load_s,loads_valid,bad_load_steps,shear_missing_faces,"
                    "rho_config_valid,orient_measured,mesh_rot_lag_deg,"
                    "udf_schema,run_start_wall_s,n_load_steps_raw,nonfinite_load_faces,axes_geometry_error,"
                    "R_FB_00,R_FB_01,R_FB_02,R_FB_10,R_FB_11,R_FB_12,R_FB_20,R_FB_21,R_FB_22,"
                    "cfg_rho_operating,cfg_rho_liquid,cfg_shell_in_feed,cfg_wall_shear,cfg_gravity_mode,"
                    "rho_liquid_mean_kg_m3,rho_liquid_min_kg_m3,rho_liquid_max_kg_m3,"
                    "m_gvm_kg,COM_GVM_B_x_m,COM_GVM_B_y_m,COM_GVM_B_z_m,"
                    "I_GVM_xx,I_GVM_yy,I_GVM_zz,I_GVM_xy,I_GVM_yz,I_GVM_xz,"
                    "shell_mass_kg,shell_COM_B_x_m,shell_COM_B_y_m,shell_COM_B_z_m,"
                    "cavity_center_B_x_m,cavity_center_B_y_m,cavity_center_B_z_m,"
                    "liquid_volume_unfiltered_m3,liquid_mass_actual_kg,cfd_dt_s,expected_skip,"
                    "applied_v_F_x,applied_v_F_y,applied_v_F_z,applied_w_F_x,applied_w_F_y,applied_w_F_z", df);
#endif
                if (needs_header) fputc('\n', df);
                fprintf(df, "%ld,%ld,%d,%d,%.12e,%.12e,%d",
                        (long)time(NULL),(long)getpid(),reset_seq,pose_seq,
                        CURRENT_TIME,diag_dt,published);
                const real values[] = {
                    m_liq,vol_liq,vol_outside,current_total,vol_total_full,delta_total,
                    discarded_vof_vol,spill_in_step,outflow_window,spill_out_total,backflow_mix_window,
                    com_fluent[0],com_fluent[1],com_fluent[2],com_liq_L[0],com_liq_L[1],com_liq_L[2],
                    delta_com[0],delta_com[1],delta_com[2],CX,CY,CZ,Q[0],Q[1],Q[2],Q[3],
                    C0[0],C0[1],C0[2],Q0[0],Q0[1],Q0[2],Q0[3],
                    VELOCITY[0],VELOCITY[1],VELOCITY[2],OMEGA[0],OMEGA[1],OMEGA[2],
                    pose_correction_m,pose_correction_rad
                };
                for (size_t j=0;j<sizeof(values)/sizeof(values[0]);++j)
                    fprintf(df,",%.12e",(double)values[j]);
                fprintf(df,",%d,%d,%d,%d,%d,%d,%.0f,%.12e,%.12e,%.12e,%.12e,%.0f",
                    motion_calls_window,motion_updates_window,motion_repeats_window,
                    motion_max_calls_window,motion_rewinds_window,pose_after_motion_window,
                    vessel_cells,vessel_mesh_volume,mesh_centroid[0],mesh_centroid[1],mesh_centroid[2],
                    out_of_range_vof_cells);
                const real frame_values[] = {
                    cgF[0],cgF[1],cgF[2],qF[0],qF[1],qF[2],qF[3],
                    vF_diag[0],vF_diag[1],vF_diag[2],wF_diag[0],wF_diag[1],wF_diag[2],
                    gF_required[0],gF_required[1],gF_required[2],P_GOLDEN[0],P_GOLDEN[1],P_GOLDEN[2],
                    mesh_local[0],mesh_local[1],mesh_local[2],
                    mesh_delta_local[0],mesh_delta_local[1],mesh_delta_local[2],mesh_volume_ratio
                };
                for (size_t j=0;j<sizeof(frame_values)/sizeof(frame_values[0]);++j)
                    fprintf(df,",%.12e",(double)frame_values[j]);
                const real box_values[] = {   /* BOX_V1 */
                    gravity_case[0],gravity_case[1],gravity_case[2],gravity_tilt_deg,
                    mesh_center_err,vB_diag[0],vB_diag[1],vB_diag[2],
                    com_mesh_corr[0],com_mesh_corr[1],com_mesh_corr[2]
                };
                for (size_t j=0;j<sizeof(box_values)/sizeof(box_values[0]);++j)
                    fprintf(df,",%.12e",(double)box_values[j]);
#if UDF_WALL_LOADS
                const double v2_values[] = {   /* BOX_V2 */
                    F_wall_F[0],F_wall_F[1],F_wall_F[2],M_wall_F[0],M_wall_F[1],M_wall_F[2],
                    F_p_raw[0],F_p_raw[1],F_p_raw[2],F_visc[0],F_visc[1],F_visc[2],
                    F_rig_F[0],F_rig_F[1],F_rig_F[2],M_rig_F[0],M_rig_F[1],M_rig_F[2],
                    F_mom_F[0],F_mom_F[1],F_mom_F[2],M_mom_F[0],M_mom_F[1],M_mom_F[2],
                    F_wall_B[0],F_wall_B[1],F_wall_B[2],M_wall_B[0],M_wall_B[1],M_wall_B[2],
                    F_slosh_B[0],F_slosh_B[1],F_slosh_B[2],M_slosh_B[0],M_slosh_B[1],M_slosh_B[2],
                    a_O[0],a_O[1],a_O[2],alpha_F[0],alpha_F[1],alpha_F[2],O_F[0],O_F[1],O_F[2],
                    g_used[0],g_used[1],g_used[2],
                    mx_m,rho0,E_slosh_kin,ld_area,ld_closure
                };
                for (size_t j=0;j<sizeof(v2_values)/sizeof(v2_values[0]);++j)
                    fprintf(df,",%.12e",v2_values[j]);
                fprintf(df,",%d,%d,%.12e,%d,%d,%d,%d",ld_walls,n_load,T_load,n_load > 0,
                        bad_win,ld_shear_missing,rho_config_valid);
                fprintf(df,",%d,%.12e",orient_measured,mesh_rot_lag_deg);
                fprintf(df, ",220,%ld,%d,%.12e,%.12e", run_start_wall_s, steps_win, bad_faces_win, mesh_axes_error);
                for (int j=0; j<9; ++j) fprintf(df, ",%.12e", R_use[j]);
                const double box22_values[] = {
                    (double)UDF_RHO_OPERATING, RHO_W, UDF_SHELL_IN_FEED, UDF_WALL_SHEAR, UDF_GRAVITY_MODE,
                    ph_v[WATER_PHASE_IDX] > 0.0 ? ph_rv[WATER_PHASE_IDX]/ph_v[WATER_PHASE_IDX] : NAN,
                    ph_min[WATER_PHASE_IDX], ph_max[WATER_PHASE_IDX],
                    m_tot, com_sys_L[0], com_sys_L[1], com_sys_L[2],
                    I_tot_L[0], I_tot_L[1], I_tot_L[2], I_tot_L[3], I_tot_L[4], I_tot_L[5],
                    M_VESSEL, vessel_offset[0], vessel_offset[1], vessel_offset[2],
                    MESH_CENTER_B[0], MESH_CENTER_B[1], MESH_CENTER_B[2],
                    ph_v[WATER_PHASE_IDX], ph_rv[WATER_PHASE_IDX], dt, SKIP,
                    applied_vF[0], applied_vF[1], applied_vF[2], applied_wF[0], applied_wF[1], applied_wF[2]
                };
                for (size_t j=0; j<sizeof(box22_values)/sizeof(box22_values[0]); ++j)
                    fprintf(df, ",%.12e", box22_values[j]);
#endif
                fputc('\n',df);
                int diag_bad = ferror(df);
                if (fclose(df) != 0) diag_bad = 1;
                if (diag_bad && !diagnostic_warning_shown) {
                    Message("UDF Warning: cannot finish diagnostic CSV write.\n");
                    diagnostic_warning_shown = 1;
                }
            } else if (!diagnostic_warning_shown) {
                Message("UDF Warning: cannot open diagnostic CSV %s (errno=%d).\n",diag_path,errno);
                diagnostic_warning_shown = 1;
            }
        }
    }
    if (!published) {   /* fix1: IO rank only; all ranks stop at the next reduction */
        box22_report("feed_publication_failed");
        box22_publish_failed = 1;
    }
    prev_total_full = vol_total_full;
    prev_diag_time = CURRENT_TIME;
    for (int j=0;j<3;++j) prev_com_local[j] = com_liq_L[j];
    motion_calls_window = motion_updates_window = motion_repeats_window = 0;
    motion_max_calls_window = motion_rewinds_window = pose_after_motion_window = 0;
    outflow_window = backflow_mix_window = 0.0;
#endif /* !RP_HOST */
}


