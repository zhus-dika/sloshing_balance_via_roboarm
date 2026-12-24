"""Syntax/preprocessor checks only. These stubs do NOT validate Fluent's API or MPI."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
STUB=r'''
#ifndef TEST_UDF_H
#define TEST_UDF_H
#include <stdio.h>
typedef double real;
typedef int face_t;
typedef int cell_t;
typedef struct {int id;} Thread;
typedef struct {int id;} Domain;
typedef struct {real cg[3],q[4];} Dynamic_Thread;
#define ND_ND 3
#define RP_3D 1
#define RP_DOUBLE 1
#define I_AM_NODE_ZERO_P 1
#define DEFINE_ADJUST(n,d) void n(Domain *d)
#define DEFINE_EXECUTE_AT_END(n) void n(void)
#define DEFINE_CG_MOTION(n,d,v,w,t,h) void n(Dynamic_Thread *d,real *v,real *w,real t,real h)
#define DT_CG(d) ((d)->cg)
#define DT_Q(d) ((d)->q)
#define NV_S(a,op,b) do {for(int jj=0;jj<3;++jj) (a)[jj] op (b);}while(0)
#define NV_V(a,op,b) do {for(int jj=0;jj<3;++jj) (a)[jj] op (b)[jj];}while(0)
#define PRF_GRSUM1(a) (a)
#define PRF_GRLOW1(a) (a)
#define PRF_GRHIGH1(a) (a)
#define PRF_BCAST_REAL(a,n,r) ((void)0)
#define PRF_BCAST_INT(a,n,r) ((void)0)
#define Message printf
#define CURRENT_TIME stub_time
extern real stub_time;
extern real M_gravity[3];
extern real stub_vector[3];
static real RP_Get_Real(const char *s) {(void)s;return .0005;}
static Domain *Get_Domain(int i) {(void)i;return (Domain*)0;}
static Thread *Lookup_Thread(Domain *d,int i) {(void)d;(void)i;return (Thread*)0;}
#define thread_loop_c(t,d) for((t)=(Thread*)0;(t)!=0;(t)=0)
#define begin_c_loop_int(c,t) for((c)=0;(c)<0;++(c))
#define end_c_loop_int(c,t)
#define begin_f_loop(f,t) for((f)=0;(f)<0;++(f))
#define end_f_loop(f,t)
#define FLUID_THREAD_P(t) 1
#define THREAD_SUB_THREAD(t,i) (t)
#define THREAD_T0(t) (t)
#define THREAD_ID(t) 2
#define THREAD_STORAGE(t,s) ((void*)1)
#define NNULLP(a) ((a)!=0)
#define PRINCIPAL_FACE_P(f,t) 1
#define SV_WALL_SHEAR 1
#define F_STORAGE_R_N3V(f,t,s) stub_vector
#define F_AREA(a,f,t) NV_S(a,=,1.)
#define F_CENTROID(a,f,t) NV_S(a,=,1.)
#define C_CENTROID(a,c,t) NV_S(a,=,1.)
#define F_P(f,t) 1.
#define F_FLUX(f,t) 1.
#define F_C0(f,t) 0
#define C_VOLUME(c,t) 1.
#define C_VOF(c,t) 1.
#define C_R(c,t) 1.
#define C_U(c,t) 0.
#define C_V(c,t) 0.
#define C_W(c,t) 0.
#endif
'''


class SyntaxTests(unittest.TestCase):
    def test_serial_host_node_and_shell_branches(self):
        with tempfile.TemporaryDirectory(prefix='box22_syntax_') as folder:
            p=Path(folder)
            (p/'udf.h').write_text(STUB)
            (p/'sg.h').write_text('#include "udf.h"\n')
            (p/'mem.h').write_text('#include "udf.h"\n')
            source=p/'tested.c'
            shutil.copyfile(ROOT/'io_fluent-simulink_udf_vessel-box_BOX_V2_2.c',source)
            for shell in [0,1]:
                (p/'box_case_config.h').write_text(f'''#define UDF_RHO_OPERATING 0.0
#define UDF_SHELL_IN_FEED {shell}
#define SHELL_M .035
#define SHELL_IXX .00005
#define SHELL_IYY .00007
#define SHELL_IZZ .00006
#define SHELL_COM_Z .05
''')
                for host,node in [(0,0),(1,0),(0,1)]:
                    with self.subTest(shell=shell,host=host,node=node):
                        run=subprocess.run(['gcc','-std=gnu99','-fsyntax-only',
                            '-Werror=implicit-function-declaration','-Werror=incompatible-pointer-types',
                            f'-DRP_HOST={host}',f'-DRP_NODE={node}','-I',str(p),str(source)],
                            capture_output=True,text=True)
                        self.assertEqual(run.returncode,0,run.stderr)


if __name__=='__main__': unittest.main()
