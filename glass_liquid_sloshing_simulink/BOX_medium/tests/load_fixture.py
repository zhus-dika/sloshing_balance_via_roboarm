"""Analytical fixtures for unchanged computation blocks extracted from BOX_V2_2.

Extracts the unchanged C load block and helpers, using plain-C inputs, not Fluent mocks.
Exact rigid-body momentum changes supply independent reference wall loads.
This does not test Fluent API compatibility or the flow solver.
"""
from pathlib import Path
import ctypes as ct
import json
import subprocess
import tempfile
import numpy as np
from scipy.spatial.transform import Rotation

PACKAGE = Path(__file__).resolve().parents[1]
TEMP = tempfile.TemporaryDirectory(prefix='box22_math_')
ROOT = Path(TEMP.name)
SRC = PACKAGE / 'io_fluent-simulink_udf_vessel-box_BOX_V2_2.c'
s = SRC.read_text()
start = s.index('    double F_wall_F[3]')
end = s.index('\n#endif', s.index('        ld_steps = 0;', start))
block = s[start:end]
fields = {
    'ld_Fp':3, 'ld_Fv':3, 'ld_M':3, 'ld_dO':3,
    'ld_T':1, 'ld_steps':1, 'ld_bad_steps':1, 'ld_cB':3, 'ld_bad_faces':1,
    'win_vO_prev':3, 'win_w_prev':3,
    'mom_P_prev':3, 'mom_H_prev':3, 'mom_mrc_prev':3,
    'mom_m_prev':1, 'mom_prev_valid':1, 'mom_S2_prev':6, 'R_use':9,
    'applied_vF':3, 'applied_wF':3, 'cgF':3, 'qF':4,
    'M_gravity':3, 'GRAVITY_WORLD':3, 'MESH_CENTER_B':3,
    'mx_m':1, 'mx_S1':3, 'mx_S2':6, 'mx_P':3, 'mx_H':3,
    'mx_Ek':1, 'ph_rv':2, 'ph_v':2, 'vessel_mesh_volume':1,
    'rho_override':1, 'ph_min':2, 'ph_max':2,
}
ints = {'ld_steps', 'mom_prev_valid', 'ld_bad_steps'}
decl = '\n'.join(f"{'int' if k in ints else 'double'} {k}" + (f'[{n}]' if n>1 else '') + ';' for k,n in fields.items())
locals_ = '\n'.join((f'double {k}[{n}]; memcpy({k}, in->{k}, sizeof({k}));' if n>1 else f"{'int' if k in ints else 'double'} {k}=in->{k};") for k,n in fields.items() if k!='rho_override')
helpers = r'''
typedef double real;
static void quat_rotate(const real q[4], const real v[3], real out[3]) {
    real w=q[0], x=q[1], y=q[2], z=q[3];
    out[0]=(1-2*y*y-2*z*z)*v[0]+(2*x*y-2*w*z)*v[1]+(2*x*z+2*w*y)*v[2];
    out[1]=(2*x*y+2*w*z)*v[0]+(1-2*x*x-2*z*z)*v[1]+(2*y*z-2*w*x)*v[2];
    out[2]=(2*x*z-2*w*y)*v[0]+(2*y*z+2*w*x)*v[1]+(1-2*x*x-2*y*y)*v[2];
}
static void quat_rotate_inverse(const real q[4], const real v[3], real out[3]) {
    real qc[4]={q[0],-q[1],-q[2],-q[3]}; quat_rotate(qc,v,out);
}
'''
helpers += s[s.index('static void inertia_times'):s.index('\n#endif',s.index('static void inertia_times'))] + '\n'
helpers += s[s.index('/* BOX22_PURE_BEGIN'):s.index('/* BOX22_PURE_END')] + '\n'
outputs = ['F_slosh_B','M_slosh_B','F_wall_F','M_wall_F','F_rig_F','M_rig_F','F_mom_F','M_mom_F']
tail = '\n'.join(f'for(int j=0;j<3;++j) out[{3*i}+j]={k}[j];' for i,k in enumerate(outputs))
tail += '\nout[24]=rho0; out[25]=rho_config_valid; out[26]=n_load; out[27]=E_slosh_kin;\n'
c = '#define AXES_GEOM_TOL 1.0e-5\n#define SKIP 20\n#include <math.h>\n#include <string.h>\n#define UDF_GRAVITY_MODE 2\n#define UDF_RHO_OPERATING (in->rho_override)\n'+helpers+'\ntypedef struct {\n'+decl+'\n} Input;\nvoid evaluate(const Input *in, double *out) {\n'+locals_+'\nreal F_wall_B[3]={0}, M_wall_B[3]={0}, F_slosh_B[3]={0}, M_slosh_B[3]={0};\ndouble E_slosh_kin=0; int n_load=0;\n'+block+'\n'+tail+'\n}\n'
c += '\nint evaluate_axes(const double *a,const double *areas,double *R,double *err) {return box22_axes(a,areas,R,err); }\n'
a=s.index('    double R_use[9]')
frame_block=s[a:s.index('    {\n        real mc[3]',a)]
a=s.index('    real com_liq_L[3]')
com_block=s[a:s.index('    UDF_BCAST_REAL(com_liq_L, 3);',a)]
c += r'''
#define UDF_COM_MESH_CORRECTION 1
static void box22_fault(const char *reason) {(void)reason;}
void evaluate_COM(const double *Ractual,const double *origin,const double *comB,double *out) {
    double ax9[9], areas[3]={.014,.02,.014}, mesh_R[9], error;
    for(int a=0;a<3;++a) for(int j=0;j<3;++j) ax9[3*a+j]=areas[a]*Ractual[3*j+a];
    int mesh_R_valid=box22_axes(ax9,areas,mesh_R,&error);
    double m_liq=1.,M1_fluent[3],M1_local[3],MESH_CENTER_B[3]={0,0,.05},com_mesh_corr[3];
    for(int j=0;j<3;++j) out[j]=NAN;
'''+frame_block+r'''
    for(int j=0;j<3;++j) {
        x_cav[j]=origin[j];M1_fluent[j]=origin[j];
        for(int k=0;k<3;++k) {
            x_cav[j]+=Ractual[3*j+k]*MESH_CENTER_B[k];
            M1_fluent[j]+=Ractual[3*j+k]*comB[k];
        }
        M1_local[j]=M1_fluent[j];
    }
'''+com_block+r'''
    for(int j=0;j<3;++j) out[j]=com_liq_L[j];
}
'''
(ROOT/'load_postprocessor.c').write_text(c)
subprocess.run(['gcc','-O2','-Wall','-Wextra','-Wno-unused-function','-Wno-unused-variable','-Wno-unused-but-set-variable','-shared','-fPIC',str(ROOT/'load_postprocessor.c'),'-lm','-o',str(ROOT/'load_postprocessor.so')],check=True)
class Input(ct.Structure):
    _fields_=[(k,(ct.c_int if k in ints else ct.c_double) if n==1 else ct.c_double*n) for k,n in fields.items()]
lib=ct.CDLL(str(ROOT/'load_postprocessor.so'))
lib.evaluate.argtypes=[ct.POINTER(Input),ct.POINTER(ct.c_double)]
def call(data):
    obj=Input()
    for k,v in data.items():
        if fields[k]==1: setattr(obj,k,v)
        else:
            for i,a in enumerate(v): getattr(obj,k)[i]=a
    out=(ct.c_double*28)();lib.evaluate(ct.byref(obj),out)
    vals=np.array(out)[:24].reshape(8,3)
    ans=dict(zip(outputs,vals))
    ans.update(rho_operating=float(out[24]),rho_config_valid=int(out[25]),n_load=int(out[26]),E_kin=float(out[27]))
    return ans

L,W,H,h=.1,.07,.1,.068
rho_l,rho_g=998.2,1.225
ml=rho_l*L*W*h; mg=rho_g*L*W*(H-h); m=ml+mg
rcB=np.array([0,0,(ml*h/2+mg*(h+H)/2)/m])
S_B=np.diag([m*L*L/12,m*W*W/12,ml*h*h/3+mg*(h*h+h*H+H*H)/3])
I_B=np.eye(3)*np.trace(S_B)-S_B
g=np.array([0.,0.,-3.71])
gx,gw=np.polynomial.legendre.leggauss(16)

def rigid_test(name,w0,w1,v0=(0,0,0),v1=(0,0,0),T=.01,updates=None,rho_operating=0.):
    w0,w1,v0,v1=map(lambda x:np.array(x,dtype=float),(w0,w1,v0,v1))
    R0=Rotation.from_rotvec([.11,-.08,.05]).as_matrix()
    R1=Rotation.from_rotvec(w1*T).as_matrix()@R0
    r0,r1=R0@rcB,R1@rcB
    I0,I1=R0@I_B@R0.T,R1@I_B@R1.T
    S1=R1@S_B@R1.T
    S0=R0@S_B@R0.T
    Ravg=sum(w*Rotation.from_rotvec(w1*T*(x+1)/2).as_matrix()@R0 for x,w in zip(gx,gw))/2
    ravg=Ravg@rcB
    P0=m*(v0+np.cross(w0,r0));P1=m*(v1+np.cross(w1,r1))
    Ftrue=m*g-(P1-P0)/T
    Mtrue=m*np.cross(ravg,g)-m*np.cross(r0,(v1-v0)/T)-(I1@w1-I0@w0)/T
    quat=Rotation.from_matrix(R1).as_quat()
    data=dict(ld_bad_steps=0, ld_bad_faces=0., ld_cB=T*(Ravg@np.array([0,0,.05])), R_use=R1.ravel(),
        mom_S2_prev=[S0[0,0],S0[1,1],S0[2,2],S0[0,1],S0[1,2],S0[0,2]],
        ph_min=[rho_g,rho_l],ph_max=[rho_g,rho_l],ld_Fp=(Ftrue-rho_operating*L*W*H*g)*T,ld_Fv=[0,0,0],ld_M=(Mtrue-rho_operating*L*W*H*np.cross(Ravg@np.array([0,0,.05]),g))*T,ld_dO=[0,0,0],ld_T=T,ld_steps=20,
        win_vO_prev=v0,win_w_prev=w0,mom_P_prev=P0,mom_H_prev=m*np.cross(r0,v0)+I0@w0,
        mom_mrc_prev=m*r0,mom_m_prev=m,mom_prev_valid=1,applied_vF=v1,applied_wF=w1,
        cgF=[0,0,0],qF=np.r_[quat[3],quat[:3]],M_gravity=g,GRAVITY_WORLD=g,
        MESH_CENTER_B=[0,0,.05],mx_m=m,mx_S1=m*r1,
        mx_S2=[S1[0,0],S1[1,1],S1[2,2],S1[0,1],S1[1,2],S1[0,2]],mx_P=P1,
        mx_H=m*np.cross(r1,v1)+I1@w1,mx_Ek=0,ph_rv=[mg,ml],ph_v=[L*W*(H-h),L*W*h],
        vessel_mesh_volume=L*W*H,rho_override=rho_operating)
    if updates: data.update(updates)
    out=call(data)
    return dict(test=name,T=T,w0=w0.tolist(),w1=w1.tolist(),
        rho_operating=out['rho_operating'],rho_config_valid=out['rho_config_valid'],n_load=out['n_load'],E_kin=out['E_kin'],
        false_F_slosh_mN=(out['F_slosh_B']*1e3).tolist(),false_M_slosh_mNm=(out['M_slosh_B']*1e3).tolist(),
        F_norm_mN=float(np.linalg.norm(out['F_slosh_B'])*1e3),
        M_norm_mNm=float(np.linalg.norm(out['M_slosh_B'])*1e3),
        force_momentum_balance_error_N=float(np.linalg.norm(out['F_wall_F']-out['F_mom_F'])))


lib.evaluate_axes.argtypes=[ct.POINTER(ct.c_double)]*4
lib.evaluate_axes.restype=ct.c_int
lib.evaluate_COM.argtypes=[ct.POINTER(ct.c_double)]*4

def com_test(R,origin,comB):
    args=[np.asarray(v,dtype=float).ravel().copy() for v in [R,origin,comB]]
    out=np.zeros(3)
    lib.evaluate_COM(*[v.ctypes.data_as(ct.POINTER(ct.c_double)) for v in args],out.ctypes.data_as(ct.POINTER(ct.c_double)))
    return out

def axes_test(R_actual, corrupt=None):
    area=np.array([.014,.02,.014],dtype=float)
    ax=(R_actual.T*area[:,None]).ravel().copy()
    if corrupt: ax,area=corrupt(ax,area)
    out=np.zeros(9); err=ct.c_double()
    valid=lib.evaluate_axes(ax.ctypes.data_as(ct.POINTER(ct.c_double)),
                           area.ctypes.data_as(ct.POINTER(ct.c_double)),
                           out.ctypes.data_as(ct.POINTER(ct.c_double)),ct.byref(err))
    return valid,out.reshape(3,3),err.value
