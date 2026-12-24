"""Audit BOX_V2_2 CSV logs. PASS means the selected checks pass, not CFD certification."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import numpy as np

LEVEL = {'PASS': 0, 'WARN': 1, 'INCOMPLETE': 2, 'FAIL': 3}
EXIT = {'PASS': 0, 'WARN': 3, 'INCOMPLETE': 2, 'FAIL': 1}
XYZ = 'xyz'
R_COLS = [f'R_FB_{i}{j}' for i in range(3) for j in range(3)]
# The explicit names below match the existing UDF column convention.
MOM_COLS = [f'F_mom_F_{a}' for a in XYZ]+[f'M_mom_O_F_{a}' for a in XYZ]


def vector(prefix, suffix=''):
    return [prefix+a+suffix for a in XYZ]


REQUIRED = set('''time_wall_s pid run_start_wall_s reset_seq pose_seq t_s dt_output_s published
udf_schema m_liq_kg m_mix_kg vessel_mesh_volume_m3 vof_out_of_range_cells V_below_vof_threshold_m3
motion_rewinds n_walls n_load_steps n_load_steps_raw T_load_s loads_valid bad_load_steps
shear_missing_faces nonfinite_load_faces wall_closure rho_operating rho_config_valid
orient_measured mesh_rot_lag_deg axes_geometry_error mesh_center_err_m E_slosh_kin_J
cfg_rho_operating cfg_rho_liquid cfg_shell_in_feed cfg_wall_shear cfg_gravity_mode
rho_liquid_mean_kg_m3 rho_liquid_min_kg_m3 rho_liquid_max_kg_m3 m_gvm_kg shell_mass_kg
liquid_volume_unfiltered_m3 liquid_mass_actual_kg cfd_dt_s expected_skip
I_GVM_xx I_GVM_yy I_GVM_zz I_GVM_xy I_GVM_yz I_GVM_xz
Q_w Q_x Q_y Q_z Q0_w Q0_x Q0_y Q0_z Q_FB_w Q_FB_x Q_FB_y Q_FB_z
mesh_cx_m mesh_cy_m mesh_cz_m'''.split())
for prefix,suffix in [('COM_F_','_m'),('COM_L_','_m'),('COM_GVM_B_','_m'),
                      ('shell_COM_B_','_m'),('cavity_center_B_','_m'),
                      ('gravity_F_required_',''),('gravity_case_',''),('gravity_used_F_',''),
                      ('F_wall_F_',''),('M_wall_O_F_',''),('F_wall_B_',''),('M_wall_O_B_',''),
                      ('F_slosh_B_',''),('M_slosh_O_B_',''),('F_rigid_F_',''),('M_rigid_O_F_',''),
                      ('applied_v_F_',''),('applied_w_F_','')]:
    REQUIRED.update(vector(prefix,suffix))
REQUIRED.update(R_COLS+MOM_COLS)


def load_csv(path):
    with Path(path).open(newline='',encoding='utf-8-sig') as f:
        reader = csv.reader(f)
        try:
            header = next(reader)
        except StopIteration:
            raise ValueError('Empty CSV')
        if len(set(header)) != len(header):
            raise ValueError('Duplicate column names')
        missing = sorted(REQUIRED-set(header))
        if missing:
            raise ValueError('Missing BOX_V2_2 columns: '+', '.join(missing))
        rows=[]
        for line,row in enumerate(reader,2):
            if len(row)!=len(header):
                raise ValueError(f'Line {line}: {len(row)} fields, expected {len(header)}; truncated/mixed CSV')
            try:
                rows.append([float(x) for x in row])
            except ValueError as e:
                raise ValueError(f'Line {line}: nonnumeric field or repeated header') from e
    if not rows:
        raise ValueError('CSV has a header but no records')
    data=np.asarray(rows,dtype=float)
    col={name:data[:,i] for i,name in enumerate(header)}
    for key in ['pid','run_start_wall_s','reset_seq','t_s']:
        if not np.isfinite(col[key]).all():
            raise ValueError(f'Nonfinite grouping/time key: {key}')
    groups=[];seen=set();start=0;previous=None
    for i,key in enumerate(zip(col['pid'],col['run_start_wall_s'],col['reset_seq'])):
        if key!=previous:
            if previous is not None: groups.append((previous,np.arange(start,i)))
            if key in seen: raise ValueError('An episode reappears out of order; mixed log streams')
            seen.add(key);start=i;previous=key
    groups.append((previous,np.arange(start,len(data))))
    return col,groups


def quat_matrix(q):
    w,x,y,z=q.T
    return np.stack([1-2*y*y-2*z*z,2*x*y-2*w*z,2*x*z+2*w*y,
                     2*x*y+2*w*z,1-2*x*x-2*z*z,2*y*z-2*w*x,
                     2*x*z-2*w*y,2*y*z+2*w*x,1-2*x*x-2*y*y],axis=1).reshape(-1,3,3)


def validate_config(cfg):
    def finite_tree(value,path):
        if value is None and path=='operating_density_kg_m3':return
        if isinstance(value,dict):
            for k,v in value.items():finite_tree(v,k if not path else path+'.'+k)
        elif isinstance(value,list):
            for v in value:finite_tree(v,path)
        elif not isinstance(value,(int,float,bool)) or not math.isfinite(value):
            raise ValueError('Invalid/nonfinite configuration value: '+path)
    finite_tree(cfg,'')
    for name in ['cavity_size_m','cavity_center_B_m','gravity_world_m_s2','shell_com_B_m','shell_inertia_diagonal_kg_m2']:
        if len(cfg[name])!=3:raise ValueError(name+' must contain three values')
    if min(cfg['cavity_size_m'])<=0 or not 0<cfg['initial_fill_height_m']<=cfg['cavity_size_m'][2]:
        raise ValueError('Invalid cavity dimensions or initial filling')
    if cfg['liquid_density_kg_m3']<=0 or cfg['shell_mass_kg']<0:raise ValueError('Invalid density/mass')
    if cfg['operating_density_kg_m3'] is not None and cfg['operating_density_kg_m3']<0:raise ValueError('Negative operating density')
    H=cfg['exchange_period_s'];dt=cfg['cfd_dt_s'];n=cfg['steps_per_exchange']
    if H<=0 or dt<=0 or n<1 or n!=int(n) or abs(H-n*dt)>1e-10:
        raise ValueError('Inconsistent exchange period, CFD dt and step count')
    if cfg['settle_time_s']<0 or cfg['min_samples_after_settle']<1:raise ValueError('Invalid analysis duration')
    for name,value in cfg.items():
        if isinstance(value,dict) and 'warn' in value:
            if not 0<=value['warn']<=value['fail']:raise ValueError('Invalid warn/fail limits: '+name)
    for name in ['force_balance_abs_N','moment_balance_abs_Nm','balance_relative','balance_fail_ratio',
                 'convergence_com_abs_m','convergence_force_abs_N','convergence_moment_abs_Nm','convergence_relative']:
        if cfg[name]<0:raise ValueError('Negative tolerance: '+name)
    if cfg['force_balance_abs_N']<=0 or cfg['moment_balance_abs_Nm']<=0:raise ValueError('Balance absolute tolerances must be positive')


def audit(path,cfg,scenario='motion',end_time=None,start_time=0.,balance_confirmed=False,faults=None):
    report={'file':str(path),'scenario':scenario,'checks':[],
            'scope':'Log consistency and stated tolerances only; mesh/time convergence and real Fluent reports are separate checks.'}
    checks=report['checks']

    def add(name,status,detail,observed=None,limit=None,episode=None):
        item={'name':name,'status':status,'detail':detail}
        if observed is not None: item['observed']=float(observed) if math.isfinite(float(observed)) else 'nonfinite'
        if limit is not None: item['limit']=float(limit)
        if episode is not None: item['episode']=episode
        checks.append(item)

    def finish():
        report['status']=max((x['status'] for x in checks),key=LEVEL.get,default='INCOMPLETE')
        report['counts']={k:sum(x['status']==k for x in checks) for k in LEVEL}
        return report

    # Check fatal sidecar even if no normal CSV row was ever produced.
    suffix='.box_v2_2.csv'
    path=Path(path)
    base=str(path)[:-len(suffix)] if str(path).endswith(suffix) else None
    fault_path=Path(faults) if faults else (Path(base+'.faults.csv') if base else None)
    if fault_path and fault_path.exists():
        try:
            with fault_path.open(newline='') as f: entries=list(csv.DictReader(f))
            if entries: add('fatal_faults','FAIL',f'{len(entries)} recorded faults; first: {entries[0]}')
        except (OSError,csv.Error) as e:
            add('fatal_faults','INCOMPLETE',f'Cannot parse fault log: {e}')
    if base and Path(base+'.error').exists():
        add('error_marker','FAIL',Path(base+'.error').read_text(errors='replace').strip())
    if base is None and faults is None:
        add('fault_log_location','INCOMPLETE','Custom CSV name: pass --faults path/to/feed.dat.faults.csv (may not exist if no faults).')
    try:
        validate_config(cfg)
    except (ValueError,KeyError,TypeError) as e:
        add('configuration','INCOMPLETE',str(e));return finish()
    try:
        col,groups=load_csv(path)
    except (ValueError,OSError,csv.Error) as e:
        add('input','INCOMPLETE',str(e));return finish()
    report['rows']=len(col['t_s']);report['episodes']=len(groups)
    rho=cfg.get('operating_density_kg_m3')
    if rho is None or not math.isfinite(rho) or rho<0:
        add('configured_operating_density','INCOMPLETE','Run configure_case.py with the actual Fluent operating density.')
    if end_time is None or not math.isfinite(end_time) or end_time<=start_time:
        add('expected_duration','INCOMPLETE','Specify the planned --end-time; a truncated simulation must not pass.')
    H=float(cfg['exchange_period_s']); N=int(cfg['steps_per_exchange'])
    size=np.asarray(cfg['cavity_size_m']);center=np.asarray(cfg['cavity_center_B_m'])
    expected_mass=size[0]*size[1]*cfg['initial_fill_height_m']*cfg['liquid_density_kg_m3']

    for key,indices in groups:
        ep='/'.join(str(int(x)) for x in key)
        d={k:v[indices] for k,v in col.items()}
        def vec(prefix,suffix=''): return np.column_stack([d[n] for n in vector(prefix,suffix)])
        def norm(a): return np.linalg.norm(a,axis=-1)
        def strict(name,ok,detail): add(name,'PASS' if bool(ok) else 'FAIL',detail,episode=ep)
        def bounded(name,values,limits,detail):
            v=float(np.max(np.asarray(values)))
            status='FAIL' if not math.isfinite(v) or v>limits['fail'] else ('WARN' if v>limits['warn'] else 'PASS')
            add(name,status,detail,v,limits['fail'],ep)
        t=d['t_s']; ns=len(t)
        # NaN momentum checks are allowed only at the first output of an episode.
        finite_bad=[]
        for name,values in d.items():
            checked=values[1:] if name in MOM_COLS else values
            if not np.isfinite(checked).all(): finite_bad.append(name)
        strict('finite_values',not finite_bad,'Nonfinite columns: '+', '.join(finite_bad) if finite_bad else 'All required values finite; initial momentum reference excluded.')
        if finite_bad: continue
        strict('schema',np.all(d['udf_schema']==220),'Requires schema 220.')
        strict('publication',np.all(d['published']==1),'Every packet must have been published.')
        strict('time_monotonic',ns>1 and np.all(np.diff(t)>0),'Time must increase within an episode.')
        strict('exchange_step',ns>1 and np.allclose(np.diff(t),H,rtol=1e-6,atol=1e-9),'No missing/repeated output times.')
        strict('recorded_exchange_step',abs(d['dt_output_s'][0])<1e-9 and np.allclose(d['dt_output_s'][1:],np.diff(t),rtol=1e-6,atol=1e-9),'Reported output dt must match timestamps; first dt is zero.')
        strict('first_output',abs(t[0]-(start_time+H))<=H*0.01+1e-9,'First output must follow the requested start by one exchange period.')
        if end_time is not None:
            strict('last_output',abs(t[-1]-end_time)<=H*0.51+1e-9,'Last output must reach the planned end time within half a packet.')
        strict('load_window',np.allclose(d['T_load_s'],H,rtol=1e-6,atol=1e-9) and np.all(d['n_load_steps_raw']==N) and np.all(d['expected_skip']==N),'Integrated load window and raw CFD-step count must match configuration.')
        strict('cfd_dt',np.allclose(d['cfd_dt_s'],cfg['cfd_dt_s'],rtol=1e-6,atol=1e-12),'Fixed CFD dt must match configuration.')
        strict('valid_loads',np.all(d['loads_valid']==1) and np.all(d['n_load_steps']==N) and np.all(d['bad_load_steps']==0),'No invalid load packets are acceptable for this audit.')
        strict('wall_geometry',np.all(d['n_walls']==6) and np.all(d['orient_measured']==1) and np.all(d['axes_geometry_error']<=1e-5),'Six walls and geometrically valid measured axes.')
        strict('finite_face_loads',np.all(d['nonfinite_load_faces']==0),'No discarded nonfinite face loads.')
        strict('motion_time',np.all(d['motion_rewinds']==0),'No dynamic-mesh time reversal.')
        strict('vof_range',np.all(d['vof_out_of_range_cells']==0),'No VOF values outside [-1e-6,1+1e-6].')
        if cfg['require_wall_shear']:
            strict('wall_shear',np.all(d['cfg_wall_shear']==1) and np.all(d['shear_missing_faces']==0),'Viscous wall loads must be enabled and available.')
        else:
            add('wall_shear','WARN','Pressure-only loads explicitly allowed; this is not a full viscous-load validation.',episode=ep)
        if rho is not None and math.isfinite(rho) and rho>=0:
            strict('operating_density',np.all(d['rho_config_valid']==1) and np.allclose(d['rho_operating'],rho,rtol=1e-8,atol=1e-8) and np.allclose(d['cfg_rho_operating'],rho,rtol=1e-8,atol=1e-8),'Explicit UDF value must match the configured value read from Fluent.')
        strict('liquid_density_config',np.allclose(d['cfg_rho_liquid'],cfg['liquid_density_kg_m3'],rtol=1e-10),'Liquid mass model density must match configuration.')
        density_dev=np.maximum(abs(d['rho_liquid_min_kg_m3']/cfg['liquid_density_kg_m3']-1),abs(d['rho_liquid_max_kg_m3']/cfg['liquid_density_kg_m3']-1))
        bounded('liquid_density_field',density_dev,cfg['density_match_relative'],'Constant-density liquid assumed by feed mass/inertia.')
        bounded('wall_closure',d['wall_closure'],cfg['wall_closure'],'Normalized vector-area closure.')
        bounded('mesh_volume',abs(d['vessel_mesh_volume_m3']/np.prod(size)-1),cfg['cavity_volume_relative'],'Cavity volume must match the configured box.')
        bounded('mesh_volume_drift',abs(d['vessel_mesh_volume_m3']/d['vessel_mesh_volume_m3'][0]-1),cfg['mesh_volume_drift_relative'],'Rigid cavity volume must remain constant.')
        strict('positive_mass',np.all(d['liquid_mass_actual_kg']>0) and np.all(d['m_gvm_kg']>0),'Positive liquid and GVM mass.')
        strict('mixture_mass',np.all(d['m_mix_kg']>=d['liquid_mass_actual_kg']-1e-10),'Mixture mass cannot be less than liquid phase mass.')
        bounded('neglected_rigid_gas_mass',np.maximum(0,d['m_mix_kg']-d['liquid_mass_actual_kg'])/d['liquid_mass_actual_kg'],cfg['gas_mass_fraction'],'GVM feed contains liquid, while the frozen wall-load baseline includes gas; this retained small-gas-mass approximation must stay negligible.')
        bounded('initial_liquid_mass',abs(d['liquid_mass_actual_kg'][0]/expected_mass-1),cfg['initial_mass_relative'],'Check filling, dimensions and density.')
        bounded('liquid_mass_drift',abs(d['liquid_mass_actual_kg']/d['liquid_mass_actual_kg'][0]-1),cfg['mass_drift_relative'],'Closed vessel; full phase mass, before VOF filtering.')
        bounded('vof_filter_loss',abs(d['m_liq_kg']-d['liquid_mass_actual_kg'])/d['liquid_mass_actual_kg'],cfg['vof_filter_mass_fraction'],'Filtered GVM liquid mass versus the actual phase mass.')
        bounded('pose_rotation_lag',d['mesh_rot_lag_deg'],cfg['pose_rotation_lag_deg'],'Mesh versus commanded pose, not absolute vessel tilt.')
        bounded('pose_translation_lag',d['mesh_center_err_m'],cfg['pose_translation_lag_m'],'Cavity centroid versus the commanded position.')
        bounded('gravity_case',norm(vec('gravity_case_')-vec('gravity_F_required_')),cfg['gravity_error_m_s2'],'Actual case gravity versus the required Fluent-frame vector.')
        bounded('gravity_used',norm(vec('gravity_used_F_')-vec('gravity_case_')),cfg['gravity_error_m_s2'],'Force reconstruction must use the actual case gravity.')
        strict('gravity_observable',np.all(d['cfg_gravity_mode']>0),'Mode 0 cannot verify actual Fluent gravity.')
        R=np.column_stack([d[n] for n in R_COLS]).reshape(-1,3,3)
        Rt=np.swapaxes(R,1,2)
        strict('rotation_matrix',np.max(abs(Rt@R-np.eye(3)))<1e-8 and np.all(abs(np.linalg.det(R)-1)<1e-8),'Measured rotation must be orthonormal and right handed.')
        q=np.column_stack([d['Q_'+a] for a in 'wxyz'])
        qf=np.column_stack([d['Q_FB_'+a] for a in 'wxyz'])
        q0=np.column_stack([d['Q0_'+a] for a in 'wxyz'])
        strict('quaternions',all(np.max(abs(norm(x)-1))<1e-8 for x in [q,qf,q0]),'All logged quaternions must be normalized.')
        gr=np.einsum('nji,j->ni',quat_matrix(q0),np.asarray(cfg['gravity_world_m_s2']))
        bounded('gravity_world_config',norm(gr-vec('gravity_F_required_')),cfg['gravity_error_m_s2'],'Episode frame and configured World gravity must agree.')
        cavity=np.column_stack([d['mesh_c'+a+'_m'] for a in XYZ])
        rec_com=np.einsum('nij,nj->ni',Rt,vec('COM_F_','_m')-cavity)+center
        com=vec('COM_L_','_m')
        strict('COM_transform',np.max(norm(rec_com-com))<1e-8,'Reconstruct liquid COM from Fluent coordinates and measured wall axes.')
        strict('COM_inside_box',np.all(com>=center-size/2-1e-8) and np.all(com<=center+size/2+1e-8),'Liquid COM must lie within the cavity.')
        strict('cavity_center',np.max(abs(vec('cavity_center_B_','_m')-center))<1e-10,'Correct body-frame datum and cavity centre.')
        ms=d['shell_mass_kg'];ml=d['m_liq_kg'];mg=d['m_gvm_kg'];sc=vec('shell_COM_B_','_m')
        strict('shell_config',np.allclose(ms,cfg['shell_mass_kg'],rtol=1e-10,atol=1e-12) and np.allclose(sc,cfg['shell_com_B_m'],atol=1e-10) and np.all(d['cfg_shell_in_feed']==int(cfg['shell_mass_kg']>0)),'Shell must be included exactly as configured.')
        strict('GVM_mass',np.allclose(mg,ml+ms,rtol=1e-10,atol=1e-12),'GVM mass equals liquid plus configured shell.')
        comb=(ml[:,None]*com+ms[:,None]*sc)/mg[:,None]
        strict('GVM_COM',np.max(norm(comb-vec('COM_GVM_B_','_m')))<1e-9,'GVM COM must refer to the same mass as GVM inertia.')
        I=np.zeros((ns,3,3))
        for i,a in enumerate(XYZ): I[:,i,i]=d['I_GVM_'+a+a]
        for i,j,a in [(0,1,'xy'),(1,2,'yz'),(0,2,'xz')]: I[:,i,j]=I[:,j,i]=d['I_GVM_'+a]
        eig=np.linalg.eigvalsh(I)
        strict('GVM_inertia',np.all(eig[:,0]>0) and np.all(eig[:,2]<=eig[:,0]+eig[:,1]+1e-10),'Positive inertia eigenvalues and physical triangle inequality.')
        for kind,wallF,wallB,rigid,slosh in [
            ('force','F_wall_F_','F_wall_B_','F_rigid_F_','F_slosh_B_'),
            ('moment','M_wall_O_F_','M_wall_O_B_','M_rigid_O_F_','M_slosh_O_B_')]:
            tol=1e-8 if kind=='force' else 1e-9
            strict(kind+'_frame',np.max(norm(np.einsum('nij,nj->ni',Rt,vec(wallF))-vec(wallB)))<tol,'Fluent-to-body load transformation.')
            strict(kind+'_residual',np.max(norm(np.einsum('nij,nj->ni',Rt,vec(wallF)-vec(rigid))-vec(slosh)))<tol,'Residual equals full wall load minus the frozen-mass baseline.')
        strict('nonnegative_energy',np.all(d['E_slosh_kin_J']>=-1e-15),'Instantaneous kinetic energy must be nonnegative; monotonic decay is NOT required.')
        mask=t>=start_time+cfg['settle_time_s']
        if mask.sum()<cfg['min_samples_after_settle']:
            add('usable_duration','INCOMPLETE','Too few samples after the configured settling interval.',mask.sum(),cfg['min_samples_after_settle'],ep)
            continue
        for kind,prefix,reference,absolute in [('force','F_wall_F_','F_mom_F_',cfg['force_balance_abs_N']),('moment','M_wall_O_F_','M_mom_O_F_',cfg['moment_balance_abs_Nm'])]:
            valid=mask.copy();valid[0]=False
            w=vec(prefix)[valid]; ref=vec(reference)[valid]
            ratio=norm(w-ref)/(absolute+cfg['balance_relative']*np.maximum(norm(w),norm(ref)))
            maximum=float(np.max(ratio))
            if balance_confirmed:
                bounded(kind+'_momentum_balance',ratio,{'warn':1.,'fail':cfg['balance_fail_ratio']},'Assumes all body-force contributions are accounted for; moment check uses endpoint/trapezoidal approximations.')
            else:
                add(kind+'_momentum_balance','WARN','Diagnostic only: body-force completeness has not been confirmed. Use --balance-confirmed only after checking the case (including CSF/contact-angle effects).',maximum,cfg['balance_fail_ratio'],ep)
        if scenario=='rest':
            strict('rest_motion',np.max(norm(vec('applied_v_F_')[mask]))<1e-9 and np.max(norm(vec('applied_w_F_')[mask]))<1e-9,'The rest test requires a stationary vessel.')
            bounded('rest_force',norm(vec('F_slosh_B_')[mask]),cfg['static_force_N'],'Residual force after settling, N.')
            bounded('rest_moment',norm(vec('M_slosh_O_B_')[mask]),cfg['static_moment_Nm'],'Residual moment after settling, N*m.')
            bounded('rest_COM_drift',norm(com[mask]-com[mask][0]),cfg['static_com_drift_m'],'COM drift after settling, m.')
            bounded('rest_energy',d['E_slosh_kin_J'][mask],cfg['static_energy_J'],'Residual kinetic energy after settling, J.')
    return finish()


def render(report):
    lines=[f"# BOX_V2_2: {report['status']}",'',str(report['file']),'',report['scope'],'',
           '| Status | Check | Episode | Observed | Limit | Detail |',
           '|---|---|---|---:|---:|---|']
    for c in report['checks']:
        clean=lambda v:str(v).replace('|','/').replace('\n',' ')
        value=lambda k:(f"{c[k]:.6g}" if isinstance(c[k],(int,float)) else str(c[k])) if k in c else ''
        lines.append('| '+' | '.join([c['status'],c['name'],c.get('episode',''),value('observed'),value('limit'),clean(c['detail'])])+' |')
    return '\n'.join(lines)+'\n'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv',type=Path)
    p.add_argument('--config',type=Path,default=Path(__file__).with_name('validation_config.json'))
    p.add_argument('--scenario',choices=['rest','motion'],default='motion')
    p.add_argument('--start-time',type=float,default=0.)
    p.add_argument('--end-time',type=float,required=True)
    p.add_argument('--balance-confirmed',action='store_true')
    p.add_argument('--faults',type=Path)
    p.add_argument('--out',type=Path,default=Path('simulation_check'))
    a=p.parse_args()
    try:
        cfg=json.loads(a.config.read_text())
        report=audit(a.csv,cfg,a.scenario,a.end_time,a.start_time,a.balance_confirmed,a.faults)
    except (ValueError,OSError,KeyError,TypeError) as e:
        report={'file':str(a.csv),'status':'INCOMPLETE','scope':'Invalid input/configuration.',
                'checks':[{'name':'configuration','status':'INCOMPLETE','detail':str(e)}]}
    a.out.parent.mkdir(parents=True,exist_ok=True)
    Path(str(a.out)+'.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    Path(str(a.out)+'.md').write_text(render(report))
    print(report['status'])
    for check in report['checks']:
        if check['status']!='PASS': print(check['status'],check['name'],check['detail'])
    print('Reports:',str(a.out)+'.json',str(a.out)+'.md')
    return EXIT[report['status']]


if __name__=='__main__':
    sys.exit(main())
