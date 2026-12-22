"""Compare two runs with identical prescribed motion and identical exchange times.

Use for mesh or CFD-substep refinement with a fixed exchange period H.
This is a sensitivity check; two runs do not establish asymptotic convergence.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
from check_simulation import load_csv,render,EXIT,validate_config


def compare(path_a,path_b,cfg):
    report={'file':f'{path_a} versus {path_b}','checks':[],
            'scope':'Prescribed identical motion, same output times and averaging window. Pairwise sensitivity only; use three meshes/steps.'}
    def entry(name,status,detail,observed=None,limit=None):
        d={'name':name,'status':status,'detail':detail}
        if observed is not None:d['observed']=float(observed)
        if limit is not None:d['limit']=float(limit)
        report['checks'].append(d)
    try:
        validate_config(cfg)
        a,ga=load_csv(path_a);b,gb=load_csv(path_b)
        if len(ga)!=1 or len(gb)!=1: raise ValueError('Use one episode per CSV for comparisons.')
        if any(not np.isfinite(v).all() for d in [a,b] for k,v in d.items() if '_mom_' not in k):
            raise ValueError('Nonfinite data; run the single-run checker first.')
        ta,tb=a['t_s'],b['t_s']
        if len(ta)!=len(tb) or not np.allclose(ta,tb,rtol=0,atol=1e-8):
            raise ValueError('Output times must be identical. Keep exchange period H fixed; refine CFD dt and increase SKIP.')
        if len(ta)<2 or np.any(np.diff(ta)<=0):raise ValueError('Insufficient or nonmonotone time data.')
        if not np.allclose(a['T_load_s'],b['T_load_s'],rtol=1e-6,atol=1e-9):
            raise ValueError('Different averaging windows; load samples cannot be compared directly.')
        for d in [a,b]:
            if not (np.all(d['loads_valid']==1) and np.all(d['orient_measured']==1) and np.all(d['rho_config_valid']==1)):
                raise ValueError('A run contains invalid loads or frames.')
        for name in ['cfg_rho_operating','cfg_rho_liquid','shell_mass_kg']:
            if not np.allclose(a[name],b[name],rtol=1e-10,atol=1e-12):raise ValueError(f'Case mismatch: {name}')
        for prefix,suffix,tol in [('C_','_m',1e-6),('applied_v_F_','',1e-6),('applied_w_F_','',1e-6)]:
            delta=np.column_stack([a[prefix+x+suffix]-b[prefix+x+suffix] for x in 'xyz'])
            if np.max(np.linalg.norm(delta,axis=1))>tol:
                raise ValueError('Different prescribed motion: '+prefix+'; replay the same motion before comparing CFD resolution.')
        qa=np.column_stack([a['Q_'+x] for x in 'wxyz']);qb=np.column_stack([b['Q_'+x] for x in 'wxyz'])
        dot=np.abs(np.sum(qa*qb,axis=1)/(np.linalg.norm(qa,axis=1)*np.linalg.norm(qb,axis=1)))
        if np.max(2*np.arccos(np.clip(dot,0,1)))>1e-4:raise ValueError('Different prescribed orientation.')
        mask=ta>=cfg['settle_time_s']
        if mask.sum()<cfg['min_samples_after_settle']:raise ValueError('Insufficient samples after settling.')
        entry('comparable_runs','PASS','Same prescribed motion, times, force averaging windows and material settings.')
        for label,prefix,suffix,abskey in [
            ('COM','COM_L_','_m','convergence_com_abs_m'),
            ('force','F_slosh_B_','','convergence_force_abs_N'),
            ('moment','M_slosh_O_B_','','convergence_moment_abs_Nm')]:
            u=np.column_stack([a[prefix+x+suffix][mask] for x in 'xyz'])
            v=np.column_stack([b[prefix+x+suffix][mask] for x in 'xyz'])
            dist=np.linalg.norm(u-v,axis=1)
            # Dynamic amplitude prevents a large static COM/weight offset hiding error.
            ac=v-v.mean(axis=0)
            amplitude=float(np.sqrt(np.mean(np.sum(ac*ac,axis=1))))
            rms=float(np.sqrt(np.mean(dist*dist)))
            rms_limit=cfg[abskey]+cfg['convergence_relative']*amplitude
            peak_limit=3*(cfg[abskey]+cfg['convergence_relative']*float(np.max(np.linalg.norm(ac,axis=1))))
            entry(label+'_RMS','PASS' if rms<=rms_limit else 'FAIL','Absolute tolerance plus relative dynamic RMS amplitude.',rms,rms_limit)
            entry(label+'_peak','PASS' if dist.max()<=peak_limit else 'FAIL','Peak error limit (3 times the corresponding absolute/relative bound).',dist.max(),peak_limit)
        report['status']='FAIL' if any(c['status']=='FAIL' for c in report['checks']) else 'PASS'
    except (ValueError,OSError,KeyError) as e:
        entry('comparable_runs','INCOMPLETE',str(e));report['status']='INCOMPLETE'
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('coarse',type=Path);p.add_argument('fine',type=Path)
    p.add_argument('--config',type=Path,default=Path(__file__).with_name('validation_config.json'))
    p.add_argument('--out',type=Path,default=Path('resolution_check'))
    a=p.parse_args()
    r=compare(a.coarse,a.fine,json.loads(a.config.read_text()))
    a.out.parent.mkdir(parents=True,exist_ok=True)
    Path(str(a.out)+'.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n')
    Path(str(a.out)+'.md').write_text(render(r))
    print(r['status'])
    for c in r['checks']: print(c['name'],c['status'],c.get('observed',''),c['detail'])
    return EXIT[r['status']]


if __name__=='__main__':sys.exit(main())
