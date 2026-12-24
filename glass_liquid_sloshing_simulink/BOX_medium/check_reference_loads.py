"""Compare UDF window loads to independently exported Fluent force/moment reports.

Requires a stationary vessel over the selected interval (fluid may still slosh).
Reference CSV: t_s,F_x,F_y,F_z,M_x,M_y,M_z at every CFD step; force on vessel,
same six walls, pressure+viscous terms, moments about --origin in Fluent axes.
"""
import argparse
import csv
import json
from pathlib import Path
import sys
import numpy as np
from check_simulation import load_csv,render,EXIT,R_COLS


def compare_reference(udf_path,reference_path,origin,from_time=1.,pressure='raw'):
    r={'file':f'{udf_path} versus {reference_path}','checks':[],
       'scope':'Independent wall integration check for a stationary vessel; reference must use the same walls, force sign, pressure convention and moment origin.'}
    def add(name,status,detail,value=None,limit=None):
        q={'name':name,'status':status,'detail':detail}
        if value is not None:q['observed']=float(value)
        if limit is not None:q['limit']=float(limit)
        r['checks'].append(q)
    try:
        origin=np.asarray(origin,dtype=float)
        if origin.shape!=(3,) or not np.isfinite(origin).all():raise ValueError('Origin must be a finite 3-vector.')
        d,groups=load_csv(udf_path)
        if len(groups)!=1:raise ValueError('Use one episode per file.')
        if any(not np.isfinite(v).all() for k,v in d.items() if '_mom_' not in k):raise ValueError('Nonfinite UDF data; run the single-run audit first.')
        with Path(reference_path).open(newline='',encoding='utf-8-sig') as f:
            reader=csv.DictReader(f);names=['t_s','F_x','F_y','F_z','M_x','M_y','M_z']
            if not set(names)<=set(reader.fieldnames or []):raise ValueError('Reference CSV needs '+','.join(names))
            rows=[]
            for row in reader:
                if None in row:raise ValueError('Malformed reference row')
                rows.append([float(row[k]) for k in names])
        ref=np.asarray(rows)
        if ref.ndim!=2 or len(ref)<2 or not np.isfinite(ref).all() or np.any(np.diff(ref[:,0])<=0):
            raise ValueError('Reference must contain finite, increasing CFD-step samples.')
        dt=float(np.median(np.diff(ref[:,0])))
        if not np.allclose(np.diff(ref[:,0]),dt,rtol=1e-6,atol=1e-10):raise ValueError('Reference has missing/nonuniform CFD steps.')
        indices=np.flatnonzero(d['t_s']>=from_time)
        if len(indices)<2:raise ValueError('Not enough UDF windows in selected interval.')
        if not np.all(d['loads_valid'][indices]==1):raise ValueError('Invalid UDF load windows.')
        def vec(prefix):return np.column_stack([d[prefix+a] for a in 'xyz'])
        v=vec('applied_v_F_');w=vec('applied_w_F_');O=vec('O_F_')
        # Include the previous endpoint, to cover the beginning of each selected window.
        geometry_indices=np.unique(np.r_[indices,np.maximum(indices-1,0)])
        if np.max(np.linalg.norm(v[geometry_indices],axis=1))>1e-9 or np.max(np.linalg.norm(w[geometry_indices],axis=1))>1e-9:
            raise ValueError('Selected vessel motion is nonzero. Choose a stationary interval after braking.')
        if np.max(np.linalg.norm(O[geometry_indices]-origin,axis=1))>1e-7:
            raise ValueError('Reference moment origin differs from actual UDF datum O.')
        R=np.column_stack([d[k] for k in R_COLS]).reshape(-1,3,3)
        if np.max(abs(R[geometry_indices]-R[geometry_indices[0]]))>1e-8:raise ValueError('Vessel orientation changes in selected interval.')
        F=vec('F_wall_F_');M=vec('M_wall_O_F_')
        if pressure=='raw':
            g=vec('gravity_used_F_');center=np.column_stack([d['cavity_center_B_'+a+'_m'] for a in 'xyz'])
            arm=np.einsum('nij,nj->ni',R,center)
            rhoV=d['rho_operating']*d['vessel_mesh_volume_m3']
            F=F-rhoV[:,None]*g;M=M-rhoV[:,None]*np.cross(arm,g)
        elif pressure!='physical':raise ValueError('Unknown pressure convention')
        errors=[];refs=[]
        for i in indices:
            t=d['t_s'][i];T=d['T_load_s'][i];n=int(d['n_load_steps_raw'][i])
            sel=(ref[:,0]>t-T+dt*1e-5)&(ref[:,0]<=t+dt*1e-5)
            block=ref[sel]
            if len(block)!=n or abs(n*dt-T)>1e-8 or abs(block[0,0]-(t-T+dt))>1e-8 or abs(block[-1,0]-t)>1e-8:
                raise ValueError(f'Reference does not cover every CFD step of window ending at {t:g}.')
            avg=block[:,1:].mean(axis=0)
            refs.append(avg);errors.append(np.r_[F[i],M[i]]-avg)
        errors=np.asarray(errors);refs=np.asarray(refs)
        for label,sl,absolute in [('force',slice(0,3),1e-5),('moment',slice(3,6),1e-6)]:
            e=np.linalg.norm(errors[:,sl],axis=1)
            limit=absolute+1e-5*np.linalg.norm(refs[:,sl],axis=1)
            ratio=float(np.max(e/limit))
            add(label+'_report_match','PASS' if ratio<=1 else 'FAIL',f'Worst error / (absolute + relative limit); absolute={absolute:g}, relative=1e-5.',ratio,1.)
        r['status']='FAIL' if any(x['status']=='FAIL' for x in r['checks']) else 'PASS'
    except (ValueError,OSError,KeyError,TypeError) as e:
        add('reference_input','INCOMPLETE',str(e));r['status']='INCOMPLETE'
    return r


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('udf',type=Path);p.add_argument('reference',type=Path)
    p.add_argument('--origin',nargs=3,type=float,required=True)
    p.add_argument('--from-time',type=float,default=1.)
    p.add_argument('--pressure',choices=['raw','physical'],default='raw')
    p.add_argument('--out',type=Path,default=Path('reference_check'))
    a=p.parse_args();r=compare_reference(a.udf,a.reference,np.asarray(a.origin),a.from_time,a.pressure)
    a.out.parent.mkdir(parents=True,exist_ok=True)
    Path(str(a.out)+'.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n')
    Path(str(a.out)+'.md').write_text(render(r))
    print(r['status'])
    for c in r['checks']:print(c['name'],c['status'],c['detail'])
    return EXIT[r['status']]


if __name__=='__main__':sys.exit(main())
