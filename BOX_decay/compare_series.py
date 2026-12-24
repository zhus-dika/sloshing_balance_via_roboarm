"""Run from the package root. Only completed runs in runs.csv are included."""
import argparse
import csv
from pathlib import Path
import numpy as np
from analyze_decay import analyze, read_data

def table(path, rows):
    with path.open('w',encoding='utf-8',newline='') as fh:
        wr=csv.DictWriter(fh,fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)

def main(root, rho):
    if not (np.isfinite(rho) and rho>0):
        raise ValueError("Проверьте плотность.")
    with (root/'runs.csv').open(encoding='utf-8-sig') as fh:
        plan=list(csv.DictReader(fh))
    out={}
    for item in plan:
        name=item['run']
        where=root/name/'decay.csv'
        if not where.is_file():
            print(name,'запись отсутствует')
            continue
        try:
            t,m,x,y=read_data(where)
            dt=float(item['dt_s'])
            if len(t)!=int(item['steps'])+1 or abs(t[0])>dt*.01 or abs(t[-1]-dt*int(item['steps']))>dt*.1 or abs(np.median(np.diff(t))-dt)>.001*dt:
                raise ValueError('Длина или шаг отличаются от runs.csv. Для отдельного анализа используйте analyze_decay.py.')
            s,b=(x,y) if item['axis']=='x' else (y,x)
            if abs(s[0]-float(item['com0_mm']))>.02 or abs(b[0])>.02:
                raise ValueError('Проверьте ось наклона и исходную заливку.')
            rows=analyze(where,item['axis'],float(item['g_m_s2']),rho)
            row=rows[0].copy()
            row['mesh_plan']=item['mesh']
            for win in rows[1:]:
                row['zeta_'+win['window']]=win.get('zeta','')
                row['flag_'+win['window']]=win['flags']
            out[name]=row
        except (OSError,ValueError,np.linalg.LinAlgError) as exc:
            print(name,'пропуск.',exc)
    if not out:
        raise SystemExit('Подходящих записей нет. Если есть старые таблицы, они не обновлены.')
    table(root/'series.csv',list(out.values()))
    pairs=[]
    for axis in ['X','Y']:
        for label,first,last in [('time_step','C1','C2'),('mesh','C2','M2')]:
            a,b=axis+'_'+first,axis+'_'+last
            if a not in out or b not in out: continue
            u,v=out[a],out[b]
            pairs.append(dict(axis=axis,change=label,base=a,refined=b,
                         fn_difference_pct_of_base=100*(v['fn_Hz']/u['fn_Hz']-1),
                         zeta_base=u['zeta'], zeta_refined=v['zeta'],
                         zeta_difference=v['zeta']-u['zeta'],
                         flag_base=u['flags'],flag_refined=v['flags']))
    if pairs:table(root/'differences.csv',pairs)
    else:print('Завершённых пар нет. differences.csv не обновлён.')
    print('Включено расчётов:',len(out),'из',len(plan),'пар:',len(pairs),'из 4.')
    print('Сетка и g взяты из плана. Сверьте с настройками расчёта.')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--rho',type=float,default=998.2)
    main(Path(__file__).resolve().parent,p.parse_args().rho)
