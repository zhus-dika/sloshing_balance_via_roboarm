#!/usr/bin/env python3
"""M28-F, BOX_V2_2-fix1. Оценка затрат времени только по журналу UDF.

python3 fluent_speed.py
python3 fluent_speed.py /path/to/feed.dat.box_v2_2.csv --window 100
python3 fluent_speed.py --lead 0.32
Параметр --lead задаёт разность времени старта SAC и Fluent в секундах.
Скрипт читает журнал, не обращаясь к файлам обмена или сброса. Python 3.8+.
"""
import argparse
import csv
from collections import deque
from pathlib import Path
import math
import os
import time
import sys

TS = 0.01
NAME = 'feed.dat.box_v2_2.csv'
DEFAULT = Path.home() / 'Documents/liquid_sloshing/sloshing_balance_via_roboarm/rlKinova_marsRover_fluent_via_files/data/work_dir' / NAME


def get_default():
    if os.environ.get('UDF_DIAG_OUT'):
        return Path(os.environ['UDF_DIAG_OUT'])
    if os.environ.get('UDF_FEED_OUT'):
        return Path(os.environ['UDF_FEED_OUT']+'.box_v2_2.csv')
    return DEFAULT


def last_window(path, count):
    # Read only a bounded portion, up to 12 MiB. Never use a row being written.
    with path.open('rb') as f:
        hdr = next(csv.reader([f.readline().decode('utf-8-sig')]))
        start = f.tell()
        f.seek(0,2)
        end = f.tell()
        off = max(start,end-12*1024**2)
        f.seek(off)
        if off > start:
            f.readline()
        data = f.read(max(0,end-f.tell()))
    fields = ('time_wall_s','pose_seq','t_s','cfd_dt_s','expected_skip','dt_output_s',
              'n_load_steps','bad_load_steps','published','pid','reset_seq','run_start_wall_s','vessel_cells')
    missing = [k for k in fields if k not in hdr]
    if missing:
        raise ValueError('В файле нет столбцов BOX_V2_2-fix1: '+', '.join(missing))
    idx = [hdr.index(k) for k in fields]
    window = deque(maxlen=count+1)
    data = data[:data.rfind(b'\n')+1]
    for line in reversed(data.splitlines()):
        if not line.strip():
            continue
        cells = line.split(b',')
        if len(cells) != len(hdr):
            raise ValueError('Повреждённая строка CSV или другая версия UDF.')
        r = dict(zip(fields,(float(cells[i]) for i in idx)))
        if not all(map(math.isfinite,r.values())):
            raise ValueError('В полях журнала есть NaN или Inf.')
        if window:
            b = window[0]
            if (any(r[k]!=b[k] for k in ('pid','reset_seq','run_start_wall_s','vessel_cells','cfd_dt_s','expected_skip'))
                    or r['pose_seq']+1!=b['pose_seq'] or r['time_wall_s']>b['time_wall_s']):
                break
            if abs(b['t_s']-r['t_s']-TS)>1.e-7:
                raise ValueError('Интервал t_s между соседними пакетами отличается от 0,01 с. Проверьте шаг и SKIP.')
        window.appendleft(r)
        if len(window)==count+1 or r['pose_seq']==1:
            break
    if not window:
        raise ValueError('Пока нет полностью записанных пакетов.')
    return list(window)


def run(path, count, lead):
    print('Журнал',path)
    w = last_window(path,count)
    last = w[-1]
    dt = last['cfd_dt_s']
    skip = last['expected_skip']
    clock = last['t_s']
    print(f"Последний пакет {last['pose_seq']:.0f} | время Fluent {clock:.3f} с | ячеек {last['vessel_cells']:.0f}")
    print(f"Шаг Fluent {dt:.7g} с | SKIP {skip:g} | период {dt*skip:.7g} с")
    if (dt<=0 or skip<=0 or skip!=round(skip) or abs(dt*skip-TS)>1.e-8
        or any(r['pose_seq']>1 and abs(r['dt_output_s']-TS)>1.e-7 for r in w)):
        raise ValueError('Нарушена синхронизация с Ts=0,01 с. Проверьте настройки и фактический SKIP загруженной UDF.')
    if skip!=20:
        print('Обмен согласован с Ts, но это не конфигурация C2 (0,0005 с и SKIP=20).')
    bad = sum(r['n_load_steps']!=skip or r['bad_load_steps']!=0 or r['published']!=1 for r in w)
    if bad:
        print(f'Внимание. Пакетов с неполными нагрузками или без публикации в окне: {bad}.')
    age = max(0,time.time()-path.stat().st_mtime)
    print(f'Последнее изменение файла было {age:.0f} с назад.')
    n = len(w)-1
    elapsed = last['time_wall_s']-w[0]['time_wall_s']
    if n<2 or elapsed<=0:
        print('Слишком мало данных для прогноза. Повторите после нескольких обменов.')
        return
    cost = elapsed/n
    if age>max(120,4*cost):
        print('Файл давно не обновлялся. Прогноз по последним данным может относиться к прошлому запуску.')
    if n<30:
        print('Оценка предварительная. Для устойчивой оценки желательно 30–100 интервалов.')
    print(f'{n} интервалов за {elapsed:.0f} с | {cost:.2f} с на обмен | {cost/TS/60:.2f} мин на 1 с Fluent')
    if max(b['time_wall_s']-a['time_wall_s'] for a,b in zip(w,w[1:])) > 3*cost:
        print('В окне есть продолжительная пауза. Проверьте оценку позднее.')
    low,high = (10.2,10.4) if lead is None else (10+lead,10+lead)
    def hours(a,b):
        lo,hi = (max(0,t)/TS*cost/3600 for t in (a,b))
        return f'{lo:.2f} ч' if abs(lo-hi)<.005 else f'{lo:.2f}–{hi:.2f} ч'
    print('M28-F при текущем темпе, без запуска, сброса и сохранения')
    print('  На эпизод:',hours(low,high))
    if clock<high:
        print('  От последнего пакета до конца эпизода:',hours(low-clock,high-clock))
    else:
        print('  Достигнута ожидаемая длительность. Проверьте номер эпизода и разность стартов.')
    print('  На 30 полных эпизодов:',hours(30*low,30*high))
    print('Это общее время, включая ожидание обмена. Число внутренних итераций CSV не показывает.')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv',nargs='?',type=Path,default=get_default(),help='Диагностический CSV или его папка')
    parser.add_argument('--window',type=int,default=100,help='Число последних интервалов, по умолчанию 100')
    parser.add_argument('--lead',type=float,help='Старт SAC минус старт Fluent, с. По умолчанию 0,20–0,40.')
    args = parser.parse_args()
    if not 2<=args.window<=1500 or (args.lead is not None and not 0<=args.lead<=30):
        parser.error('Допустимы --window от 2 до 1500 и --lead от 0 до 30.')
    try:
        run(args.csv/NAME if args.csv.is_dir() else args.csv,args.window,args.lead)
    except (OSError,ValueError,StopIteration,csv.Error) as err:
        print('Не удалось оценить время.',err or 'Пустой файл.',file=sys.stderr)
        sys.exit(1)
