"""Synthetic analytic rest case; not a recorded Fluent simulation."""
import ast
import csv
import json
from pathlib import Path
import re
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


def header_from_c():
    s=(ROOT/'io_fluent-simulink_udf_vessel-box_BOX_V2_2.c').read_text()
    a=s.index('if (needs_header) fprintf(df,')
    part=s[a:s.index(');',a)]
    a=s.index('if (needs_header) fputs(',a)
    part+=s[a:s.index(', df);',a)]
    return ''.join(ast.literal_eval(x) for x in re.findall(r'"(?:[^"\\]|\\.)*"',part)).split(',')


def make_rows(count=200,reset=0):
    cfg=json.loads((ROOT/'validation_config.json').read_text())
    cfg['operating_density_kg_m3']=0.
    header=header_from_c(); rows=[]
    L,W,H,h=.1,.07,.1,.068
    volume=L*W*h;m=998.2*volume;mm=m+1.225*L*W*(H-h)
    I=[m*(W*W+h*h)/12,m*(L*L+h*h)/12,m*(L*L+W*W)/12]
    for i in range(count):
        d={name:0. for name in header}
        d.update(time_wall_s=1800000000+int((i+1)*.01),pid=42,run_start_wall_s=1800000000,
                 reset_seq=reset,pose_seq=i+1,t_s=(i+1)*.01,dt_output_s=0 if i==0 else .01,
                 published=1,udf_schema=220,m_liq_kg=m,m_gvm_kg=m,m_mix_kg=mm,
                 vessel_mesh_volume_m3=L*W*H,mesh_cz_m=.05,mesh_volume_ratio=1,
                 COM_F_z_m=.034,COM_L_z_m=.034,COM_GVM_B_z_m=.034,
                 Q_w=1,Q0_w=1,Q_FB_w=1,
                 gravity_F_required_z=-3.71,gravity_case_z=-3.71,gravity_used_F_z=-3.71,
                 n_walls=6,n_load_steps=20,n_load_steps_raw=20,T_load_s=.01,loads_valid=1,
                 rho_config_valid=1,orient_measured=1,
                 cfg_rho_operating=0,cfg_rho_liquid=998.2,cfg_shell_in_feed=0,cfg_wall_shear=1,
                 cfg_gravity_mode=2,rho_liquid_mean_kg_m3=998.2,rho_liquid_min_kg_m3=998.2,
                 rho_liquid_max_kg_m3=998.2,liquid_volume_unfiltered_m3=volume,
                 liquid_mass_actual_kg=m,cfd_dt_s=.0005,expected_skip=20,cavity_center_B_z_m=.05,
                 F_wall_F_z=-3.71*mm,F_wall_B_z=-3.71*mm,F_rigid_F_z=-3.71*mm,
                 F_mom_F_z=-3.71*mm,wall_area_m2=2*(L*W+L*H+W*H),vessel_cells=10000,
                 V_inside_m3=volume,V_total_filtered_m3=volume,V_total_full_m3=volume)
        for j,a in enumerate('xyz'): d['I_GVM_'+a+a]=I[j];d[f'R_FB_{j}{j}']=1
        if i==0:
            for a in 'xyz': d['F_mom_F_'+a]=d['M_mom_O_F_'+a]=float('nan')
        rows.append(d)
    return header,rows,cfg


def write_rows(path,header,rows):
    with Path(path).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=header,extrasaction='raise')
        w.writeheader();w.writerows(rows)
