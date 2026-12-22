import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from check_simulation import audit,REQUIRED,render
from log_fixture import make_rows,write_rows,header_from_c


class LogTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(prefix='box22_log_')
        self.path=Path(self.tmp.name)/'feed.dat.box_v2_2.csv'
        self.header,self.rows,self.cfg=make_rows()

    def tearDown(self): self.tmp.cleanup()

    def run_audit(self,**kw):
        write_rows(self.path,self.header,self.rows)
        r=audit(self.path,self.cfg,scenario='rest',end_time=2.,balance_confirmed=True,**kw)
        json.dumps(r,allow_nan=False)
        render(r)
        return r

    def has_failure(self,r,name):
        self.assertTrue(any(x['name']==name and x['status']=='FAIL' for x in r['checks']),r)

    def test_actual_c_csv_schema(self):
        self.assertEqual(len(self.header),len(set(self.header)))
        self.assertFalse(REQUIRED-set(self.header))

    def test_clean_rest(self): self.assertEqual(self.run_audit()['status'],'PASS')

    def test_two_reset_episodes(self):
        self.rows+=make_rows(reset=1)[1]
        r=self.run_audit()
        self.assertEqual(r['status'],'PASS');self.assertEqual(r['episodes'],2)

    def test_missing_middle_packet(self):
        del self.rows[55]
        self.has_failure(self.run_audit(),'exchange_step')

    def test_early_termination(self):
        del self.rows[-10:]
        self.has_failure(self.run_audit(),'last_output')

    def test_operating_density_mismatch(self):
        self.cfg['operating_density_kg_m3']=1.225
        self.has_failure(self.run_audit(),'operating_density')

    def test_density_unset(self):
        self.cfg['operating_density_kg_m3']=None
        self.assertEqual(self.run_audit()['status'],'INCOMPLETE')

    def test_spurious_rest_force(self):
        for d in self.rows:
            d['F_wall_F_z']+=.01;d['F_wall_B_z']+=.01;d['F_slosh_B_z']+=.01
        self.has_failure(self.run_audit(),'rest_force')

    def test_mass_loss(self):
        self.rows[-1]['liquid_mass_actual_kg']*=.99
        self.has_failure(self.run_audit(),'liquid_mass_drift')

    def test_false_COM(self):
        self.rows[140]['COM_L_x_m']=.000561
        self.has_failure(self.run_audit(),'COM_transform')

    def test_nonphysical_inertia(self):
        self.rows[140]['I_GVM_xx']=.01
        self.has_failure(self.run_audit(),'GVM_inertia')

    def test_nonfinite_values(self):
        self.rows[140]['COM_L_x_m']=float('nan')
        self.has_failure(self.run_audit(),'finite_values')

    def test_invalid_load_packet(self):
        self.rows[140]['loads_valid']=0;self.rows[140]['n_load_steps']=0
        self.has_failure(self.run_audit(),'valid_loads')

    def test_malformed_last_row(self):
        write_rows(self.path,self.header,self.rows)
        text=self.path.read_text();self.path.write_text(text.rsplit(',',1)[0])
        r=audit(self.path,self.cfg,end_time=2.)
        self.assertEqual(r['status'],'INCOMPLETE')

    def test_fatal_error_marker(self):
        self.path.with_name('feed.dat.error').write_text('invalid_wall_geometry_or_axes')
        self.has_failure(self.run_audit(),'error_marker')

    def test_fault_before_first_good_row(self):
        self.path.with_name('feed.dat.faults.csv').write_text('time_wall_s,pid,run_start_wall_s,reset_seq,t_s,reason\n1,42,1,0,.001,invalid_wall_geometry_or_axes\n')
        r=audit(self.path,self.cfg,end_time=2.)
        self.has_failure(r,'fatal_faults');self.assertEqual(r['status'],'FAIL')

    def test_unconfirmed_balance_is_not_pass(self):
        write_rows(self.path,self.header,self.rows)
        r=audit(self.path,self.cfg,end_time=2.,balance_confirmed=False)
        self.assertEqual(r['status'],'WARN')


if __name__=='__main__': unittest.main()
