from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from compare_runs import compare
from log_fixture import make_rows,write_rows


class CompareTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.a=Path(self.tmp.name)/'a.csv';self.b=Path(self.tmp.name)/'b.csv'
        self.header,self.rows,self.cfg=make_rows()
        write_rows(self.a,self.header,self.rows)
    def tearDown(self):self.tmp.cleanup()
    def run_compare(self):
        write_rows(self.b,self.header,self.rows)
        return compare(self.a,self.b,self.cfg)
    def test_identical(self):self.assertEqual(self.run_compare()['status'],'PASS')
    def test_force_bias(self):
        for d in self.rows:d['F_slosh_B_x']=.002
        self.assertEqual(self.run_compare()['status'],'FAIL')
    def test_different_motion(self):
        self.rows[-1]['C_x_m']=.001
        self.assertEqual(self.run_compare()['status'],'INCOMPLETE')
    def test_different_time_grid(self):
        self.rows[-1]['t_s']+=.001
        self.assertEqual(self.run_compare()['status'],'INCOMPLETE')
    def test_refined_CFD_step_same_H(self):
        for d in self.rows:d['cfd_dt_s']=.00025;d['n_load_steps']=d['n_load_steps_raw']=d['expected_skip']=40
        self.assertEqual(self.run_compare()['status'],'PASS')


if __name__=='__main__':unittest.main()
