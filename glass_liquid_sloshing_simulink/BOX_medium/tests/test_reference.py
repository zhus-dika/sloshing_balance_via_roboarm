import csv
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from check_reference_loads import compare_reference
from log_fixture import make_rows,write_rows


class ReferenceTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();p=Path(self.tmp.name)
        self.a=p/'udf.csv';self.b=p/'ref.csv'
        h,self.rows,_=make_rows();write_rows(self.a,h,self.rows)
        self.refs=[[i*.0005,0,0,self.rows[0]['F_wall_F_z'],0,0,0] for i in range(1,4001)]
    def tearDown(self):self.tmp.cleanup()
    def check(self):
        with self.b.open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['t_s','F_x','F_y','F_z','M_x','M_y','M_z']);w.writerows(self.refs)
        return compare_reference(self.a,self.b,np.zeros(3))
    def test_exact_report(self):self.assertEqual(self.check()['status'],'PASS')
    def test_wrong_force_sign(self):
        for r in self.refs:r[3]*=-1
        self.assertEqual(self.check()['status'],'FAIL')
    def test_missing_reference_step(self):
        del self.refs[2500]
        self.assertEqual(self.check()['status'],'INCOMPLETE')


if __name__=='__main__':unittest.main()
