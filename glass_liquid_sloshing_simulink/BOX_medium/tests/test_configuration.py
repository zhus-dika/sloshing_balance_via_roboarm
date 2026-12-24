import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
ROOT=Path(__file__).resolve().parents[1]


class ConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.p=Path(self.tmp.name)
        shutil.copyfile(ROOT/'validation_config.json',self.p/'validation_config.json')
    def tearDown(self):self.tmp.cleanup()
    def run_setup(self,*args):
        return subprocess.run([sys.executable,str(ROOT/'configure_case.py'),'--directory',str(self.p),*args],capture_output=True,text=True)
    def test_zero_operating_density(self):
        r=self.run_setup('--rho-operating','0')
        self.assertEqual(r.returncode,0,r.stderr)
        self.assertEqual(json.loads((self.p/'validation_config.json').read_text())['operating_density_kg_m3'],0.)
    def test_refined_step(self):
        r=self.run_setup('--rho-operating','1.225','--cfd-dt','.00025')
        self.assertEqual(r.returncode,0,r.stderr)
        cfg=json.loads((self.p/'validation_config.json').read_text())
        self.assertEqual(cfg['steps_per_exchange'],40)
        self.assertIn('#define UDF_EXCHANGE_STEPS 40',(self.p/'box_case_config.h').read_text())
    def test_invalid_density_does_not_write_header(self):
        for rho in ['-1','nan','inf']:
            self.assertNotEqual(self.run_setup('--rho-operating',rho).returncode,0)
        self.assertFalse((self.p/'box_case_config.h').exists())
    def test_nonintegral_exchange_ratio(self):
        self.assertNotEqual(self.run_setup('--rho-operating','0','--cfd-dt','.0007').returncode,0)
        self.assertFalse((self.p/'box_case_config.h').exists())


if __name__=='__main__':unittest.main()
