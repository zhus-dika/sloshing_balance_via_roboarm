import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from load_fixture import rigid_test,axes_test,com_test


class CMathTests(unittest.TestCase):
    def test_rest_and_translation(self):
        for v in [[0,0,0],[.001,0,0]]:
            r=rigid_test('translation',[0,0,0],[0,0,0],v1=v)
            self.assertLess(r['F_norm_mN'],1e-8)
            self.assertLess(r['M_norm_mNm'],1e-8)
            self.assertEqual(r['n_load'],20)

    def test_inertia_at_start_and_step_refinement(self):
        r=rigid_test('jump',[.2,.4,-.1],[1,.7,.5])
        fine=rigid_test('jump',[.2,.4,-.1],[1,.7,.5],T=.005)
        self.assertLess(r['M_norm_mNm'],.001)
        self.assertLess(fine['M_norm_mNm'],r['M_norm_mNm']/3.)

    def test_explicit_density_zero_and_nonzero(self):
        for rho in [0.,1.225,5.]:
            r=rigid_test('rho',[0,0,0],[0,0,0],rho_operating=rho)
            self.assertLess(r['F_norm_mN'],1e-8)
            self.assertLess(r['M_norm_mNm'],1e-8)
            self.assertAlmostEqual(r['rho_operating'],rho)
            self.assertEqual(r['n_load'],20)

    def test_nonzero_density_rotating_window_mean(self):
        r=rigid_test('rho_rotation',[1,.7,.5],[1,.7,.5],rho_operating=100.)
        self.assertLess(r['F_norm_mN'],.001)
        self.assertLess(r['M_norm_mNm'],.001)

    def test_density_does_not_depend_on_spatial_spread(self):
        for spread in [0.,.5e-6,2e-6,.1]:
            r=rigid_test('density_spread',[0,0,0],[0,0,0],updates={
                'ph_min':[1.225*(1-spread),998.2], 'ph_max':[1.225*(1+spread),998.2]})
            self.assertEqual(r['rho_operating'],0.)
            self.assertEqual(r['n_load'],20)

    def test_unset_or_nonfinite_density_invalidates_loads(self):
        for rho in [-1.,float('nan'),float('inf')]:
            r=rigid_test('invalid_rho',[0,0,0],[0,0,0],updates={'rho_override':rho,'mx_Ek':1.})
            self.assertEqual(r['n_load'],0)
            self.assertEqual(r['F_norm_mN'],0.)
            self.assertEqual(r['M_norm_mNm'],0.)
            self.assertEqual(r['E_kin'],0.)

    def test_incomplete_window_invalidates_loads(self):
        for update in [{'ld_bad_steps':1},{'ld_steps':19},{'ld_Fp':[float('nan'),0,0]}]:
            r=rigid_test('invalid_window',[0,0,0],[0,0,0],updates=update)
            self.assertEqual(r['n_load'],0)
            self.assertEqual(r['F_norm_mN'],0.)
            self.assertEqual(r['M_norm_mNm'],0.)

    def test_measured_axes_across_old_two_degree_threshold(self):
        for angle in [0.,.5,1.99,2.01,3.,30.,179.]:
            expected=Rotation.from_euler('y',angle,degrees=True).as_matrix()
            valid,R,error=axes_test(expected)
            self.assertEqual(valid,1)
            np.testing.assert_allclose(R,expected,atol=1e-12)
            # A fixed COM must remain fixed despite translation and pose disagreement.
            for origin in [np.zeros(3),np.array([.02,-.007,.013])]:
                cb=np.array([0,0,.034])
                measured=com_test(expected,origin,cb)
                np.testing.assert_allclose(measured,cb,atol=1e-12)

    def test_bad_normals_cannot_be_replaced_by_pose(self):
        def zero_x(a,v): a[:3]=0;return a,v
        def flipped_y(a,v): a[3:6]*=-1;return a,v
        def nonorthogonal(a,v): a[3]+=.001;return a,v
        def missing_area(a,v): v[2]=0;return a,v
        def nonfinite(a,v): a[4]=float('nan');return a,v
        for corrupt in [zero_x,flipped_y,nonorthogonal,missing_area,nonfinite]:
            valid,R,error=axes_test(np.eye(3),corrupt)
            self.assertEqual(valid,0)
            self.assertTrue(np.isnan(R).all())


if __name__=='__main__': unittest.main()
