import unittest
from numeric_diag import perturb_audit
class PerturbationTest(unittest.TestCase):
    def test_exact(self):
        self.assertTrue(perturb_audit('MAP_DIAG_PERTURB requested=2e-05 applied=1.99e-05 p=',.00002,False)['pass_'])
    def test_absent_and_wrong(self):
        self.assertFalse(perturb_audit('',0.,False)['pass_'])
        self.assertFalse(perturb_audit('MAP_DIAG_PERTURB requested=0 applied=0 p=',.00002,False)['pass_'])
    def test_serial_marker(self):
        t='MAP_DIAG_PERTURB requested=0 applied=0 p='
        self.assertFalse(perturb_audit(t,0.,True)['pass_'])
        self.assertTrue(perturb_audit(t+'\nMAP_DIAG_SERIAL max_allowed_parallelism=1',0.,True)['pass_'])
