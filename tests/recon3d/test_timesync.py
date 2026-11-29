import unittest, numpy as np
from ultron.recon3d.timesync import estimate_offset, hand_eye_rotation
from scipy.spatial.transform import Rotation as R

class T(unittest.TestCase):
    def test_offset(self):
        rng = np.random.default_rng(0)
        it = np.arange(0, 60, 0.01)
        w = np.cumsum(rng.normal(size=(len(it), 3)), 0); w = np.apply_along_axis(lambda x: np.convolve(x, np.ones(30)/30, 'same'), 0, w)
        tl = np.arange(2, 58, 0.1); true = 0.037
        wl = np.stack([np.interp(tl + true, it, w[:, k]) for k in range(3)], 1)
        d, c, r = estimate_offset(tl, wl, it, w)
        self.assertAlmostEqual(d, true, delta=0.004); self.assertGreater(c, 0.95)
    def test_rot(self):
        Rt = R.from_euler("xyz", [0.1, -0.2, 0.3]).as_matrix()
        a = np.random.default_rng(1).normal(size=(200, 3))
        self.assertLess(np.abs(hand_eye_rotation(a, a @ Rt.T) - Rt).max(), 1e-6)
if __name__ == "__main__": unittest.main()
