import unittest, numpy as np
from ultron.recon3d.tsdf import interp_pose, depth_to_color
from ultron.recon3d.export_colmap import select_keyframes

class T(unittest.TestCase):
    def test_interp(self):
        s = np.array([0., 1.]); P = np.stack([np.eye(4), np.eye(4)]); P[1, :3, 3] = [2, 0, 0]
        self.assertAlmostEqual(interp_pose(s, P, 0.25)[0, 3], 0.5)
    def test_depth_to_color_baseline(self):
        tf = [dict(child="head_color_frame", parent="head_link", t=[0, -0.0591, 0], q=[0, 0, 0, 1])]
        T = depth_to_color(tf); self.assertAlmostEqual(T[0, 3], -0.0591, places=4); self.assertAlmostEqual(abs(T[1, 3]) + abs(T[2, 3]), 0, places=6)
    def test_keyframes_skip_blur(self):
        P = [np.eye(4) for _ in range(5)]
        for i, p in enumerate(P): p[0, 3] = i * 0.2
        self.assertEqual(select_keyframes(P, [100, 1, 100, 100, 100]), [0, 2, 3, 4])
if __name__ == "__main__": unittest.main()
