"""IMU<->LiDAR time offset and rotation from angular-rate correlation."""
import numpy as np
from scipy.spatial.transform import Rotation as R

def lidar_rates(stamps, poses):
    """Angular velocity (body frame, rad/s) between consecutive scans, at midpoints."""
    t = 0.5 * (stamps[1:] + stamps[:-1]); dt = np.diff(stamps)
    rel = R.from_matrix(np.einsum("nij,njk->nik", np.transpose(poses[:-1, :3, :3], (0, 2, 1)), poses[1:, :3, :3]))
    return t, rel.as_rotvec() / dt[:, None]

def estimate_offset(t_l, w_l, imu_t, imu_w, search=0.4, step=0.002):
    """offset d such that w_imu(t + d) ~ w_lidar(t). Returns d, peak ratio."""
    m = np.linalg.norm(w_l, axis=1)
    best = []
    for d in np.arange(-search, search + step, step):
        ti = t_l + d
        ok = (ti > imu_t[0]) & (ti < imu_t[-1])
        if ok.sum() < 20: best.append(-1); continue
        wi = np.stack([np.interp(ti[ok], imu_t, imu_w[:, k]) for k in range(3)], 1)
        a, b = np.linalg.norm(wi, axis=1), m[ok]
        best.append(np.corrcoef(a, b)[0, 1] if a.std() > 0 and b.std() > 0 else -1)
    best = np.array(best); i = int(best.argmax())
    far = np.abs(np.arange(len(best)) - i) > int(0.05 / step)
    return -search + i * step, best[i], best[i] / max(best[far].max(), 1e-6)

def hand_eye_rotation(w_l, w_i):
    """Rotation R with w_i ~ R w_l (Kabsch)."""
    H = w_l.T @ w_i; U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T
