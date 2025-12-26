# covariance_helper.py
from typing import Iterable, List

def make_covariance(
    pose_std: Iterable[float] = (0.10, 0.10, 0.30),      # (x, y, yaw) [m, m, rad]
    twist_std: Iterable[float] = (0.20, 0.20, 0.30),     # (vx, vy, wz) [m/s, m/s, rad/s]
    pose_unobserved_variance: float = 1e3,
    twist_unobserved_variance: float = 1e3,
) -> (List[float], List[float]):
    """
    Returns:
      pose_cov (len 36), twist_cov (len 36) as flat row-major arrays.
      Conventional mapping:
        indices: 0:x, 7:y, 14:z, 21:roll, 28:pitch, 35:yaw
    """
    pose_cov = [0.0]*36
    twist_cov = [0.0]*36

    px, py, pyaw = pose_std
    tvx, tvy, twz = twist_std

    pose_cov[0]  = px*px
    pose_cov[7]  = py*py
    pose_cov[14] = pose_unobserved_variance   # z 미관측 → 큰 분산
    pose_cov[21] = pose_unobserved_variance   # roll 미관측
    pose_cov[28] = pose_unobserved_variance   # pitch 미관측
    pose_cov[35] = pyaw*pyaw

    twist_cov[0]  = tvx*tvx
    twist_cov[7]  = tvy*tvy
    twist_cov[14] = twist_unobserved_variance
    twist_cov[21] = twist_unobserved_variance
    twist_cov[28] = twist_unobserved_variance
    twist_cov[35] = twz*twz

    return pose_cov, twist_cov
