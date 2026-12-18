import numpy as np
from scipy.spatial.transform import Rotation as R

class Pose:
    """Represents a pose as (position, quaternion) — quaternion in (w, x, y, z)."""
    def __init__(self, position, quat_xyzw):
        self.t = np.asarray(position, dtype=float)
        self.rot = R.from_quat(quat_xyzw)  # scipy uses xyzw internally

    def compose(self, other):
        """self * other  (apply other first, then self)"""
        new_rot = self.rot * other.rot
        new_t = self.t + self.rot.apply(other.t)
        return Pose.from_rotation(new_t, new_rot)

    def inverse(self):
        inv_rot = self.rot.inv()
        inv_t = -inv_rot.apply(self.t)
        return Pose.from_rotation(inv_t, inv_rot)

    def apply_to_point(self, point):
        return self.t + self.rot.apply(point)

    @classmethod
    def from_rotation(cls, t, rot: R):
        x, y, z, w = rot.as_quat()
        return cls(t, [w, x, y, z])

    def as_quat_wxyz(self):
        x, y, z, w = self.rot.as_quat()
        return np.array([w, x, y, z])

    def relative_to(self, other):
        """
        Returns the relative transform T_diff such that:
            self = T_diff * other
        i.e. T_diff = self * other^{-1}
        Interpretation: "how self differs from other", expressed in world frame.
        """
        return self.compose(other.inverse())

    def translation_diff(self, other):
        """Euclidean distance between positions."""
        return np.linalg.norm(self.t - other.t)

    def rotation_diff_deg(self, other):
        """
        Angular difference in degrees between self and other's rotation.
        Uses self * other^{-1}, robust to quaternion sign ambiguity.
        """
        rel_rot = self.rot * other.rot.inv()
        angle_rad = rel_rot.magnitude()
        return np.degrees(angle_rad)

    def diff(self, other):
        """
        Convenience method: returns a dict with translation and rotation
        differences, plus the full relative Pose.
        """
        return {
            "translation_diff": self.translation_diff(other),
            "rotation_diff_deg": self.rotation_diff_deg(other),
            "relative_pose": self.relative_to(other),
        }

    def __repr__(self):
        return f"Pose(t={self.t}, q_wxyz={self.as_quat_wxyz()})"