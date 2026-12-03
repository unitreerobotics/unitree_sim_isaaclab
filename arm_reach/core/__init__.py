"""Pure torch robot geometry (FK, collision spheres / boxes, CBF, command filter, config net) - no Isaac dependency."""
from .obb import quat_xyzw_to_matrix, sphere_obb_clearance
from .kinematics import UrdfKinematics, matrix_to_quat_xyzw, matrix_to_rot6d, relative_pose, rotation_error
from .arm_geometry import G1DArmModel, RIGHT_ARM_JOINTS

__all__ = [
    "quat_xyzw_to_matrix", "sphere_obb_clearance", "UrdfKinematics", "matrix_to_quat_xyzw",
    "matrix_to_rot6d", "relative_pose", "rotation_error", "G1DArmModel", "RIGHT_ARM_JOINTS",
]
from .command_filter import JointCommandFilter
