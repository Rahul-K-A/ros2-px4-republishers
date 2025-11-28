# Reference implementation: Kousheek C's nmpc_ros code in github

import numpy as np
import quaternion

def frd2fluRotation(quat_frd : quaternion.quaternion) -> quaternion.quaternion:
    """Convert a quaternion from FRD to FLU frame."""
    quat_flu = quaternion.quaternion(0, 1, 0, 0)

    quat_flu = quat_frd * quat_flu;
    return quat_flu;


def frd2fluAngVel(ang_vel_frd : np.ndarray) -> np.ndarray:
    """Convert angular velocity from FRD to FLU frame."""
    ang_vel_flu = np.array([ang_vel_frd[0], -ang_vel_frd[1], -ang_vel_frd[2]])
    return ang_vel_flu;

def ned2enuRotation(quat_ned : quaternion.quaternion) -> quaternion.quaternion:
    """Convert a quaternion from NED to ENU frame."""
    quat_enu = quaternion.quaternion(0, np.sqrt(2)/2, np.sqrt(2)/2, 0)

    quat_enu = quat_enu * quat_ned;
    return quat_enu;

def ned2enuPosition(pos_ned : np.ndarray) -> np.ndarray:
    """Convert position from NED to ENU frame."""
    pos_enu = np.array([pos_ned[1], pos_ned[0], -pos_ned[2]])
    return pos_enu;

def nedfrd2enufluRotation(quat_ned : quaternion.quaternion) -> quaternion.quaternion:
    """Convert a quaternion from NED-FRD to ENU-FLU frame."""
    quat_ned_flu = frd2fluRotation(quat_ned)
    quat_enu_flu = ned2enuRotation(quat_ned_flu)
    return quat_enu_flu

def distance(pos1 : np.ndarray, pos2 : np.ndarray) -> float:
    """Compute Euclidean distance between two 3D points."""
    return np.linalg.norm(pos1 - pos2)

