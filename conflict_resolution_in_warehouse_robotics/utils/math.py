# conflict_resolution_in_warehouse_robotics/utils/math.py

from __future__ import annotations

import numpy as np


def finite(x, default: float = 0.0) -> float:
    """
    Return float(x) if finite; otherwise return default.
    
    Args:
        x: Input value.
        default (float): Default value if x is not finite.
        
    Returns:
        float: Finite value or default.
    """
    try:
        xf = float(x)
    except Exception:
        return float(default)
    if not np.isfinite(xf):
        return float(default)
    return float(xf)


def clamp(x: float, lo: float, hi: float) -> float:
    """
    Clamp x into [lo, hi].
    
    Args:
        x (float): Value to clamp.
        lo (float): Lower bound.
        hi (float): Upper bound.
        
    Returns:
        float: Clamped value.
    """
    return float(max(lo, min(hi, x)))


def normalize_angle(angle: float, positive: bool = False) -> float:
    """
    Normalize angle to [-pi, pi].
    
    Args:
        angle (float): Angle in radians.
        positive (bool): Defaults to False. If True, normalize to [0, 2pi]. Else [-pi, pi].
        
    Returns:
        float: Normalized angle in radians.
    """
    a = float(angle)
    if positive:
        a = a % (2.0 * np.pi)

    else:
        while a > np.pi:
            a -= 2.0 * np.pi
        while a < -np.pi:
            a += 2.0 * np.pi
    return a


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """
    Convert quaternion (x,y,z,w) to planar yaw (z-rotation).
    
    Args:
        qx (float): Quaternion x component.
        qy (float): Quaternion y component.
        qz (float): Quaternion z component.
        qw (float): Quaternion w component.
        
    Returns:
        float: Yaw angle in radians.
    """
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return float(np.arctan2(siny_cosp, cosy_cosp))


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    """
    Convert planar yaw (z-rotation) to quaternion (x,y,z,w).
    
    Args:
        yaw (float): Yaw angle in radians.
        
    Returns:
        tuple[float, float, float, float]: Quaternion (x,y,z,w).
    """
    cy = np.cos(yaw * 0.5)
    sy = np.sin(yaw * 0.5)
    return (0.0, 0.0, float(sy), float(cy))


def cross2(a: np.ndarray, b: np.ndarray) -> float:
    """
    2D cross product of vectors a and b.

    Args:
        a (np.ndarray): 2D vector.
        b (np.ndarray): 2D vector.

    Returns:
        float: Scalar cross product result.
    """
    return float(a[0] * b[1] - a[1] * b[0])
