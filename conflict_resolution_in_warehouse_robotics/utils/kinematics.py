# conflict_resolution_in_warehouse_robotics/utils/kinematics.py

from __future__ import annotations
import numpy as np
from typing import Tuple, Mapping, Any


def check_vel_limits(v: float, omega: float, cfg: Mapping[str, Any]) -> Tuple[float, float]:
    """
    Check and limit the linear and angular velocities based on maximum allowed values.
    
    Args:
        v (float): Linear velocity.
        omega (float): Angular velocity.
        cfg (Mapping[str, Any]): Configuration dictionary containing max velocity limits.
        
    Returns:
        Tuple[float, float]: Limited linear and angular velocities.
    """
    max_v = float(cfg["max_linear_vel"])
    max_w = float(cfg["max_angular_vel"])
    ratio = max(abs(v / max_v), abs(omega / max_w), 1.0)
    return float(v / ratio), float(omega / ratio)


def speed_transformation(v: float, omega: float, cfg: Mapping[str, Any]) -> Tuple[float, float]:
    """
    Transform linear and angular velocities to left and right wheel speeds.
    
    Args:
        v (float): Linear velocity in m/s.
        omega (float): Angular velocity in rad/s.
        cfg (Mapping[str, Any]): Configuration dictionary containing robot parameters.
        
    Returns:
        Tuple[float, float]: Left and right wheel speeds in rad/s.
    """
    wheel_sep = float(cfg["robot_wheel_separation"])
    wheel_rad = float(cfg["robot_wheel_radius"])

    v_l = v - omega * (wheel_sep / 2.0)
    v_r = v + omega * (wheel_sep / 2.0)
    return float(v_l / wheel_rad), float(v_r / wheel_rad)
