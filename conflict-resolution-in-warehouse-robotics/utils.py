import sys, os
import yaml

from ament_index_python.packages import get_package_share_directory
import numpy as np
from enum import IntEnum

PKG = 'conflict-resolution-in-warehouse-robotics'
SHARE = get_package_share_directory(PKG)

def get_configurations(config_file: str) -> dict:
    config_path = os.path.join(SHARE, 'config', f'{config_file}.yaml')
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)
    
CONFIG = get_configurations('params')

class STATE(IntEnum):
    """
    Enum for robot states.
    """
    IDLE = 0
    MOVE = 1
    CONFLICT = 2
    STOP = 3
    WAIT = 4
    ERROR = 5

class SimObject:
    """
    Class representing a simulation object.
    """
    def __init__(self, model, node):
        """
        Initializes the simulation object.

        Attributes:
            model: The python model of the object (Python class).
            node: The node representing the object in the simulation (Webots node).
        """
        self.model = model
        self.node = node

def finite(x, default=0.0):
    try:
        xf = float(x)
    except Exception:
        return default
    if np.isnan(xf) or np.isinf(xf):
        return default
    return xf


def normalize_angle(angle):
    """
    Normalize an angle to the range [-pi, pi].

    Args:
        angle (float): Angle in radians.

    Returns:
        float: Normalized angle in radians.
    """
    while angle > np.pi:
        angle -= 2 * np.pi
    while angle < -np.pi:
        angle += 2 * np.pi
    return angle

def quat_to_yaw(qx, qy, qz, qw):
    """
    Convert a quaternion to a yaw angle.

    Args:
        qx (float): Quaternion x component.
        qy (float): Quaternion y component.
        qz (float): Quaternion z component.
        qw (float): Quaternion w component.

    Returns:
        float: Yaw angle in radians.
    """
    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = np.arctan2(siny_cosp, cosy_cosp)
    return yaw

def world_to_grid(x, y, grid_resolution, grid_size) -> list:
    """
    Convert world coordinates to grid indices.

    Args:
        x (float): World x position (meters).
        y (float): World y position (meters).
        grid_resolution (float): Size of each grid cell (meters).
        grid_size (int): Total number of grid cells along one axis (assumes square grid).

    Returns:
        list: [row, col] indices in the grid.
    """
    center = grid_size // 2
    row = int(x / grid_resolution) + center
    col = int(y / grid_resolution) + center
    return [int(row), int(col)]

def grid_to_world(row, col, grid_resolution, grid_size) -> list:
    """
    Convert grid indices back to world coordinates.

    Args:
        row (int): Row index in grid.
        col (int): Column index in grid.
        grid_resolution (float): Size of each grid cell (meters).
        grid_size (int): Total number of grid cells along one axis (assumes square grid).

    Returns:
        list: [x, y] world coordinates (meters).
    """
    center = grid_size // 2
    x = (row - center) * grid_resolution
    y = (col - center) * grid_resolution
    return [float(x), float(y)]

def a_star_path(grid,
                start_point,
                end_point) -> np.ndarray:   
        """
        Find a path using A* algorithm.
        
        Args:
            grid (np.ndarray): 2D numpy array representing the grid.
            start_point (tuple): Starting point as (row, col) indices in the grid.
            end_point (tuple): Ending point as (row, col) indices in the grid.
        
        Returns:
            np.ndarray: Array of points representing the path from start to end.
        """  
        grid = Grid(matrix=grid)
        start = grid.node(int(start_point[0]), 
                        int(start_point[1]))
        end = grid.node(int(end_point[0]), 
                        int(end_point[1]))
        finder = BiAStarFinder(
                    heuristic=heuristic.chebyshev,
                    diagonal_movement=diagonal_movement.DiagonalMovement.only_when_no_obstacle)
        grid_path, _ = finder.find_path(start, end, grid)
        
        path = np.array([])
        for grid_node in grid_path:
            x, y = grid_node.x, grid_node.y
            path = np.append(path, [x, y])
        path = path.reshape(-1, 2)

        return path

def check_vel_limits(v: float, omega: float) -> tuple:
    """
    Ceck the limits of the velocities

    Args:
        v (float): Linear velocity
        omega (float): Angular velocity

    Returns:
        tuple: Linear velocity, Angular velocity
    """
    ratio = max(
                 np.fabs(v / CONFIG['max_linear_vel']), 
                 np.fabs(omega / CONFIG['max_angular_vel'])
                ) 
    v /= ratio 
    omega /= ratio 
    return v, omega

def speed_transformation(v: float, omega) -> tuple:
    """
    Transform linear and angular velocities to left and right wheel speeds.
    
    Args:
        v (float): Linear velocity in m/s.
        w (float): Angular velocity in rad/s.
        
    Returns:
        tuple: Left and right wheel speeds in rad/s.
    """
    
    ## in m/s 
    v_L = v - (omega * (CONFIG['robot_wheel_separation']/2.0))
    v_R = v + (omega * (CONFIG['robot_wheel_separation']/2.0))
    
    ## to rad/s 
    v_L = v_L / CONFIG['robot_wheel_radius']
    v_R = v_R / CONFIG['robot_wheel_radius']
        
    return v_L, v_R

def grid_to_world(row: int, col: int, resolution: float, grid_size: int) -> tuple[float, float]:
    """Convert grid coordinates to world coordinates"""
    x = col * resolution
    y = row * resolution
    return (x, y)