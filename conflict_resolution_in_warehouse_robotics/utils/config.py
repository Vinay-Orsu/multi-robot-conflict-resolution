# conflict_resolution_in_warehouse_robotics/utils/config.py

from __future__ import annotations

import os
from functools import lru_cache
from typing import Any, Dict, Optional

import yaml
from ament_index_python.packages import get_package_share_directory

PKG_NAME = "conflict-resolution-in-warehouse-robotics"
SHARE = get_package_share_directory(PKG_NAME)

@lru_cache(maxsize=None)
def get_share_dir(pkg_name: str = PKG_NAME) -> str:
    """
    Return the ROS 2 package share directory (cached).
    
    Args:
        pkg_name (str): Package name.
        
    Returns:
        str: Package share directory.
    """
    return get_package_share_directory(pkg_name)


@lru_cache(maxsize=None)
def get_configurations(config_file: str, pkg_name: str = PKG_NAME) -> Dict[str, Any]:
    """
    Load YAML config from: share/<pkg_name>/config/<config_file>.yaml
    Cached for the lifetime of the process.

    Args:
        config_file (str): Name of the config file (without .yaml).
        pkg_name (str): Package name.

    Returns:
        Dict[str, Any]: Configuration dictionary.
    """
    share = get_share_dir(pkg_name)
    config_path = os.path.join(share, "config", f"{config_file}.yaml")
    with open(config_path, "r") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Config file did not parse as dict: {config_path}")
    return data


def get_params_config() -> Dict[str, Any]:
    """
    Convenience: load config/params.yaml.
    
    Returns:
        Dict[str, Any]: Parameters configuration.
    """
    return get_configurations("params")


def load_yaml_config(file_path: str, key: Optional[str] = None) -> Dict[str, Any]:
    """
    Load a YAML configuration file from a given path.

    Args:
        file_path (str): Path to the YAML file.
        key (Optional[str]): If provided, return only the sub-dictionary for this key.

    Returns:
        Dict[str, Any]: Configuration dictionary.
    """
    with open(file_path, "r") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Config file did not parse as dict: {file_path}")
    if key is not None:
        return data.get(key, {})
    return data


def get_robot_id(namespace: str) -> str:
    """
    Extract robot ID from the given namespace.

    Args:
        namespace (str): The namespace string.
    
    Returns:
        str: Extracted robot ID.
    """
    return namespace.split('/')[-1] if '/' in namespace else namespace
