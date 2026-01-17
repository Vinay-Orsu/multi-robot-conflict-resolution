import os
import yaml
from ament_index_python.packages import get_package_share_directory

PKG = "conflict-resolution-in-warehouse-robotics"


def _load_yaml(path: str) -> dict:
    with open(path, "r") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"RViz map YAML must be a dict, got: {type(data)}")
    return data


def get_rviz_config_path(
    scenario_id: str,
    mapping_yaml_rel: str = "config/rviz/scenario_rviz_map.yaml",
) -> str:
    """
    Returns an absolute .rviz path for a given scenario_id.

    mapping_yaml_rel is relative to package share dir.
    """
    share = get_package_share_directory(PKG)
    mapping_path = os.path.join(share, mapping_yaml_rel)

    if not os.path.exists(mapping_path):
        raise FileNotFoundError(f"RViz scenario mapping YAML not found: {mapping_path}")

    m = _load_yaml(mapping_path)

    scenario_id = (scenario_id or "").strip()
    rel = m.get(scenario_id, None)

    if rel is None:
        rel = m.get("default", None)

    if rel is None:
        raise KeyError(
            f"No RViz config mapped for scenario '{scenario_id}' and no 'default' in {mapping_path}"
        )

    # allow either "rviz/..." or direct "config/rviz/..."
    rel = rel.lstrip("/")

    # Most people will store under config/rviz/...
    # If they stored "rviz/...", join under config/rviz
    cand1 = os.path.join(share, "config", rel)        # if rel starts with rviz/...
    cand2 = os.path.join(share, rel)                  # if rel already includes config/...

    if os.path.exists(cand2):
        return cand2
    if os.path.exists(cand1):
        return cand1

    # last-resort: treat rel relative to share/config/rviz
    cand3 = os.path.join(share, "config", "rviz", rel)
    if os.path.exists(cand3):
        return cand3

    # show helpful error
    raise FileNotFoundError(
        f"RViz config not found for scenario '{scenario_id}'. Tried:\n"
        f"  {cand2}\n  {cand1}\n  {cand3}"
    )
