from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Tuple, Union


REQUIRED_NAV_RUNTIME_PACKAGES: Tuple[str, ...] = (
    'nav2_bringup',
    'nav2_amcl',
    'nav2_map_server',
    'nav2_bt_navigator',
    'nav2_costmap_2d',
    'nav2_navfn_planner',
    'nav2_dwb_controller',
    'nav2_smoother',
    'nav2_behaviors',
    'nav2_waypoint_follower',
    'nav2_velocity_smoother',
    'cartographer_ros',
    'robot_localization',
)

DEFAULT_NAV_SHARE_DIRS: Tuple[Path, ...] = (
    Path('/opt/tros/humble/share'),
    Path('/opt/ros/humble/share'),
)


@dataclass(frozen=True)
class RuntimeCheckResult:
    share_dir: Path
    present: Tuple[str, ...]
    missing: Tuple[str, ...]

    @property
    def ready(self) -> bool:
        return not self.missing


def check_nav_runtime(
    share_dir: Union[str, Path, None] = None,
    required_packages: Iterable[str] = REQUIRED_NAV_RUNTIME_PACKAGES,
) -> RuntimeCheckResult:
    if share_dir is None or str(share_dir).strip().lower() == 'auto':
        best_result = None
        for candidate in DEFAULT_NAV_SHARE_DIRS:
            candidate_result = check_nav_runtime(candidate, required_packages)
            if candidate_result.ready:
                return candidate_result
            if best_result is None or len(candidate_result.present) > len(best_result.present):
                best_result = candidate_result
        return best_result or RuntimeCheckResult(
            share_dir=DEFAULT_NAV_SHARE_DIRS[0],
            present=(),
            missing=tuple(required_packages),
        )

    share_path = Path(share_dir)
    present = []
    missing = []
    for package_name in required_packages:
        if (share_path / package_name).exists():
            present.append(package_name)
        else:
            missing.append(package_name)
    return RuntimeCheckResult(
        share_dir=share_path,
        present=tuple(present),
        missing=tuple(missing),
    )
