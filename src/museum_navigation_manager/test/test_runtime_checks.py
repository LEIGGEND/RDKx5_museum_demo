from pathlib import Path

from museum_navigation_manager.runtime_checks import check_nav_runtime


def test_check_nav_runtime_reports_missing_packages(tmp_path: Path) -> None:
    share_dir = tmp_path / 'share'
    share_dir.mkdir()
    (share_dir / 'nav2_bringup').mkdir()
    (share_dir / 'robot_localization').mkdir()

    result = check_nav_runtime(
        share_dir,
        required_packages=('nav2_bringup', 'nav2_map_server', 'robot_localization'),
    )

    assert result.ready is False
    assert result.present == ('nav2_bringup', 'robot_localization')
    assert result.missing == ('nav2_map_server',)


def test_check_nav_runtime_ready_when_all_packages_exist(tmp_path: Path) -> None:
    share_dir = tmp_path / 'share'
    share_dir.mkdir()
    for package_name in ('nav2_bringup', 'nav2_map_server'):
        (share_dir / package_name).mkdir()

    result = check_nav_runtime(
        share_dir,
        required_packages=('nav2_bringup', 'nav2_map_server'),
    )

    assert result.ready is True
    assert result.missing == ()


def test_check_nav_runtime_auto_selects_best_available_share_dir(tmp_path: Path) -> None:
    first = tmp_path / 'first'
    second = tmp_path / 'second'
    first.mkdir()
    second.mkdir()
    (second / 'nav2_bringup').mkdir()
    (second / 'nav2_map_server').mkdir()

    import museum_navigation_manager.runtime_checks as runtime_checks

    original_dirs = runtime_checks.DEFAULT_NAV_SHARE_DIRS
    runtime_checks.DEFAULT_NAV_SHARE_DIRS = (first, second)
    try:
        result = runtime_checks.check_nav_runtime(
            None,
            required_packages=('nav2_bringup', 'nav2_map_server'),
        )
    finally:
        runtime_checks.DEFAULT_NAV_SHARE_DIRS = original_dirs

    assert result.ready is True
    assert result.share_dir == second
