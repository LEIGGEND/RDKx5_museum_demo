"""Regression tests for the museum_navigation_manager singleton cleanup.

Background
----------
The guide page used to call ``start_navigation_manager_mock/nav2`` without
first clearing any leftover ``museum_navigation_manager`` process. When a
previous launch or a manual ``ros2 launch`` had left a node behind, the new
button click would start a *second* instance under the same hard-coded
``/museum_navigation_manager`` ROS node name, producing duplicate nodes in
the ROS graph and confusing the ``_ros_node_registered`` readiness probe.

The structural fix is a true code-level singleton per touch panel session:

* Each touch panel session derives a unique ROS node name
  ``museum_navigation_manager_<panel_pid>`` and passes it to the launch file
  via the ``node_name`` argument.
* Before starting a new manager, the panel ``pkill``s any leftover
  ``museum_navigation_manager*`` process. If pkill fails or times out, the
  start is refused with a clear status.
* The stop action also ``pkill``s ALL nodes whose name starts with
  ``museum_navigation_manager`` (other sessions included).
* The readiness check uses manager topic endpoints, not only ``ros2 node list``.

These tests pin the contract above.
"""

from unittest.mock import MagicMock, patch

import pytest

from robot_touch_panel.main import (
    NAVIGATION_MANAGER_CLEANUP_PATTERNS,
    NAVIGATION_MANAGER_NODE_PREFIX,
    TouchPanelApp,
    build_navigation_manager_node_name,
    kill_stale_navigation_managers,
)


# ---------------------------------------------------------------------------
# Unique node name helper
# ---------------------------------------------------------------------------


def test_build_navigation_manager_node_name_uses_panel_pid() -> None:
    """The unique node name embeds the touch panel PID."""
    assert build_navigation_manager_node_name(1234) == 'museum_navigation_manager_1234'


def test_build_navigation_manager_node_name_uses_constant_prefix() -> None:
    """The unique node name uses the shared module-level prefix."""
    name = build_navigation_manager_node_name(99)
    assert name.startswith(f'{NAVIGATION_MANAGER_NODE_PREFIX}_')


def test_build_navigation_manager_node_name_is_distinct_per_pid() -> None:
    """Two different PIDs produce two different node names (no collision)."""
    assert build_navigation_manager_node_name(1) != build_navigation_manager_node_name(2)


# ---------------------------------------------------------------------------
# Singleton cleanup helper
# ---------------------------------------------------------------------------


def _completed_pkill(returncode: int = 0) -> MagicMock:
    completed = MagicMock()
    completed.returncode = returncode
    completed.stdout = b''
    completed.stderr = b''
    return completed


def test_kill_stale_navigation_managers_returns_ok_when_pkill_finds_target() -> None:
    """rc=0 (one or more processes signaled) is treated as success."""
    with patch('subprocess.run', return_value=_completed_pkill(0)) as run_mock:
        ok, msg = kill_stale_navigation_managers()
    assert ok is True
    assert msg == 'ok'
    # pkill was invoked once per cleanup pattern
    assert run_mock.call_count == len(NAVIGATION_MANAGER_CLEANUP_PATTERNS)
    for call in run_mock.call_args_list:
        args = call.args[0]
        assert args[0] == 'pkill'
        assert args[1] == '-f'


def test_kill_stale_navigation_managers_returns_ok_when_no_target() -> None:
    """rc=1 (no matching process) is also success — nothing to clean up."""
    with patch('subprocess.run', return_value=_completed_pkill(1)):
        ok, msg = kill_stale_navigation_managers()
    assert ok is True
    assert msg == 'ok'


def test_kill_stale_navigation_managers_returns_failure_on_pkill_error() -> None:
    """rc>=2 (syntax / fatal) is surfaced as a clear failure message."""
    with patch('subprocess.run', return_value=_completed_pkill(2)):
        ok, msg = kill_stale_navigation_managers()
    assert ok is False
    assert 'rc=2' in msg
    assert 'museum_navigation_manager' in msg


def test_kill_stale_navigation_managers_returns_failure_on_timeout() -> None:
    """A pkill that times out is surfaced as a clear failure message."""
    import subprocess

    with patch(
        'subprocess.run',
        side_effect=subprocess.TimeoutExpired(cmd='pkill', timeout=2.0),
    ):
        ok, msg = kill_stale_navigation_managers(timeout_sec=2.0)
    assert ok is False
    assert 'timed out' in msg
    assert '2.0s' in msg


def test_kill_stale_navigation_managers_uses_launch_and_lib_patterns() -> None:
    """The cleanup must target both the launch script and the node executable."""
    with patch('subprocess.run', return_value=_completed_pkill(0)) as run_mock:
        kill_stale_navigation_managers()
    invoked_patterns = [call.args[0][2] for call in run_mock.call_args_list]
    assert any('museum_navigation_manager.launch.py' in p for p in invoked_patterns)
    assert any('/museum_navigation_manager/lib/' in p for p in invoked_patterns)


# ---------------------------------------------------------------------------
# Wiring: start/stop must use the unique name and the cleanup helper
# ---------------------------------------------------------------------------


def _stub_app(*, node_registered: bool = False) -> MagicMock:
    """Provide just enough surface for the start/stop code paths under test."""
    app = MagicMock()
    app.navigation_manager_node_name = 'museum_navigation_manager_4242'
    app.navigation_manager_process = MagicMock()
    app.navigation_manager_process.running = False
    app.navigation_manager_process.start.return_value = True
    app.navigation_manager_process.last_error = ''
    app.navigation_manager_process.log_path = '/tmp/robot_touch_panel_museum_navigation_manager.log'
    app._ros_node_registered = MagicMock(return_value=node_registered)
    app._navigation_manager_available = MagicMock(return_value=node_registered)
    app._workspace_command = MagicMock(return_value='echo stub')
    app._ros_action_registered = MagicMock(return_value=True)
    app._wait_for_navigation_manager = MagicMock(return_value=True)
    app.guide_navigation_mode = MagicMock()
    return app


def test_start_navigation_manager_runs_cleanup_before_launch() -> None:
    """Start MUST call kill_stale_navigation_managers before any new launch."""
    app = _stub_app(node_registered=False)
    with patch(
        'robot_touch_panel.main.kill_stale_navigation_managers',
        return_value=(True, 'ok'),
    ) as cleanup:
        TouchPanelApp._start_navigation_manager_with_executor(app, 'mock')
    cleanup.assert_called_once_with()
    app._navigation_manager_available.assert_called()
    app.navigation_manager_process.start.assert_called_once()


def test_start_navigation_manager_aborts_when_cleanup_fails() -> None:
    """If pkill fails or times out, start is refused with a clear status."""
    app = _stub_app(node_registered=False)
    with patch(
        'robot_touch_panel.main.kill_stale_navigation_managers',
        return_value=(False, 'pkill rc=2'),
    ):
        TouchPanelApp._start_navigation_manager_with_executor(app, 'nav2')
    # The new manager was NOT started.
    app.navigation_manager_process.start.assert_not_called()
    app._wait_for_navigation_manager.assert_not_called()
    status = app.set_status.call_args.args[0]
    assert '启动失败' in status
    assert '清理' in status
    assert 'pkill rc=2' in status


def test_start_navigation_manager_skips_cleanup_when_panel_process_is_running() -> None:
    app = _stub_app(node_registered=True)
    app.navigation_manager_process.running = True

    with patch('robot_touch_panel.main.kill_stale_navigation_managers') as cleanup:
        TouchPanelApp._start_navigation_manager_with_executor(app, 'mock')

    cleanup.assert_not_called()
    app.navigation_manager_process.start.assert_not_called()
    app._wait_for_navigation_manager.assert_not_called()
    app.refresh_navigation_status.assert_called_once_with()
    status = app.set_status.call_args.args[0]
    assert '导航管理已在运行' in status


def test_start_navigation_manager_passes_unique_node_name_to_launch() -> None:
    """The launch command must include the per-session unique node_name."""
    app = _stub_app(node_registered=False)
    with patch('robot_touch_panel.main.kill_stale_navigation_managers', return_value=(True, 'ok')):
        TouchPanelApp._start_navigation_manager_with_executor(app, 'mock')
    # TouchPanelApp calls self._workspace_command(...) which we stubbed to
    # return 'echo stub'; verify the prefix that wraps the launch is correct.
    app._workspace_command.assert_called_once()
    full_cmd = app._workspace_command.call_args.args[0]
    assert 'node_name:=museum_navigation_manager_4242' in full_cmd
    app._wait_for_navigation_manager.assert_called_once()


def test_stop_navigation_manager_runs_global_cleanup() -> None:
    """Stop MUST pkill ALL museum_navigation_manager* processes (other sessions)."""
    app = _stub_app(node_registered=False)
    # Have stop() return False so the post-stop readiness probe is reached.
    app.navigation_manager_process.stop.return_value = False
    with patch(
        'robot_touch_panel.main.kill_stale_navigation_managers',
        return_value=(True, 'ok'),
    ) as cleanup:
        TouchPanelApp.stop_navigation_manager(app)
    cleanup.assert_called_once_with()
    app._navigation_manager_available.assert_called()


def test_ensure_navigation_manager_running_uses_topic_endpoint_probe() -> None:
    app = _stub_app(node_registered=True)
    TouchPanelApp._ensure_navigation_manager_running(app)
    app._navigation_manager_available.assert_called_once_with()
