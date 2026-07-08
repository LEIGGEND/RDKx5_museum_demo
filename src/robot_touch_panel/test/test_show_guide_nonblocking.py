"""Regression tests for non-blocking behavior of the guide page."""

from unittest.mock import MagicMock, patch

from robot_touch_panel.main import TouchPanelApp


def _make_app_stub():
    """Build a stub object with only the surface show_guide() needs."""
    app = MagicMock()
    app.refresh_navigation_status = MagicMock(name='refresh_navigation_status')
    app.root = MagicMock(name='root')
    app.guide_exhibit_choices = []
    app.guide_exhibit_shortcuts = [
        {'slot': '1', 'label': '1 · 越王勾践剑', 'exhibit_id': 'exhibit_001', 'name': '越王勾践剑'},
        {'slot': '2', 'label': '2 · 三星堆金面铜人像', 'exhibit_id': 'exhibit_002', 'name': '三星堆金面铜人像'},
        {'slot': '3', 'label': '3 · 后母戊鼎', 'exhibit_id': 'exhibit_003', 'name': '后母戊鼎'},
    ]
    app.guide_device_state_text = MagicMock(name='guide_device_state_text')
    app.navigation_target_text = MagicMock(name='navigation_target_text')
    app.refresh_guide_device_state = MagicMock(name='refresh_guide_device_state')
    bridge = MagicMock(name='navigation_status_bridge')
    bridge.last_error = ''
    app.navigation_status_bridge = bridge
    return app


def test_show_guide_schedules_navigation_refresh_instead_of_blocking() -> None:
    """Entering the guide page must not block the Tk main thread on a ros call."""
    app = _make_app_stub()

    TouchPanelApp.show_guide(app)

    app.refresh_navigation_status.assert_not_called()
    app.root.after.assert_called_once()
    assert app.root.after.call_args.args[1] is app.refresh_guide_device_state


def test_show_navigation_mode_schedules_navigation_refresh() -> None:
    app = _make_app_stub()

    with patch('robot_touch_panel.main.ttk.Combobox') as combobox_cls:
        combo = MagicMock()
        combobox_cls.return_value = combo
        TouchPanelApp.show_navigation_mode(app)

    app.refresh_navigation_status.assert_not_called()
    app.root.after.assert_called_once()
    scheduled_args = app.root.after.call_args.args
    assert scheduled_args[1] is app.refresh_navigation_status
    delay_ms = app.root.after.call_args.args[0]
    assert isinstance(delay_ms, int)
    assert 0 < delay_ms < 1000
    combo.bind.assert_called_once()
    assert combobox_cls.call_args.kwargs['style'] == 'Panel.TCombobox'


def test_refresh_navigation_status_updates_immediately_from_fast_bridge_path() -> None:
    app = _make_app_stub()
    app._guide_status_refresh_seq = 0
    app._build_navigation_status_text = MagicMock(return_value='导航状态: 等待状态发布...')
    app._apply_navigation_status_refresh = MagicMock()

    TouchPanelApp.refresh_navigation_status(app)

    assert app.guide_navigation_status.set.call_args.args[0] == '导航状态: 刷新中...'
    app._build_navigation_status_text.assert_called_once_with()
    app._apply_navigation_status_refresh.assert_called_once_with(1, '导航状态: 等待状态发布...')


def test_build_navigation_status_text_reports_waiting_without_raw_shell_error() -> None:
    app = _make_app_stub()
    app._navigation_manager_available = MagicMock(return_value=True)
    app._latest_navigation_status_summary = MagicMock(return_value=None)

    status = TouchPanelApp._build_navigation_status_text(app)

    assert status == '导航状态: 等待状态发布...'


def test_build_navigation_status_text_uses_latest_summary_when_available() -> None:
    app = _make_app_stub()
    app._navigation_manager_available = MagicMock(return_value=True)
    app._latest_navigation_status_summary = MagicMock(return_value='导航状态: IDLE / NONE / 执行器: nav2 / 目标: 无 /')

    status = TouchPanelApp._build_navigation_status_text(app)

    assert status == '导航状态: IDLE / NONE / 执行器: nav2 / 目标: 无 /'


def test_apply_navigation_status_refresh_ignores_stale_result() -> None:
    app = _make_app_stub()
    app._guide_status_refresh_seq = 3

    TouchPanelApp._apply_navigation_status_refresh(app, 2, 'stale')

    app.guide_navigation_status.set.assert_not_called()

    TouchPanelApp._apply_navigation_status_refresh(app, 3, 'fresh')

    app.guide_navigation_status.set.assert_called_once_with('fresh')


# ---------------------------------------------------------------------------
# Bridge self-heal contracts (Oracle review recommendations A / B / C)
# ---------------------------------------------------------------------------


def test_build_navigation_status_text_surfaces_bridge_error_when_cache_empty() -> None:
    """A: when the bridge cache is empty and ``bridge.last_error`` is set, the
    UI text must include the bridge error so the operator can tell "bridge
    dead" from "no publisher yet"."""
    app = _make_app_stub()
    app._navigation_manager_available = MagicMock(return_value=True)
    app._latest_navigation_status_summary = MagicMock(return_value=None)
    app.navigation_status_bridge.last_error = 'rclpy.executors.ExternalShutdownException'

    status = TouchPanelApp._build_navigation_status_text(app)

    assert status.startswith('导航状态: 等待状态发布...')
    assert 'rclpy.executors.ExternalShutdownException' in status
    assert 'bridge:' in status


def test_navigation_status_bridge_restart_recreates_node_and_clears_error() -> None:
    """B: when the spin thread has died and ``last_error`` is set,
    ``restart()`` must re-create the node + executor + spin thread, clear
    ``last_error`` on success, and MUST NOT call ``rclpy.shutdown()``."""
    from robot_touch_panel.main import NavigationStatusBridge

    fake_node = MagicMock(name='fake_node')
    fake_executor = MagicMock(name='fake_executor')
    fake_executor.spin_once = MagicMock(return_value=None)

    with patch('robot_touch_panel.main.rclpy') as rclpy_mock, \
            patch('robot_touch_panel.main.Node', return_value=fake_node), \
            patch(
                'robot_touch_panel.main.SingleThreadedExecutor',
                return_value=fake_executor,
            ), \
            patch('robot_touch_panel.main.RosString', create=True):
        rclpy_mock.ok.return_value = True
        rclpy_mock.shutdown = MagicMock()

        bridge = NavigationStatusBridge(
            node_name='test_bridge',
            topic_name='/museum_navigation/status_summary',
        )
        bridge._running = False
        bridge.last_error = 'spin died'
        bridge._node = None
        bridge._executor = None
        bridge._thread = None
        bridge._owns_rclpy = False

        ok = bridge.restart()

        assert ok is True
        assert bridge.last_error == ''
        assert bridge._running is True
        assert bridge._node is fake_node
        assert bridge._executor is fake_executor
        assert bridge._thread is not None
        assert bridge._thread.is_alive() is True
        rclpy_mock.shutdown.assert_not_called()
        rclpy_mock.init.assert_not_called()

        bridge.shutdown()
        if bridge._thread is not None:
            bridge._thread.join(timeout=1.0)
            assert not bridge._thread.is_alive()


def test_latest_navigation_status_summary_skips_shell_when_manager_unavailable() -> None:
    """C: when the bridge has no fresh summary AND the navigation manager is
    not confirmed available, the method must return ``None`` immediately
    without spawning a ``bash -lc ros2 topic echo ...`` subprocess."""
    app = _make_app_stub()
    app.navigation_status_bridge.latest_summary.return_value = None
    app._navigation_manager_available = MagicMock(return_value=False)
    app._ros_topic_once = MagicMock(
        side_effect=AssertionError('must not shell out when manager is unavailable'),
    )

    summary = TouchPanelApp._latest_navigation_status_summary(app)

    assert summary is None
    app._ros_topic_once.assert_not_called()


def test_navigate_to_guide_exhibit_selects_then_dispatches() -> None:
    app = _make_app_stub()
    app.select_guide_exhibit = MagicMock()
    app._send_guide_navigation_request = MagicMock(return_value=True)
    app._guide_exhibit_name_for_id = MagicMock(return_value='后母戊鼎')

    TouchPanelApp.navigate_to_guide_exhibit(app, 'exhibit_003')

    app.select_guide_exhibit.assert_called_once_with('exhibit_003', '后母戊鼎')
    app._send_guide_navigation_request.assert_called_once_with('exhibit_003', selected_name='后母戊鼎')


def test_on_navigation_target_selected_only_updates_selection() -> None:
    app = _make_app_stub()
    app.navigation_target_text.get.return_value = '2 · 三星堆金面铜人像'
    app.select_guide_exhibit = MagicMock()

    result = TouchPanelApp.on_navigation_target_selected(app)

    assert result is True
    app.select_guide_exhibit.assert_called_once_with('exhibit_002', '三星堆金面铜人像')
    app.navigation_target_text.set.assert_not_called()


def test_prepare_nav2_navigation_panel_starts_stack_then_manager() -> None:
    app = _make_app_stub()
    app.start_navigation_stack = MagicMock()
    app.start_navigation_manager_nav2 = MagicMock()
    app._navigation_manager_available = MagicMock(return_value=True)

    TouchPanelApp.prepare_nav2_navigation_panel(app)

    app.start_navigation_stack.assert_called_once_with()
    app.start_navigation_manager_nav2.assert_called_once_with()
    app.refresh_navigation_status.assert_called_once_with()


def test_stop_navigation_environment_stops_manager_and_stack_and_resets_selection() -> None:
    app = _make_app_stub()
    app.stop_navigation_manager = MagicMock()
    app.stop_navigation_stack = MagicMock()

    TouchPanelApp.stop_navigation_environment(app)

    app.stop_navigation_manager.assert_called_once_with()
    app.stop_navigation_stack.assert_called_once_with()
    app.guide_selected_exhibit_id.set.assert_called_once_with('')
    app.guide_selected_exhibit_name.set.assert_called_once_with('未选择展品')
    app.navigation_target_text.set.assert_called_with('选择展品 1 / 2 / 3')
    app.refresh_navigation_status.assert_called_once_with()


def test_start_navigation_stack_uses_avoidance_off_command() -> None:
    app = _make_app_stub()
    app.navigation_manager_process = MagicMock()
    app.navigation_manager_process.run_command.return_value = 0
    app._workspace_command = MagicMock(side_effect=lambda command: command)
    app.guide_avoidance_mode = MagicMock()

    TouchPanelApp._start_navigation_stack(app, enable_collision_monitor=False)

    app._workspace_command.assert_called_once_with(
        'ENABLE_COLLISION_MONITOR=0 ./scripts/start_originbot_navigation.sh'
    )
    app.navigation_manager_process.run_command.assert_called_once()
    app.guide_avoidance_mode.set.assert_called_once_with('避障模式: 默认关闭')


def test_start_navigation_stack_with_avoidance_uses_enable_command() -> None:
    app = _make_app_stub()
    app.navigation_manager_process = MagicMock()
    app.navigation_manager_process.run_command.return_value = 0
    app._workspace_command = MagicMock(side_effect=lambda command: command)
    app.guide_avoidance_mode = MagicMock()

    TouchPanelApp._start_navigation_stack(app, enable_collision_monitor=True)

    app._workspace_command.assert_called_once_with(
        'ENABLE_COLLISION_MONITOR=1 ./scripts/start_originbot_navigation.sh'
    )
    app.navigation_manager_process.run_command.assert_called_once()
    app.guide_avoidance_mode.set.assert_called_once_with('避障模式: 已启用')


def test_prepare_mock_navigation_panel_refreshes_when_manager_ready() -> None:
    app = _make_app_stub()
    app.start_navigation_manager_mock = MagicMock()
    app._navigation_manager_available = MagicMock(return_value=True)

    TouchPanelApp.prepare_mock_navigation_panel(app)

    app.start_navigation_manager_mock.assert_called_once_with()
    app.refresh_navigation_status.assert_called_once_with()


def test_toggle_refresh_updates_pauses_and_resumes_periodic_refreshes() -> None:
    app = _make_app_stub()
    app._refresh_paused = False
    app.refresh_toggle_text = MagicMock()
    app._schedule_debug_refresh = MagicMock()
    app._schedule_sound_refresh = MagicMock()

    TouchPanelApp.toggle_refresh_updates(app)

    assert app._refresh_paused is True
    app.refresh_toggle_text.set.assert_called_with('恢复刷新')

    app.refresh_toggle_text.set.reset_mock()
    TouchPanelApp.toggle_refresh_updates(app)

    assert app._refresh_paused is False
    app.refresh_toggle_text.set.assert_called_with('暂停刷新')
    app._schedule_debug_refresh.assert_called_once_with(initial=True)
    app._schedule_sound_refresh.assert_called_once_with(initial=True)


def test_format_device_state_text_reports_arrived_speaking_available() -> None:
    app = _make_app_stub()

    text = TouchPanelApp._format_device_state_text(
        app,
        {
            'state': 'ARRIVED',
            'current_exhibit_name': '后母戊鼎',
            'can_start_speaking': True,
            'pending_guide_confirmation': 'exhibit_003',
            'guide_status_text': '已到达后母戊鼎，可开始讲解',
        },
    )

    assert 'ARRIVED' in text
    assert '后母戊鼎' in text
    assert '可开始' in text
    assert 'exhibit_003' in text


def test_start_current_exhibit_speaking_rejects_before_arrival() -> None:
    app = _make_app_stub()
    app._latest_device_state_payload = MagicMock(return_value={'state': 'MOVING', 'can_start_speaking': False})
    app.set_status = MagicMock()

    ok = TouchPanelApp.start_current_exhibit_speaking(app)

    assert ok is False
    app.set_status.assert_called_once()
    assert '当前状态不能开始讲解' in app.set_status.call_args.args[0]


def test_start_current_exhibit_speaking_publishes_shared_command() -> None:
    app = _make_app_stub()
    app._latest_device_state_payload = MagicMock(return_value={'state': 'ARRIVED', 'can_start_speaking': True})
    app._workspace_command = MagicMock(side_effect=lambda command: f'wrapped {command}')
    app.set_status = MagicMock()

    with patch('robot_touch_panel.main.subprocess.run') as run_mock:
        run_mock.return_value.returncode = 0
        run_mock.return_value.stderr = ''
        run_mock.return_value.stdout = ''
        ok = TouchPanelApp.start_current_exhibit_speaking(app)

    assert ok is True
    app._workspace_command.assert_called_once()
    command = app._workspace_command.call_args.args[0]
    assert '/museum_guide/start_speaking' in command
    assert "{data: 'current_exhibit'}" in command
    app.set_status.assert_called_with('已发送开始讲解命令: current_exhibit')
