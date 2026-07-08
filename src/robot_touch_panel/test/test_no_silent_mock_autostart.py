"""Regression tests for the no-silent-mock-autostart guarantee.

Background
----------
The guide page used to silently call ``start_navigation_manager_mock()`` from
``_ensure_navigation_manager_running()`` whenever the operator had not yet
started ``museum_navigation_manager``. After that fallback, code paths such
as ``confirm_guide_navigation`` and ``start_exhibit_cruise`` would publish to
``/museum_navigation/go_to_exhibit`` against the mock executor and get a
"successful" navigation result with no real robot motion.

These tests pin the contract:

* ``_ensure_navigation_manager_running()`` MUST only *check*, never start.
* Guide navigation actions MUST short-circuit with a clear status when the
 manager is not running.
* The default navigation mode indicator MUST say "未启动" until the operator
 explicitly starts Mock or Nav2.
"""

from unittest.mock import MagicMock

from robot_touch_panel.main import TouchPanelApp


def _make_app_stub(*, manager_running: bool, node_registered: bool):
 """Build a stub mimicking the bits ``_ensure_navigation_manager_running`` and
 its callers need, without spinning up Tk.
 """
 app = MagicMock()
 nav_proc = MagicMock(name='navigation_manager_process')
 nav_proc.running = manager_running
 nav_proc.log_path = '/tmp/robot_touch_panel_museum_navigation_manager.log'
 app.navigation_manager_process = nav_proc
 app.navigation_manager_node_name = 'museum_navigation_manager_4242'
 app._ros_node_registered = MagicMock(return_value=node_registered)
 app.start_navigation_manager_mock = MagicMock(
  name='start_navigation_manager_mock'
 )
 app._workspace_command = MagicMock(
  name='_workspace_command', return_value='echo should_not_run'
 )
 app._call_trigger_service = MagicMock(
  name='_call_trigger_service', return_value='ok'
 )
 # exhibit selection state
 app.guide_selected_exhibit_id.get.return_value = 'exhibit_42'
 app.guide_selected_exhibit_name.get.return_value = '展品42 (exhibit_42)'
 app.guide_navigation_mode.get.return_value = '导航执行器: 未启动'
 app._navigation_manager_available = MagicMock(return_value=node_registered)
 return app


def test_ensure_navigation_manager_running_returns_false_when_not_started() -> None:
 """The check MUST return False without ever auto-starting the mock."""
 app = _make_app_stub(manager_running=False, node_registered=False)

 result = TouchPanelApp._ensure_navigation_manager_running(app)

 assert result is False
 app.start_navigation_manager_mock.assert_not_called()
 app._navigation_manager_available.assert_called_once_with()


def test_ensure_navigation_manager_running_returns_false_when_process_alive_but_node_missing() -> None:
 """A launched-but-unregistered manager is still 'not ready' for guidance."""
 app = _make_app_stub(manager_running=True, node_registered=False)

 result = TouchPanelApp._ensure_navigation_manager_running(app)

 assert result is False
 app.start_navigation_manager_mock.assert_not_called()
 app._navigation_manager_available.assert_called_once_with()


def test_ensure_navigation_manager_running_returns_true_when_node_registered() -> None:
 """When the manager is up AND registered, the check returns True."""
 app = _make_app_stub(manager_running=True, node_registered=True)

 result = TouchPanelApp._ensure_navigation_manager_running(app)

 assert result is True
 app.start_navigation_manager_mock.assert_not_called()
 app._navigation_manager_available.assert_called_once_with()


def test_confirm_guide_navigation_does_not_publish_when_manager_not_ready() -> None:
 """The old bug: clicking confirm with no manager would auto-start mock and
 publish ``/museum_navigation/go_to_exhibit``. Now it must short-circuit.
 """
 app = _make_app_stub(manager_running=False, node_registered=False)
 app._ensure_navigation_manager_running = MagicMock(return_value=False)

 result = TouchPanelApp._send_guide_navigation_request(app, 'exhibit_42', selected_name='展品42')

 assert result is False
 # Must NOT publish to the navigation topic
 app._workspace_command.assert_not_called()
 app.navigation_manager_process.run_command.assert_not_called()
 app.refresh_navigation_status.assert_not_called()
 # Status must tell the operator what to do
 status_msg = app.set_status.call_args.args[0]
 assert '导航环境未启动' in status_msg
 assert '启动导航环境' in status_msg


def test_confirm_guide_navigation_delegates_to_shared_send_helper() -> None:
 app = _make_app_stub(manager_running=True, node_registered=True)
 app._guide_exhibit_name_for_id = MagicMock(return_value='展品42')
 app._send_guide_navigation_request = MagicMock(return_value=True)

 TouchPanelApp.confirm_guide_navigation(app)

 app._send_guide_navigation_request.assert_called_once_with('exhibit_42', selected_name='展品42')


def test_start_exhibit_cruise_does_not_call_service_when_manager_not_ready() -> None:
 """Auto-starting mock then calling /museum_navigation/start_cruise used to
 silently succeed with no real cruise. Now it must refuse.
 """
 app = _make_app_stub(manager_running=False, node_registered=False)
 app._ensure_navigation_manager_running = MagicMock(return_value=False)

 TouchPanelApp.start_exhibit_cruise(app)

 app._call_trigger_service.assert_not_called()
 app.refresh_navigation_status.assert_not_called()
 status_msg = app.set_status.call_args.args[0]
 assert '导航环境未启动' in status_msg
 assert '启动导航环境' in status_msg


def test_default_guide_navigation_mode_indicates_not_started() -> None:
 """The visible label MUST NOT pretend a mode is active before the operator
 explicitly starts Mock or Nav2.
 """
 from robot_touch_panel.main import TouchPanelApp as _Cls
 # Default StringVar value, taken from the constructor source
 src = open(_Cls.__module__.replace('.', '/') + '.py').read() if False else None
 import pathlib
 pkg_root = pathlib.Path('/root/robot_ws/src/robot_touch_panel/robot_touch_panel')
 main_src = (pkg_root / 'main.py').read_text()
 assert "value='导航执行器: 未启动'" in main_src
 assert "value='导航执行器: mock'" not in main_src
