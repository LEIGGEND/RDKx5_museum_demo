from unittest.mock import MagicMock

from robot_touch_panel.main import TouchPanelApp


def test_apply_debug_status_refresh_formats_core_lines() -> None:
    app = MagicMock()
    app._debug_status_refresh_seq = 1
    app.debug_status_text = MagicMock()
    app.debug_meta_text = MagicMock()
    app.debug_status_bridge = MagicMock(last_error='')
    app._topic_value_text = TouchPanelApp._topic_value_text.__get__(app, TouchPanelApp)
    app._compact_value = TouchPanelApp._compact_value.__get__(app, TouchPanelApp)

    payload = {
        'generated_at': '2026-06-13T12:00:00',
        'publisher_counts': {'/sign': 1, '/asr_text': 1, '/tts_text': 1, '/bat_vol': 1},
        'topics': {
            'navigation_status': {
                'value': {
                    'active_exhibit_id': 'exhibit_001',
                    'active_target_name': '越王勾践剑',
                    'target_x': 1.5,
                    'target_y': -0.5,
                    'target_yaw': 0.3,
                }
            },
            'navigation_status_summary': {'value': '导航状态: MOVING'},
            'sign': {'value': 'EXHIBIT:exhibit_001'},
            'museum_pointing_debug': {'value': {'state': 'RESOLVED', 'candidate_exhibit_id': 'exhibit_003'}},
            'amcl_pose': {'value': {'x': 1.0, 'y': 2.0, 'yaw': 0.1, 'covariance_xy': 0.2, 'covariance_yaw': 0.3}},
            'navigation_debug': {'value': {'dx': 0.5, 'dy': -2.5, 'dyaw': 0.2}},
            'cmd_vel': {'value': {'linear_x': 0.2, 'linear_y': 0.0, 'angular_z': -0.1}},
            'odom': {'value': {'x': 1.1, 'y': 1.9, 'yaw': 0.12, 'linear_x': 0.18, 'linear_y': 0.0, 'angular_z': -0.08}},
        },
    }

    TouchPanelApp._apply_debug_status_refresh(app, 1, payload)

    debug_text = app.debug_status_text.set.call_args.args[0]
    meta_text = app.debug_meta_text.set.call_args.args[0]
    assert '导航: 导航状态: MOVING' in debug_text
    assert '展品触发: EXHIBIT:exhibit_001' in debug_text
    assert '指向调试: RESOLVED' in debug_text
    assert '目标: id=exhibit_001 name=越王勾践剑 x=1.5 y=-0.5 yaw=0.3' in debug_text
    assert '偏差: dx=0.5 dy=-2.5 dyaw=0.2' in debug_text
    assert '里程: x=1.1 y=1.9 yaw=0.12 vx=0.18 vy=0.0 wz=-0.08' in debug_text
    assert '调试快照: 2026-06-13T12:00:00' in meta_text


def test_apply_sound_activity_refresh_reports_latest_asr_and_tts() -> None:
    app = MagicMock()
    app._sound_status_refresh_seq = 4
    app.asr_bridge = MagicMock()
    app.tts_bridge = MagicMock()
    app.asr_bridge.latest_text.return_value = '你好地瓜'
    app.tts_bridge.latest_text.return_value = '我在。'
    app.asr_bridge.latest_age_sec.return_value = 3.0
    app.tts_bridge.latest_age_sec.return_value = 5.0
    app.asr_bridge.publisher_count.return_value = 1
    app.tts_bridge.publisher_count.return_value = 2
    app.sound_activity_text = MagicMock()
    app.sound_asr_text = MagicMock()
    app.sound_tts_text = MagicMock()
    app.sound_publisher_text = MagicMock()
    app._format_age = TouchPanelApp._format_age.__get__(app, TouchPanelApp)
    app._trim_text = TouchPanelApp._trim_text.__get__(app, TouchPanelApp)

    TouchPanelApp._apply_sound_activity_refresh(app, 4)

    activity_text = app.sound_activity_text.set.call_args.args[0]
    assert 'ASR 3秒前: 你好地瓜' in activity_text
    assert 'TTS 5秒前: 我在。' in activity_text
    assert '/asr_text 发布者 1 个' in app.sound_publisher_text.set.call_args.args[0]
