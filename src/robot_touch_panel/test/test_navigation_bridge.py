from pathlib import Path

from robot_touch_panel.navigation_bridge import (
    build_guide_exhibit_shortcuts,
    load_guide_exhibit_choices,
    parse_navigation_status_echo,
    parse_topic_echo_string,
    summarize_navigation_status,
)


_WORKSPACE = Path('/root/robot_ws')
_GUIDE_CONFIG = _WORKSPACE / 'src' / 'museum_guide' / 'config' / 'museum_guide.yaml'


def test_load_guide_exhibit_choices_preserves_order() -> None:
    choices = load_guide_exhibit_choices(str(_GUIDE_CONFIG))

    assert choices == [
        ('exhibit_001', '越王勾践剑'),
        ('exhibit_002', '三星堆金面铜人像'),
        ('exhibit_003', '后母戊鼎'),
    ]


def test_build_guide_exhibit_shortcuts_uses_first_three_exhibits() -> None:
    shortcuts = build_guide_exhibit_shortcuts([
        ('exhibit_001', '越王勾践剑'),
        ('exhibit_002', '三星堆金面铜人像'),
        ('exhibit_003', '后母戊鼎'),
        ('exhibit_004', '编钟'),
    ])

    assert shortcuts == [
        {'slot': '1', 'label': '1 · 越王勾践剑', 'exhibit_id': 'exhibit_001', 'name': '越王勾践剑'},
        {'slot': '2', 'label': '2 · 三星堆金面铜人像', 'exhibit_id': 'exhibit_002', 'name': '三星堆金面铜人像'},
        {'slot': '3', 'label': '3 · 后母戊鼎', 'exhibit_id': 'exhibit_003', 'name': '后母戊鼎'},
    ]


def test_parse_topic_echo_string_returns_raw_string_payload() -> None:
    output = "data: 'exhibit_003'\n---\n"

    assert parse_topic_echo_string(output) == 'exhibit_003'


def test_parse_navigation_status_echo_returns_dict() -> None:
    output = 'data: "{\"phase\": \"MOVING\", \"mode\": \"GUIDANCE\", \"active_target_name\": \"后母戊鼎\", \"message\": \"moving to exhibit_003\"}"\n---\n'

    payload = parse_navigation_status_echo(output)

    assert payload['phase'] == 'MOVING'
    assert payload['mode'] == 'GUIDANCE'
    assert payload['active_target_name'] == '后母戊鼎'


def test_summarize_navigation_status_formats_text() -> None:
    text = summarize_navigation_status({
        'phase': 'FAILED',
        'mode': 'GUIDANCE',
        'active_exhibit_id': 'exhibit_003',
        'message': 'unknown exhibit request',
    })

    assert 'FAILED / GUIDANCE / 执行器: unknown / 目标: exhibit_003' in text
    assert 'unknown exhibit request' in text
