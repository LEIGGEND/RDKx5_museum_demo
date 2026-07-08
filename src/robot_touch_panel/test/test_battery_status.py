from unittest.mock import MagicMock, patch

from robot_touch_panel.main import (
    TouchPanelApp,
    classify_battery_voltage,
    parse_battery_voltage_echo,
)


def test_classify_battery_voltage_uses_handbook_thresholds() -> None:
    normal = classify_battery_voltage(11.58)
    low = classify_battery_voltage(11.00)
    very_low = classify_battery_voltage(10.70)
    critical = classify_battery_voltage(10.40)
    overvoltage = classify_battery_voltage(12.80)

    assert normal['level'] == 'normal'
    assert normal['percentage_range'] == '40~100%'
    assert low['level'] == 'low'
    assert low['percentage_range'] == '20~40%'
    assert very_low['level'] == 'very_low'
    assert very_low['percentage_range'] == '10~20%'
    assert critical['level'] == 'critical'
    assert critical['percentage_range'] == '0~10%'
    assert overvoltage['level'] == 'overvoltage'
    assert overvoltage['percentage_range'] == '异常'


def test_classify_battery_voltage_applies_hysteresis_on_recovery() -> None:
    assert classify_battery_voltage(11.21, 'low')['level'] == 'low'
    assert classify_battery_voltage(11.30, 'low')['level'] == 'normal'
    assert classify_battery_voltage(10.88, 'very_low')['level'] == 'very_low'
    assert classify_battery_voltage(10.95, 'very_low')['level'] == 'low'


def test_parse_battery_voltage_echo_extracts_float32_value() -> None:
    assert parse_battery_voltage_echo('data: 11.760000228881836\n---\n') == 11.760000228881836
    assert parse_battery_voltage_echo('no battery here') is None


def test_show_home_omits_battery_card_and_keeps_three_column_grid() -> None:
    app = MagicMock()
    frame = MagicMock()
    app._section.return_value = frame

    TouchPanelApp.show_home(app)

    app._clear_content.assert_called_once_with('首页')
    app._section.assert_called_once_with('选择工作模式', '触摸左侧或下方卡片进入对应功能。底部急停始终可用。')
    app._grid_buttons.assert_called_once()
    args, kwargs = app._grid_buttons.call_args
    cards = args[1]
    labels = [label for label, _command, _color in cards]
    assert args[0] is frame
    assert kwargs == {'columns': 3}
    assert len(cards) == 12
    assert '电池趋势' not in labels


def test_build_nav_omits_battery_history_entry() -> None:
    app = MagicMock()
    app.nav.winfo_children.return_value = []
    created_labels: list[str] = []

    def make_button(_parent, text, _command, **_kwargs):
        created_labels.append(text)
        button = MagicMock()
        button.pack = MagicMock()
        return button

    app._button.side_effect = make_button

    with patch('robot_touch_panel.main.tk.Label') as label_cls:
        label_widget = MagicMock()
        label_widget.pack = MagicMock()
        label_cls.return_value = label_widget
        TouchPanelApp._build_nav(app)

    assert created_labels == [
        '首页',
        '讲解模式',
        '导航模式',
        '调试状态',
        '展品标注',
        '建图与键盘',
        '灯光模式',
        '声音模块',
        '清馆模式',
        '语音识别',
        '打开语音',
        '网络摄像',
        '底盘调试',
    ]
