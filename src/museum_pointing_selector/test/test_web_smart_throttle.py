import importlib.util
import os
import sys

_SRC_PARENT = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
if _SRC_PARENT not in sys.path:
    sys.path.insert(0, _SRC_PARENT)

_MODULE_PATH = os.path.join(
    _SRC_PARENT,
    'museum_pointing_selector',
    'web_smart_throttle_node.py',
)
_MODULE_SPEC = importlib.util.spec_from_file_location(
    'museum_pointing_selector.web_smart_throttle_node',
    _MODULE_PATH,
)
assert _MODULE_SPEC is not None and _MODULE_SPEC.loader is not None
_MODULE = importlib.util.module_from_spec(_MODULE_SPEC)
sys.modules[_MODULE_SPEC.name] = _MODULE
_MODULE_SPEC.loader.exec_module(_MODULE)
LatestMessageThrottle = _MODULE.LatestMessageThrottle


def test_throttle_publishes_immediately_without_rate_limit():
    throttle = LatestMessageThrottle[str](min_publish_interval_sec=0.0)

    assert throttle.on_message('frame-1', 1.0) == 'frame-1'
    assert throttle.on_message('frame-2', 1.1) == 'frame-2'
    assert throttle.flush(1.2) is None


def test_throttle_coalesces_latest_message_until_interval_elapses():
    throttle = LatestMessageThrottle[str](min_publish_interval_sec=0.5)

    assert throttle.on_message('frame-1', 10.0) == 'frame-1'
    assert throttle.on_message('frame-2', 10.1) is None
    assert throttle.on_message('frame-3', 10.2) is None
    assert throttle.flush(10.4) is None
    assert throttle.flush(10.5) == 'frame-3'
    assert throttle.flush(10.6) is None


def test_throttle_flushes_single_pending_message_once():
    throttle = LatestMessageThrottle[str](min_publish_interval_sec=0.25)

    assert throttle.on_message('frame-1', 5.0) == 'frame-1'
    assert throttle.on_message('frame-2', 5.1) is None
    assert throttle.flush(5.26) == 'frame-2'
    assert throttle.flush(5.5) is None
