"""TTS announcement helpers.

This module intentionally avoids importing the `matcha_tts` package so that
`closing_mode` can run even when the TTS node is offline. The default
publisher emits a `std_msgs/msg/String` on the configured topic and the
touch panel or `museum_guide` can pipe it into `matcha_tts` if available.
"""
import time
from typing import Callable, Optional


def announce(
    text: str,
    publish: Callable[[str], None],
    repeat: int = 1,
    interval_sec: float = 0.4,
) -> None:
    """Publish a closing announcement `repeat` times via `publish(text)`."""
    for index in range(max(1, repeat)):
        publish(text)
        if index + 1 < repeat:
            time.sleep(interval_sec)
