from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Tuple

import yaml
from ament_index_python.packages import get_package_share_directory


@dataclass(frozen=True)
class PreRecordedResponse:
    response_id: str
    speech_kind: str
    source_text: str
    fallback_text: str
    audio_relpath: str
    audio_path: Path
    duration_ms: int
    exhibit_id: str | None = None
    faq_intent: str | None = None
    patterns: Tuple[str, ...] = ()


class PreRecordedCatalog:
    def __init__(self, responses: Iterable[PreRecordedResponse]):
        self.responses = tuple(responses)
        self.by_id = {response.response_id: response for response in self.responses}
        self.wake_ack_ids = tuple(
            response.response_id
            for response in self.responses
            if response.speech_kind == 'wake_ack'
        )

    def get(self, response_id: str) -> PreRecordedResponse | None:
        return self.by_id.get(response_id)

    def responses_for_exhibit(self, exhibit_id: str) -> List[PreRecordedResponse]:
        return [
            response
            for response in self.responses
            if response.exhibit_id == exhibit_id
        ]


def _resolve_audio_path(config_path: Path, audio_relpath: str) -> Path:
    if Path(audio_relpath).is_absolute():
        return Path(audio_relpath)
    package_share = Path(get_package_share_directory('museum_guide'))
    candidate = package_share / audio_relpath
    if candidate.exists():
        return candidate
    return config_path.parent.parent / audio_relpath


def validate_catalog_file(path: Path) -> tuple[bool, list[str]]:
    errors: list[str] = []
    try:
        document = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    except OSError as exc:
        return False, [f'failed to read catalog: {exc}']
    except yaml.YAMLError as exc:
        return False, [f'failed to parse catalog yaml: {exc}']

    responses = document.get('responses')
    if not isinstance(responses, list) or not responses:
        return False, ['catalog must contain a non-empty responses list']

    seen_ids: set[str] = set()
    for index, raw in enumerate(responses):
        if not isinstance(raw, dict):
            errors.append(f'responses[{index}] must be a mapping')
            continue
        response_id = str(raw.get('response_id') or '').strip()
        if not response_id:
            errors.append(f'responses[{index}] missing response_id')
        elif response_id in seen_ids:
            errors.append(f'duplicate response_id: {response_id}')
        else:
            seen_ids.add(response_id)
        for key in ('speech_kind', 'source_text', 'fallback_text', 'audio_relpath'):
            if not str(raw.get(key) or '').strip():
                errors.append(f'{response_id or f"responses[{index}]"} missing {key}')
        duration_ms = raw.get('duration_ms')
        if not isinstance(duration_ms, int) or duration_ms <= 0:
            errors.append(f'{response_id or f"responses[{index}]"} has invalid duration_ms')
            continue
        audio_relpath = str(raw.get('audio_relpath') or '').strip()
        if audio_relpath:
            audio_path = _resolve_audio_path(path, audio_relpath)
            if not audio_path.exists():
                errors.append(f'{response_id} missing audio file: {audio_path}')

    return not errors, errors


def load_catalog(path_str: str) -> PreRecordedCatalog:
    config_path = Path(path_str)
    if not config_path.is_absolute():
        package_share = Path(get_package_share_directory('museum_guide'))
        candidate = package_share / path_str
        if candidate.exists():
            config_path = candidate
        else:
            config_path = package_share.parents[3] / 'src' / 'museum_guide' / path_str

    document = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
    raw_responses = document.get('responses') or []
    responses: list[PreRecordedResponse] = []
    for raw in raw_responses:
        response_id = str(raw.get('response_id') or '').strip()
        audio_relpath = str(raw.get('audio_relpath') or '').strip()
        responses.append(
            PreRecordedResponse(
                response_id=response_id,
                speech_kind=str(raw.get('speech_kind') or '').strip(),
                source_text=str(raw.get('source_text') or '').strip(),
                fallback_text=str(raw.get('fallback_text') or '').strip(),
                audio_relpath=audio_relpath,
                audio_path=_resolve_audio_path(config_path, audio_relpath),
                duration_ms=int(raw.get('duration_ms') or 0),
                exhibit_id=(str(raw.get('exhibit_id') or '').strip() or None),
                faq_intent=(str(raw.get('faq_intent') or '').strip() or None),
                patterns=tuple(
                    str(item).strip()
                    for item in (raw.get('patterns') or [])
                    if str(item).strip()
                ),
            )
        )
    return PreRecordedCatalog(responses)
