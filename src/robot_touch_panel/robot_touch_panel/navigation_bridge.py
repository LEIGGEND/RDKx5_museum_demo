import ast
import json
from pathlib import Path

import yaml


def load_guide_exhibit_choices(config_path: str) -> list[tuple[str, str]]:
    document = yaml.safe_load(Path(config_path).read_text(encoding='utf-8')) or {}
    parameters = document.get('museum_guide', {}).get('ros__parameters', {})
    if not isinstance(parameters, dict):
        raise ValueError('museum_guide.yaml missing museum_guide.ros__parameters block')

    exhibit_ids = parameters.get('exhibit_ids', [])
    exhibit_names = parameters.get('exhibit_names', [])
    if not isinstance(exhibit_ids, list) or not exhibit_ids:
        raise ValueError('museum_guide.yaml does not declare exhibit_ids')
    if not isinstance(exhibit_names, list):
        exhibit_names = []

    choices = []
    for index, exhibit_id in enumerate(exhibit_ids):
        text_id = str(exhibit_id).strip()
        if not text_id:
            continue
        if index < len(exhibit_names) and str(exhibit_names[index]).strip():
            name = str(exhibit_names[index]).strip()
        else:
            name = text_id
        choices.append((text_id, name))
    return choices


def build_guide_exhibit_shortcuts(
    choices: list[tuple[str, str]],
    *,
    limit: int = 3,
) -> list[dict[str, str]]:
    shortcuts = []
    for index, (exhibit_id, name) in enumerate(choices[:max(0, int(limit))], start=1):
        shortcuts.append({
            'slot': str(index),
            'label': f'{index} · {name}',
            'exhibit_id': exhibit_id,
            'name': name,
        })
    return shortcuts


def parse_topic_echo_string(output: str) -> str | None:
    for raw_line in output.splitlines():
        line = raw_line.strip()
        if not line.startswith('data:'):
            continue
        payload = line.split(':', 1)[1].strip()
        if not payload:
            return ''
        try:
            return ast.literal_eval(payload)
        except Exception:
            return payload.strip("'\"")
    return None


def parse_navigation_status_echo(output: str) -> dict | None:
    payload = parse_topic_echo_string(output)
    if payload is None:
        return None
    if not payload:
        return {}
    return json.loads(payload)


def summarize_navigation_status(payload: dict | None) -> str:
    if payload is None:
        return '导航状态: 未获取到状态'
    if not payload:
        return '导航状态: 空'
    phase = payload.get('phase', 'UNKNOWN')
    mode = payload.get('mode', 'UNKNOWN')
    executor = payload.get('executor_type', 'unknown')
    name = payload.get('active_target_name') or payload.get('active_exhibit_id') or '无'
    message = payload.get('message') or ''
    return f'导航状态: {phase} / {mode} / 执行器: {executor} / 目标: {name} / {message}'.strip()
