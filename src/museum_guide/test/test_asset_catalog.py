from pathlib import Path

import yaml


CATALOG_PATH = Path('/root/robot_ws/src/museum_guide/config/prerecorded_responses.yaml')


def test_catalog_contains_navigation_triplet_for_each_exhibit() -> None:
    document = yaml.safe_load(CATALOG_PATH.read_text(encoding='utf-8')) or {}
    responses = document.get('responses') or []
    response_ids = {str(item.get('response_id') or '').strip() for item in responses}

    for exhibit_id in ('exhibit_001', 'exhibit_002', 'exhibit_003'):
        assert f'exhibit.{exhibit_id}.navigation_success' in response_ids
        assert f'exhibit.{exhibit_id}.navigation_confirm' in response_ids
        assert f'exhibit.{exhibit_id}.arrival_prompt' in response_ids
