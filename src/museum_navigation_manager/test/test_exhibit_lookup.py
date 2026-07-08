from pathlib import Path
from textwrap import dedent

import pytest

from museum_navigation_manager.exhibit_lookup import (
    load_exhibit_catalog,
    normalize_lookup_text,
)


_WORKSPACE = Path('/root/robot_ws')
_GUIDE_CONFIG = _WORKSPACE / 'src' / 'museum_guide' / 'config' / 'museum_guide.yaml'
_SEMANTIC_MAP = _WORKSPACE / 'src' / 'museum_pointing_selector' / 'config' / 'semantic_map.yaml'


def test_normalize_lookup_text_matches_voice_style() -> None:
    assert normalize_lookup_text(' 后母戊鼎， ') == '后母戊鼎'
    assert normalize_lookup_text(' Exhibit_003 ') == 'exhibit_003'


def test_load_catalog_preserves_museum_guide_order() -> None:
    catalog = load_exhibit_catalog(_GUIDE_CONFIG, _SEMANTIC_MAP)

    assert catalog.ordered_ids() == (
        'exhibit_001',
        'exhibit_002',
        'exhibit_003',
    )


def test_load_catalog_merges_guide_and_semantic_aliases() -> None:
    catalog = load_exhibit_catalog(_GUIDE_CONFIG, _SEMANTIC_MAP)
    ding = catalog.get_by_id('exhibit_003')

    assert ding is not None
    assert ding.name == '后母戊鼎'
    assert '司母戊鼎' in ding.aliases
    assert ding.pose.x == -0.29000000000000004
    assert ding.pose.y == 0.6900000000000013


def test_resolve_exact_supports_id_and_name() -> None:
    catalog = load_exhibit_catalog(_GUIDE_CONFIG, _SEMANTIC_MAP)

    assert catalog.resolve_exact('exhibit_002').exhibit_id == 'exhibit_002'
    assert catalog.resolve_exact('三星堆金面铜人像').exhibit_id == 'exhibit_002'
    assert catalog.resolve_exact('后母戊鼎').exhibit_id == 'exhibit_003'


def test_resolve_first_in_text_chooses_destination_from_phrase() -> None:
    catalog = load_exhibit_catalog(_GUIDE_CONFIG, _SEMANTIC_MAP)

    target = catalog.resolve_first_in_text('带我去后母戊鼎')

    assert target is not None
    assert target.exhibit_id == 'exhibit_003'


def test_resolve_first_in_text_returns_none_for_non_match() -> None:
    catalog = load_exhibit_catalog(_GUIDE_CONFIG, _SEMANTIC_MAP)

    assert catalog.resolve_first_in_text('带我去洗手间') is None
    assert catalog.resolve_first_in_text('   ') is None


def test_missing_semantic_pose_raises_clear_error(tmp_path: Path) -> None:
    broken_map = tmp_path / 'semantic_map.yaml'
    broken_map.write_text(
        dedent(
            '''
            schema_version: 1.0.0
            exhibits:
            - id: exhibit_001
              frame: map
              label: test
              region:
                x_min: 0.0
                y_min: 0.0
                x_max: 1.0
                y_max: 1.0
            - id: exhibit_002
              frame: map
              label: test2
              pose:
                x: 1.0
                y: 2.0
            - id: exhibit_003
              frame: map
              label: test3
              pose:
                x: 2.0
                y: 2.0
            '''
        ),
        encoding='utf-8',
    )

    with pytest.raises(ValueError) as excinfo:
        load_exhibit_catalog(_GUIDE_CONFIG, broken_map)

    assert 'does not have a pose' in str(excinfo.value)


def test_ambiguous_normalized_alias_raises_clear_error(tmp_path: Path) -> None:
    guide_config = tmp_path / 'museum_guide.yaml'
    guide_config.write_text(
        dedent(
            '''
            museum_guide:
              ros__parameters:
                exhibit_ids:
                  - exhibit_a
                  - exhibit_b
                exhibit_names:
                  - 展品甲
                  - 展品乙
                exhibit_files:
                  - exhibits/a.md
                  - exhibits/b.md
                exhibit_aliases:
                  - shared_alias
                  - shared_alias
                fallback_intros:
                  - intro A
                  - intro B
            '''
        ),
        encoding='utf-8',
    )

    semantic_map = tmp_path / 'semantic_map.yaml'
    semantic_map.write_text(
        dedent(
            '''
            schema_version: 1.0.0
            exhibits:
            - id: exhibit_a
              frame: map
              label: 展台甲
              pose:
                x: 0.0
                y: 0.0
            - id: exhibit_b
              frame: map
              label: 展台乙
              pose:
                x: 1.0
                y: 1.0
            '''
        ),
        encoding='utf-8',
    )

    with pytest.raises(ValueError) as excinfo:
        load_exhibit_catalog(guide_config, semantic_map)

    assert 'ambiguous' in str(excinfo.value)


def test_missing_guide_exhibit_in_semantic_map_raises_clear_error(tmp_path: Path) -> None:
    broken_map = tmp_path / 'semantic_map.yaml'
    broken_map.write_text(
        dedent(
            '''
            schema_version: 1.0.0
            exhibits:
            - id: exhibit_001
              frame: map
              label: test
              pose:
                x: 0.0
                y: 0.0
            - id: exhibit_002
              frame: map
              label: test2
              pose:
                x: 1.0
                y: 1.0
            '''
        ),
        encoding='utf-8',
    )

    with pytest.raises(ValueError) as excinfo:
        load_exhibit_catalog(_GUIDE_CONFIG, broken_map)

    assert 'exists in museum_guide.yaml but not semantic_map.yaml' in str(excinfo.value)
