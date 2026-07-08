from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple, Union

import yaml

from museum_pointing_selector.annotation_loader import (
    ExhibitAnnotation,
    ExhibitPose,
    ExhibitRegion,
    load_annotations,
)


GuideConfigPath = Union[str, Path]
SemanticMapPath = Union[str, Path]


def normalize_lookup_text(text: str) -> str:
    return re.sub(r'\s+', '', text.strip().lower().strip('，。,.!?！？ '))


def _split_alias_text(text: str) -> List[str]:
    return [part.strip() for part in re.split(r'[|,]', text) if part.strip()]


def _normalize_aliases(values: Iterable[str]) -> Tuple[str, ...]:
    aliases: Dict[str, str] = {}
    for value in values:
        text = str(value).strip()
        if not text:
            continue
        aliases.setdefault(text, text)
    return tuple(aliases.values())


@dataclass(frozen=True)
class GuideExhibit:
    exhibit_id: str
    name: str
    exhibit_file: str
    aliases: Tuple[str, ...]
    fallback_intro: str


@dataclass(frozen=True)
class ExhibitTarget:
    exhibit_id: str
    name: str
    frame: str
    pose: ExhibitPose
    region: Optional[ExhibitRegion]
    aliases: Tuple[str, ...]
    label: str
    exhibit_file: str
    fallback_intro: str
    description: Optional[str] = None
    metadata: Mapping[str, object] = field(default_factory=dict)


class ExhibitCatalog:
    def __init__(self, ordered_targets: Sequence[ExhibitTarget]):
        self._ordered_targets = tuple(ordered_targets)
        self._by_id: Dict[str, ExhibitTarget] = {
            target.exhibit_id: target for target in self._ordered_targets
        }
        self._normalized_lookup: Dict[str, ExhibitTarget] = {}
        self._normalized_search_terms: List[Tuple[str, ExhibitTarget]] = []

        for target in self._ordered_targets:
            search_terms = list(target.aliases) + [
                target.exhibit_id,
                target.name,
                target.label,
            ]
            for term in search_terms:
                normalized = normalize_lookup_text(term)
                if not normalized:
                    continue
                existing = self._normalized_lookup.get(normalized)
                if existing is not None and existing.exhibit_id != target.exhibit_id:
                    raise ValueError(
                        f"normalized lookup term '{normalized}' is ambiguous between "
                        f"{existing.exhibit_id} and {target.exhibit_id}"
                    )
                self._normalized_lookup[normalized] = target

        for normalized, target in self._normalized_lookup.items():
            self._normalized_search_terms.append((normalized, target))
        self._normalized_search_terms.sort(key=lambda item: len(item[0]), reverse=True)

    @property
    def ordered_targets(self) -> Tuple[ExhibitTarget, ...]:
        return self._ordered_targets

    def ordered_ids(self) -> Tuple[str, ...]:
        return tuple(target.exhibit_id for target in self._ordered_targets)

    def get_by_id(self, exhibit_id: str) -> Optional[ExhibitTarget]:
        return self._by_id.get(exhibit_id)

    def resolve_exact(self, value: str) -> Optional[ExhibitTarget]:
        return self._normalized_lookup.get(normalize_lookup_text(value))

    def resolve_first_in_text(self, text: str) -> Optional[ExhibitTarget]:
        normalized_text = normalize_lookup_text(text)
        if not normalized_text:
            return None
        for alias, target in self._normalized_search_terms:
            if alias in normalized_text:
                return target
        return None


def _list_value_or_default(values: Sequence[str], index: int, default: str) -> str:
    if index < len(values) and values[index].strip():
        return values[index].strip()
    return default


def _string_list(value: object) -> List[str]:
    if isinstance(value, str):
        return [value] if value.strip() else []
    if isinstance(value, Iterable):
        return [str(item).strip() for item in value if str(item).strip()]
    return []


def _load_guide_exhibits(guide_config_path: GuideConfigPath) -> List[GuideExhibit]:
    config_path = Path(guide_config_path)
    document = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
    parameters = (
        document.get('museum_guide', {})
        .get('ros__parameters', {})
    )
    if not isinstance(parameters, dict):
        raise ValueError('museum_guide.yaml missing museum_guide.ros__parameters block')

    exhibit_ids = _string_list(parameters.get('exhibit_ids', []))
    if not exhibit_ids:
        raise ValueError('museum_guide.yaml does not declare exhibit_ids')

    exhibit_names = _string_list(parameters.get('exhibit_names', []))
    exhibit_files = _string_list(parameters.get('exhibit_files', []))
    exhibit_aliases = _string_list(parameters.get('exhibit_aliases', []))
    fallback_intros = _string_list(parameters.get('fallback_intros', []))

    legacy_file = str(parameters.get('exhibit_file', '')).strip()
    default_fallback_intro = str(parameters.get('fallback_intro', '')).strip()

    guides: List[GuideExhibit] = []
    for index, exhibit_id in enumerate(exhibit_ids):
        name = _list_value_or_default(exhibit_names, index, exhibit_id)
        exhibit_file = _list_value_or_default(exhibit_files, index, legacy_file)
        alias_text = _list_value_or_default(exhibit_aliases, index, '')
        aliases = _normalize_aliases(_split_alias_text(alias_text))
        fallback_intro = _list_value_or_default(
            fallback_intros,
            index,
            default_fallback_intro,
        )
        guides.append(
            GuideExhibit(
                exhibit_id=exhibit_id,
                name=name,
                exhibit_file=exhibit_file,
                aliases=aliases,
                fallback_intro=fallback_intro,
            )
        )

    return guides


def load_exhibit_catalog(
    guide_config_path: GuideConfigPath,
    semantic_map_path: SemanticMapPath,
) -> ExhibitCatalog:
    guide_exhibits = _load_guide_exhibits(guide_config_path)
    annotations = load_annotations(semantic_map_path)
    annotations_by_id = {annotation.id: annotation for annotation in annotations}

    ordered_targets: List[ExhibitTarget] = []
    for guide in guide_exhibits:
        annotation = annotations_by_id.get(guide.exhibit_id)
        if annotation is None:
            raise ValueError(
                f'exhibit {guide.exhibit_id} exists in museum_guide.yaml but not semantic_map.yaml'
            )
        if annotation.pose is None:
            raise ValueError(
                f'exhibit {guide.exhibit_id} does not have a pose in semantic_map.yaml'
            )

        alias_union = _normalize_aliases(
            list(guide.aliases)
            + list(annotation.aliases)
            + [guide.exhibit_id, guide.name, annotation.label]
        )

        ordered_targets.append(
            ExhibitTarget(
                exhibit_id=guide.exhibit_id,
                name=guide.name,
                frame=annotation.frame,
                pose=annotation.pose,
                region=annotation.region,
                aliases=alias_union,
                label=annotation.label,
                exhibit_file=guide.exhibit_file,
                fallback_intro=guide.fallback_intro,
                description=annotation.description,
                metadata=dict(annotation.metadata),
            )
        )

    return ExhibitCatalog(ordered_targets)
