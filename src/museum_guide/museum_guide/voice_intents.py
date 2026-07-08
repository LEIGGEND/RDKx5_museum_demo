import difflib
import re
from dataclasses import dataclass
from typing import Dict, Iterable, Optional, Tuple

DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE = 0.60

from pypinyin import Style, lazy_pinyin


@dataclass(frozen=True)
class NavigationMatchResult:
    is_navigation: bool = False
    destination: Optional[str] = None
    confidence: float = 0.0
    matched_alias: str = ''
    match_method: str = 'none'
    target_text: str = ''
    normalized_target: str = ''
    pinyin_target: str = ''
    best_candidate_alias: str = ''
    best_candidate_destination: Optional[str] = None
    best_candidate_text_score: float = 0.0
    best_candidate_pinyin_score: float = 0.0
    best_candidate_blended_score: float = 0.0
    best_candidate_score: float = 0.0
    acceptance_threshold: float = DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE


def to_pinyin_text(text: str) -> str:
    normalized = normalize_text(text)
    if not normalized:
        return ''
    return ''.join(lazy_pinyin(normalized, style=Style.NORMAL, errors='ignore'))


def similarity_score(left: str, right: str) -> float:
    if not left or not right:
        return 0.0
    return difflib.SequenceMatcher(None, left, right).ratio()


def extract_navigation_target_text(text: str, request_patterns: Iterable[str]) -> str:
    stripped = text.strip().strip('，。,.!?！？ ')
    normalized = normalize_text(stripped)
    best_remainder = stripped
    best_length = -1
    for pattern in request_patterns:
        normalized_pattern = normalize_text(pattern)
        if not normalized_pattern:
            continue
        match_index = normalized.find(normalized_pattern)
        if match_index < 0:
            continue
        raw_index = stripped.find(pattern)
        if raw_index >= 0:
            remainder = stripped[raw_index + len(pattern):].strip().strip('，。,.!?！？ ')
        else:
            remainder = stripped.replace(pattern, '', 1).strip().strip('，。,.!?！？ ')
        if len(normalized_pattern) > best_length:
            best_remainder = remainder
            best_length = len(normalized_pattern)
    return best_remainder


def resolve_navigation_destination(
    text: str,
    request_patterns: Iterable[str],
    destination_aliases: Dict[str, str],
    *,
    minimum_candidate_score: float = DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE,
) -> NavigationMatchResult:
    if not contains_pattern(text, request_patterns):
        return NavigationMatchResult(is_navigation=False, destination=None)

    target_text = extract_navigation_target_text(text, request_patterns)
    return resolve_destination_candidate_text(
        target_text,
        destination_aliases,
        is_navigation=True,
        minimum_candidate_score=minimum_candidate_score,
    )


def resolve_destination_candidate_text(
    text: str,
    destination_aliases: Dict[str, str],
    *,
    is_navigation: bool = False,
    minimum_candidate_score: float = DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE,
) -> NavigationMatchResult:
    normalized = normalize_text(text)
    if not normalized:
        return NavigationMatchResult(
            is_navigation=is_navigation,
            destination=None,
            target_text=text,
            normalized_target=normalized,
            pinyin_target='',
            acceptance_threshold=minimum_candidate_score,
        )

    pinyin_target = to_pinyin_text(text)

    for alias, destination in destination_aliases.items():
        if alias and alias == normalized:
            return NavigationMatchResult(
                is_navigation=is_navigation,
                destination=destination,
                confidence=1.0,
                matched_alias=alias,
                match_method='exact',
                target_text=text,
                normalized_target=normalized,
                pinyin_target=pinyin_target,
                best_candidate_alias=alias,
                best_candidate_destination=destination,
                best_candidate_text_score=1.0,
                best_candidate_pinyin_score=1.0,
                best_candidate_blended_score=1.0,
                best_candidate_score=1.0,
                acceptance_threshold=minimum_candidate_score,
            )

    best_destination: Optional[str] = None
    best_alias = ''
    best_text_score = 0.0
    best_pinyin_score = 0.0
    best_blended_score = 0.0
    best_score = 0.0
    best_method = 'none'

    for alias, destination in destination_aliases.items():
        if not alias:
            continue
        alias_score = similarity_score(normalized, alias)
        alias_pinyin = to_pinyin_text(alias)
        pinyin_score = similarity_score(pinyin_target, alias_pinyin) if pinyin_target and alias_pinyin else 0.0
        score = max(alias_score, alias_score * 0.35 + pinyin_score * 0.65)
        method = 'text' if alias_score >= pinyin_score else 'pinyin'
        if score > best_score:
            best_score = score
            best_destination = destination
            best_alias = alias
            best_method = method
            best_text_score = alias_score
            best_pinyin_score = pinyin_score
            best_blended_score = alias_score * 0.35 + pinyin_score * 0.65

    if best_destination is None or best_score < minimum_candidate_score:
        return NavigationMatchResult(
            is_navigation=is_navigation,
            destination=None,
            confidence=0.0,
            matched_alias='',
            match_method='none',
            target_text=text,
            normalized_target=normalized,
            pinyin_target=pinyin_target,
            best_candidate_alias=best_alias,
            best_candidate_destination=best_destination,
            best_candidate_text_score=best_text_score,
            best_candidate_pinyin_score=best_pinyin_score,
            best_candidate_blended_score=best_blended_score,
            best_candidate_score=best_score,
            acceptance_threshold=minimum_candidate_score,
        )

    return NavigationMatchResult(
        is_navigation=is_navigation,
        destination=best_destination,
        confidence=best_score,
        matched_alias=best_alias,
        match_method=best_method,
        target_text=text,
        normalized_target=normalized,
        pinyin_target=pinyin_target,
        best_candidate_alias=best_alias,
        best_candidate_destination=best_destination,
        best_candidate_text_score=best_text_score,
        best_candidate_pinyin_score=best_pinyin_score,
        best_candidate_blended_score=best_blended_score,
        best_candidate_score=best_score,
        acceptance_threshold=minimum_candidate_score,
    )


def normalize_text(text: str) -> str:
    return re.sub(r'\s+', '', text.strip().lower().strip('，。,.!?！？ '))


def contains_pattern(text: str, patterns: Iterable[str]) -> bool:
    normalized = normalize_text(text)
    return any(
        normalize_text(pattern) in normalized
        for pattern in patterns
        if normalize_text(pattern)
    )


def split_wake_prefix(text: str, wake_keywords: Iterable[str]) -> Tuple[bool, str]:
    stripped = text.strip().strip('，。,.!?！？ ')
    normalized = normalize_text(stripped)
    sorted_keywords = sorted(
        wake_keywords,
        key=lambda item: len(normalize_text(item)),
        reverse=True,
    )
    for keyword in sorted_keywords:
        wake = normalize_text(keyword)
        if not wake:
            continue
        match_index = normalized.find(wake)
        if match_index < 0:
            continue
        if normalized == wake:
            return True, ''
        raw_index = stripped.find(keyword)
        if raw_index >= 0:
            remainder = stripped[raw_index + len(keyword):].strip().strip('，。,.!?！？ ')
            return True, remainder
        remainder = stripped.strip().strip('，。,.!?！？ ')
        return True, remainder
    return False, stripped


def match_navigation_request(
    text: str,
    request_patterns: Iterable[str],
    destination_aliases: Dict[str, str],
) -> Tuple[bool, Optional[str]]:
    result = resolve_navigation_destination(text, request_patterns, destination_aliases)
    return result.is_navigation, result.destination
