from museum_guide.voice_intents import (
    DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE,
    contains_pattern,
    match_navigation_request,
    resolve_destination_candidate_text,
    resolve_navigation_destination,
    split_wake_prefix,
)


def test_split_wake_prefix_with_followup_question():
    woke, remainder = split_wake_prefix('地瓜后母戊鼎在哪里', ['地瓜'])

    assert woke is True
    assert remainder == '后母戊鼎在哪里'


def test_split_wake_prefix_matches_contains_keyword():
    woke, remainder = split_wake_prefix('你好啊瓜带我去后母戊鼎', ['地瓜', '瓜'])

    assert woke is True
    assert remainder == '带我去后母戊鼎'


def test_split_wake_prefix_without_followup_question():
    woke, remainder = split_wake_prefix('你好地瓜', ['你好地瓜'])

    assert woke is True
    assert remainder == ''


def test_split_wake_prefix_prefers_longest_keyword():
    woke, remainder = split_wake_prefix('地瓜地瓜', ['地瓜', '地瓜地瓜'])

    assert woke is True
    assert remainder == ''


def test_split_wake_prefix_prefers_longest_keyword_with_punctuation():
    woke, remainder = split_wake_prefix('地瓜地瓜，', ['地瓜', '地瓜地瓜'])

    assert woke is True
    assert remainder == ''


def test_contains_capability_phrase():
    assert contains_pattern('你能做什么？', ['你能做什么']) is True
    assert contains_pattern('它为什么不生锈？', ['你能做什么']) is False


def test_match_supported_navigation_destination():
    aliases = {
        '后母戊鼎': '后母戊鼎',
        'houmuwuding': '后母戊鼎',
    }

    is_navigation, destination = match_navigation_request(
        '带我去后母戊鼎',
        ['带我去'],
        aliases,
    )

    assert is_navigation is True
    assert destination == '后母戊鼎'


def test_match_unsupported_navigation_destination():
    is_navigation, destination = match_navigation_request(
        '带我去洗手间',
        ['带我去'],
        {'后母戊鼎': '后母戊鼎'},
    )

    assert is_navigation is True
    assert destination is None


def test_non_navigation_phrase_is_not_navigation():
    is_navigation, destination = match_navigation_request(
        '你能做什么',
        ['带我去'],
        {'后母戊鼎': '后母戊鼎'},
    )

    assert is_navigation is False
    assert destination is None


def test_resolve_navigation_destination_by_pinyin_similarity():
    aliases = {
        '后母戊鼎': 'exhibit_003',
        '司母戊鼎': 'exhibit_003',
        '越王勾践剑': 'exhibit_001',
    }

    result = resolve_navigation_destination(
        '带我去私母屋顶',
        ['带我去'],
        aliases,
    )

    assert result.is_navigation is True
    assert result.destination == 'exhibit_003'
    assert result.match_method == 'pinyin'
    assert result.confidence >= 0.72


def test_resolve_navigation_destination_prefers_exact_match():
    aliases = {
        '后母戊鼎': 'exhibit_003',
        '司母戊鼎': 'exhibit_003',
    }

    result = resolve_navigation_destination(
        '带我去司母戊鼎',
        ['带我去'],
        aliases,
    )

    assert result.destination == 'exhibit_003'
    assert result.match_method == 'exact'
    assert result.confidence == 1.0


def test_resolve_navigation_destination_keeps_suffix_in_target_text():
    aliases = {
        '司母戊鼎': 'exhibit_003',
    }

    result = resolve_navigation_destination(
        '你能带我去司母戊鼎吗',
        ['带我去'],
        aliases,
    )

    assert result.is_navigation is True
    assert result.target_text == '司母戊鼎吗'
    assert result.normalized_target == '司母戊鼎吗'
    assert result.destination == 'exhibit_003'
    assert result.best_candidate_alias == '司母戊鼎'


def test_resolve_destination_candidate_text_exposes_best_low_score_candidate():
    aliases = {
        '司母戊鼎': 'exhibit_003',
    }

    result = resolve_destination_candidate_text('私五目的', aliases, is_navigation=True)

    assert result.is_navigation is True
    assert result.destination is None
    assert result.target_text == '私五目的'
    assert result.best_candidate_alias == '司母戊鼎'
    assert result.best_candidate_destination == 'exhibit_003'
    assert 0.0 < result.best_candidate_score < DEFAULT_MINIMUM_NAVIGATION_CANDIDATE_SCORE


def test_resolve_destination_candidate_text_accepts_live_alias_for_simuwuding_noise():
    aliases = {
        '司母戊鼎': 'exhibit_003',
        '私母墓顶': 'exhibit_003',
    }

    result = resolve_destination_candidate_text(
        '私母墓顶',
        aliases,
        is_navigation=True,
        minimum_candidate_score=0.50,
    )

    assert result.is_navigation is True
    assert result.destination == 'exhibit_003'
    assert result.matched_alias == '私母墓顶'
    assert result.confidence == 1.0


def test_resolve_destination_candidate_text_accepts_home_roof_alias():
    aliases = {
        '后母戊鼎': 'exhibit_003',
        'home屋顶': 'exhibit_003',
    }

    result = resolve_destination_candidate_text(
        'home 屋顶',
        aliases,
        is_navigation=True,
        minimum_candidate_score=0.50,
    )

    assert result.destination == 'exhibit_003'
    assert result.matched_alias == 'home屋顶'


def test_resolve_destination_candidate_text_accepts_configured_lower_candidate_floor():
    aliases = {
        '司母戊鼎': 'exhibit_003',
    }

    result = resolve_destination_candidate_text(
        '私母墓顶',
        aliases,
        is_navigation=True,
        minimum_candidate_score=0.65,
    )

    assert result.is_navigation is True
    assert result.destination == 'exhibit_003'
    assert result.matched_alias == '司母戊鼎'
    assert result.acceptance_threshold == 0.65


def test_resolve_destination_candidate_text_rejects_unrelated_phrase():
    aliases = {
        '后母戊鼎': 'exhibit_003',
        '司母戊鼎': 'exhibit_003',
    }

    result = resolve_destination_candidate_text('洗手间', aliases, is_navigation=True)

    assert result.is_navigation is True
    assert result.destination is None
