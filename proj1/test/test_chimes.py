"""Tests for proj1.chimes (no ROS needed)."""

from proj1.chimes import CHIME_FOR_EVENT
from proj1.chimes import chime_for_event
from proj1.chimes import CHIMES
from proj1.chimes import split_seconds
from proj1.tour_follower import TourEvent


def test_every_event_chime_exists():
    """Each event points at a chime that is defined."""
    for names in CHIME_FOR_EVENT.values():
        for name in names:
            assert name in CHIMES


def test_chimes_are_playable_and_short():
    """Audible pitches, sensible note lengths, and no chime over 2 s."""
    for name, notes in CHIMES.items():
        assert notes, name
        for note in notes:
            assert 200 <= note.frequency <= 2000, name
            assert 0.05 <= note.duration <= 1.0, name
        assert sum(n.duration for n in notes) <= 2.0, name


def test_chosen_events():
    """Kiara's choice: uh oh, follow me, continue, tour done; others silent."""
    assert chime_for_event(TourEvent.BLOCKED) == CHIMES['uh_oh']
    assert chime_for_event(TourEvent.WAITING_FOR_GROUP) == (
        CHIMES['uh_oh'] + CHIMES['follow_me'])
    assert chime_for_event(TourEvent.GROUP_CAUGHT_UP) == CHIMES['continue']
    assert chime_for_event(TourEvent.GROUP_LOST) == CHIMES['uh_oh']
    assert chime_for_event(TourEvent.TOUR_DONE) == CHIMES['tour_done']
    assert chime_for_event(TourEvent.ARRIVED_AT_STOP) is None
    assert chime_for_event(TourEvent.DETOUR) is None


def test_event_sounds_stay_short():
    """Even two chimes in a row stay under 2 s."""
    for event in CHIME_FOR_EVENT:
        assert sum(n.duration for n in chime_for_event(event)) <= 2.0


def test_split_seconds():
    """0.2 s is 0 s plus 200 000 000 ns; whole seconds carry over."""
    assert split_seconds(0.2) == (0, 200_000_000)
    assert split_seconds(1.5) == (1, 500_000_000)
    assert split_seconds(0.9999999999) == (1, 0)
