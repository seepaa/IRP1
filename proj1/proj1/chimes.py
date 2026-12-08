"""
Chimes the tour guide plays through the Create 3 speaker.

Pure Python with no ROS imports, so it can be tested with plain pytest. The
tour runner looks up the chime for a tour event and publishes its notes on
``/cmd_audio`` (``irobot_create_msgs/AudioNoteVector``).

Each chime is a short list of notes: a frequency in Hz and a duration in
seconds. To change a tune, edit ``CHIMES`` below. Some note frequencies:
G4 392, C5 523, D5 587, E5 659, F5 698, G5 784, A5 880, C6 1047.
"""

from dataclasses import dataclass

from proj1.tour_follower import TourEvent


@dataclass(frozen=True)
class Note:
    """One beep: pitch (Hz) and how long it plays (s)."""

    frequency: int
    duration: float


CHIMES = {
    # Tour starting, or someone lagged behind and the robot stopped:
    # "quack quack" ("follow me!"). Each
    # quack is a short high note dropping to a lower one ("qua-ack").
    'follow_me': [Note(494, 0.06), Note(370, 0.14),
                  Note(494, 0.06), Note(370, 0.14)],
    # Something is in the way and the robot stopped: a falling "uh oh".
    'uh_oh': [Note(587, 0.15), Note(494, 0.35)],
    # Moving again: a quick happy rise.
    'continue': [Note(659, 0.10), Note(784, 0.10), Note(1047, 0.20)],
    # End of the tour: a short finishing jingle.
    'tour_done': [Note(523, 0.15), Note(659, 0.15), Note(784, 0.15),
                  Note(1047, 0.30), Note(784, 0.15), Note(1047, 0.50)],
}

# Which chimes go with which tour event, played one after another. Events
# not listed stay silent.
CHIME_FOR_EVENT = {
    TourEvent.BLOCKED: ['uh_oh'],
    TourEvent.WAITING_FOR_GROUP: ['uh_oh', 'follow_me'],
    TourEvent.GROUP_CAUGHT_UP: ['continue'],
    TourEvent.GROUP_LOST: ['uh_oh'],
    TourEvent.TOUR_DONE: ['tour_done'],
}


def chime_for_event(event):
    """Return the notes to play for a TourEvent, or None for silence."""
    names = CHIME_FOR_EVENT.get(event)
    if not names:
        return None
    return [note for name in names for note in CHIMES[name]]


def split_seconds(seconds):
    """Split a duration into whole seconds and nanoseconds (for ROS)."""
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return sec, nanosec
