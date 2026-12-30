"""The transport interface shared by the Bluetooth link and the simulated robot."""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum


class EventKind(Enum):
    """What a link reports to the driver."""

    CONNECTED = 'connected'
    DISCONNECTED = 'disconnected'
    DOT = 'dot'       # raw notification with accelerometer, buttons, flags
    DASH = 'dash'     # raw notification with gyro, wheels, proximity
    WRITTEN = 'written'     # a command write ended, successfully or not


@dataclass(frozen=True)
class Event:
    """
    One thing that happened on the link. ``stamp`` is time.monotonic().

    ``data`` is the packet, or for DISCONNECTED the reason as text.
    """

    stamp: float
    kind: EventKind
    data: bytes = b''
    took: float = 0.0     # s, how long a write lasted


class Link(ABC):
    """
    Carries packets to and from one robot.

    Commands sent while disconnected are dropped, never queued: replaying an old
    motion command after a reconnect would move the robot unexpectedly.
    """

    connected = False
    detail = ''           # human-readable state for diagnostics
    reconnect = True      # set to False to stay disconnected after the next drop
    sessions = 0          # connections made so far
    last_written = b''    # newest command handed to the robot

    @abstractmethod
    def start(self):
        """Begin connecting. Returns immediately."""

    @abstractmethod
    def close(self):
        """Stop the robot if possible, then disconnect."""

    @abstractmethod
    def poll(self, now):
        """Return the events since the last call, oldest first."""

    @abstractmethod
    def send(self, packet):
        """Queue a command that must not be skipped (lights, sounds)."""

    @abstractmethod
    def set_velocity(self, packet):
        """Replace the pending drive packet. Only the latest one matters."""
