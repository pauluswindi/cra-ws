"""Serializable human observations for controlled Planning experiments."""

from dataclasses import dataclass


@dataclass(frozen=True)
class HumanCapsule:
    body_id: int
    segment_id: int
    start: tuple
    end: tuple
    radius: float


@dataclass(frozen=True)
class HumanSnapshot:
    status: str
    reason: str
    capsules: tuple
    expires_at: float | None = None

    @property
    def human_count(self):
        return len({capsule.body_id for capsule in self.capsules})

