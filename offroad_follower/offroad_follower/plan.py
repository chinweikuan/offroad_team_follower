"""What the rule program decides every step (ADR 0018): how far along the path to go,
how fast at most, and how far to its side. The controller (phase 2.c) follows the path
from the robot to target_s, shifted by offset, under the speed limit. A target behind
the robot means backing up along the path; a target at the robot's place and speed 0
mean standing still.

Every rule that changes the plan says why in reasons, in the order the rules ran, so
that a recorded episode answers why the robot stopped.
"""

from dataclasses import dataclass, replace

from offroad_follower.leader_mode import Mode


@dataclass(frozen=True)
class Plan:
    mode: Mode
    target_s: float  # m along the path
    speed: float  # m/s, the most the robot may go
    offset: float = 0.0  # m to the left of the path
    reasons: tuple[str, ...] = ()

    def limit(self, reason: str, target_s: float | None = None,
              speed: float | None = None) -> 'Plan':
        """The plan with the target no farther than target_s and the speed no higher
        than speed; unchanged, and without the reason, if neither tightens it."""
        new_target = self.target_s if target_s is None else min(self.target_s, target_s)
        new_speed = self.speed if speed is None else min(self.speed, max(speed, 0.0))
        if new_target == self.target_s and new_speed == self.speed:
            return self
        return replace(self, target_s=new_target, speed=new_speed,
                       reasons=self.reasons + (reason,))
