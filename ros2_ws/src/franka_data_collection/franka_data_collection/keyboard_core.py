from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Optional


@dataclass
class TeleopConfig:
    linear_speed: float = 0.03
    angular_speed: float = 0.05
    publish_rate: float = 20.0
    key_timeout: float = 0.15
    enable_rotation: bool = False
    gripper_value: float = 0.0


@dataclass
class ActionCommand:
    timestamp_ns: int
    episode_id: int
    step_id: int
    key: str
    dx: float
    dy: float
    dz: float
    droll: float
    dpitch: float
    dyaw: float
    gripper: float
    is_zero_command: bool
    event: str

    def to_dict(self) -> dict:
        return asdict(self)


class KeyToActionMapper:
    """Map terminal key samples into low-speed Cartesian action labels."""

    XYZ_KEYS = {
        "w": (1.0, 0.0, 0.0),
        "s": (-1.0, 0.0, 0.0),
        "a": (0.0, 1.0, 0.0),
        "d": (0.0, -1.0, 0.0),
        "r": (0.0, 0.0, 1.0),
        "f": (0.0, 0.0, -1.0),
    }
    RPY_KEYS = {
        "u": (1.0, 0.0, 0.0),
        "o": (-1.0, 0.0, 0.0),
        "i": (0.0, 1.0, 0.0),
        "k": (0.0, -1.0, 0.0),
        "j": (0.0, 0.0, 1.0),
        "l": (0.0, 0.0, -1.0),
    }

    def __init__(self, config: Optional[TeleopConfig] = None) -> None:
        self.config = config or TeleopConfig()

    def map_key(
        self,
        key: Optional[str],
        *,
        dt: float,
        timestamp_ns: int,
        episode_id: int,
        step_id: int,
    ) -> ActionCommand:
        key = "" if key is None else key
        dt = max(0.0, float(dt))
        dx = dy = dz = 0.0
        droll = dpitch = dyaw = 0.0
        event = "command"

        if key in self.XYZ_KEYS:
            sx, sy, sz = self.XYZ_KEYS[key]
            dx = sx * self.config.linear_speed * dt
            dy = sy * self.config.linear_speed * dt
            dz = sz * self.config.linear_speed * dt
        elif self.config.enable_rotation and key in self.RPY_KEYS:
            sr, sp, syaw = self.RPY_KEYS[key]
            droll = sr * self.config.angular_speed * dt
            dpitch = sp * self.config.angular_speed * dt
            dyaw = syaw * self.config.angular_speed * dt
        elif key == " ":
            event = "stop"
        elif key == "q":
            event = "quit"
        elif key == "":
            event = "release_timeout"
        else:
            event = "stop"

        is_zero = all(abs(v) < 1e-12 for v in (dx, dy, dz, droll, dpitch, dyaw))
        return ActionCommand(
            timestamp_ns=timestamp_ns,
            episode_id=episode_id,
            step_id=step_id,
            key=key,
            dx=dx,
            dy=dy,
            dz=dz,
            droll=droll,
            dpitch=dpitch,
            dyaw=dyaw,
            gripper=self.config.gripper_value,
            is_zero_command=is_zero,
            event=event,
        )

    @staticmethod
    def velocity_tuple(action: ActionCommand, dt: float) -> tuple[float, float, float, float, float, float]:
        if dt <= 0.0:
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        return (
            action.dx / dt,
            action.dy / dt,
            action.dz / dt,
            action.droll / dt,
            action.dpitch / dt,
            action.dyaw / dt,
        )
