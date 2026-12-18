from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from frame_builder import build_frame_from_leg_deltas
from leg_model import LegModel


@dataclass
class GaitParams:
    cycle_s: float = 2.0
    stride: float = 26.0
    lift: float = 14.0
    stance_ratio: float = 0.62


class TrotGaitEngine:
    def __init__(self, leg_model: LegModel, *, sync_signs: list[int] | None = None) -> None:
        self.leg_model = leg_model
        self.sync_signs = list(sync_signs) if sync_signs is not None else None
        self.params = GaitParams()
        self.base_flp = np.asarray(self.leg_model.neutral_flp(), dtype=np.float64)
        self.last_cmds: dict[str, tuple[float, float]] = {
            "FL": (0.0, 0.0),
            "FR": (0.0, 0.0),
            "BL": (0.0, 0.0),
            "BR": (0.0, 0.0),
        }
        self.last_frame = build_frame_from_leg_deltas(self.last_cmds, sync_signs=self.sync_signs)

    def set_params(self, params: GaitParams) -> None:
        self.params = params

    def _leg_phase(self, cycle_phase: float, leg_name: str) -> float:
        offset = 0.0 if leg_name in {"FR", "BL"} else 0.5
        return float((float(cycle_phase) + offset) % 1.0)

    def _foot_target_for_phase(self, phase: float) -> np.ndarray:
        stance_ratio = float(np.clip(float(self.params.stance_ratio), 0.1, 0.9))
        stride = float(self.params.stride)
        lift = float(max(0.0, self.params.lift))

        if phase < stance_ratio:
            a = phase / stance_ratio
            x = (+0.5 * stride) - (stride * a)
            y = 0.0
        else:
            a = (phase - stance_ratio) / max(1e-6, 1.0 - stance_ratio)
            x = (-0.5 * stride) + (stride * a)
            y = lift * math.sin(math.pi * a)
        return self.base_flp + np.array([x, y], dtype=np.float64)

    def sample(self, elapsed_s: float) -> tuple[list[int], dict[str, tuple[float, float]]]:
        cycle_s = float(max(0.25, self.params.cycle_s))
        cycle_phase = float((float(elapsed_s) % cycle_s) / cycle_s)

        cmds: dict[str, tuple[float, float]] = {}
        for leg_name in ("FL", "FR", "BL", "BR"):
            phase = self._leg_phase(cycle_phase, leg_name)
            target_xy = self._foot_target_for_phase(phase)
            prefer_upper, prefer_lower = self.last_cmds.get(leg_name, (0.0, 0.0))
            sol = self.leg_model.solve_target(
                target_xy,
                prefer_upper=float(prefer_upper),
                prefer_lower=float(prefer_lower),
                accurate=False,
            )
            if sol is None:
                cmds[leg_name] = (float(prefer_upper), float(prefer_lower))
                continue
            u_cmd, l_cmd, _ = sol
            cmds[leg_name] = (float(u_cmd), float(l_cmd))

        self.last_cmds = dict(cmds)
        self.last_frame = build_frame_from_leg_deltas(cmds, sync_signs=self.sync_signs)
        return list(self.last_frame), dict(cmds)
