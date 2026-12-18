from __future__ import annotations

from robot_config import LEG_TO_INDICES, STANDING_POSITION, sync_signs_relative_to_fr


def _clip_servo(v: float) -> int:
    iv = int(round(float(v)))
    return 0 if iv < 0 else 180 if iv > 180 else iv


def build_single_leg_frame(
    upper_delta_deg: float,
    lower_delta_deg: float,
    *,
    leg: str = "FR",
) -> list[int]:
    base = list(STANDING_POSITION)
    ui, li = LEG_TO_INDICES.get(str(leg).upper(), LEG_TO_INDICES["FR"])
    base[ui] = _clip_servo(float(STANDING_POSITION[ui]) + float(upper_delta_deg))
    base[li] = _clip_servo(float(STANDING_POSITION[li]) + float(lower_delta_deg))
    return base


def build_feet_sync_frame(
    upper_delta_deg: float,
    lower_delta_deg: float,
    *,
    sync_signs: list[int] | None = None,
) -> list[int]:
    signs = list(sync_signs if sync_signs is not None else sync_signs_relative_to_fr())
    base = list(STANDING_POSITION)
    for i in range(8):
        delta = float(upper_delta_deg) if i % 2 == 0 else float(lower_delta_deg)
        base[i] = _clip_servo(float(STANDING_POSITION[i]) + float(signs[i]) * delta)
    return base


def build_basic_frame(
    upper_delta_deg: float,
    lower_delta_deg: float,
    *,
    feet_sync: bool,
    leg: str = "FR",
    sync_signs: list[int] | None = None,
) -> list[int]:
    if feet_sync:
        return build_feet_sync_frame(
            upper_delta_deg,
            lower_delta_deg,
            sync_signs=sync_signs,
        )
    return build_single_leg_frame(
        upper_delta_deg,
        lower_delta_deg,
        leg=leg,
    )


def build_frame_from_leg_deltas(
    per_leg_deltas: dict[str, tuple[float, float]],
    *,
    sync_signs: list[int] | None = None,
) -> list[int]:
    signs = list(sync_signs if sync_signs is not None else sync_signs_relative_to_fr())
    base = list(STANDING_POSITION)
    for leg_name, (upper_delta_deg, lower_delta_deg) in per_leg_deltas.items():
        ui, li = LEG_TO_INDICES.get(str(leg_name).upper(), LEG_TO_INDICES["FR"])
        base[ui] = _clip_servo(float(STANDING_POSITION[ui]) + float(signs[ui]) * float(upper_delta_deg))
        base[li] = _clip_servo(float(STANDING_POSITION[li]) + float(signs[li]) * float(lower_delta_deg))
    return base
