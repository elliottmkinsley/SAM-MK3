from __future__ import annotations


# Robot standing pose reference (8 channels).
# We will always write all 8 values, but only update the upper/lower channels below.
STANDING_POSITION: list[int] = [145, 25, 35, 155, 145, 25, 35, 155]

# Only change the 3rd/4th values (indices 2 and 3: the "35" and "155").
# All other channels remain fixed at STANDING_POSITION while recording.
UPPER_CHANNEL_INDICES: tuple[int, ...] = (2,)
LOWER_CHANNEL_INDICES: tuple[int, ...] = (3,)

# Motor direction hints from the Self Balance code.
# These are used only for synchronized recording/export.
PITCH_SIGN: tuple[int, ...] = (
    +1,
    +1,
    +1,
    +1,
    -1,
    -1,
    -1,
    -1,
)
ROLL_SIGN: tuple[int, ...] = (
    +1,
    +1,
    -1,
    -1,
    +1,
    +1,
    -1,
    -1,
)

LEG_TO_INDICES: dict[str, tuple[int, int]] = {
    "FL": (0, 1),
    "FR": (2, 3),
    "BL": (4, 5),
    "BR": (6, 7),
}


def sync_signs_relative_to_fr() -> list[int]:
    """
    Derive per-servo synchronized direction signs using the FR upper motor as reference.
    """
    pr = int(PITCH_SIGN[2])
    rr = int(ROLL_SIGN[2])
    out: list[int] = []
    for i in range(8):
        s = int(PITCH_SIGN[i]) * pr * int(ROLL_SIGN[i]) * rr
        if i >= 4:
            s = -s
        out.append(+1 if s >= 0 else -1)
    return out
