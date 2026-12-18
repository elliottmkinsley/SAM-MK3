from __future__ import annotations

from dataclasses import dataclass
import importlib.util
from pathlib import Path
import sys

import numpy as np

import flp
import foot_points
from kinematics_core import (
    Vec2,
    _flp_from_llc_ulc_lowercmd,
    _lhm_from_lower_cmd,
    _lhm_llc_len_from_linkage,
    _solve_cmds_for_flp_target,
    _solve_llc_from_ulc_and_lhm,
    _ulc_from_ba_slc,
    _v2,
)
from servo_horns import ServoHorn2D, horns_from_dxf


def _load_module_by_filename(module_filename: str, module_name: str):
    mod_path = Path(__file__).with_name(module_filename)
    if not mod_path.exists():
        raise FileNotFoundError(f"Missing {mod_path.name}. Expected it next to {Path(__file__).name}")

    spec = importlib.util.spec_from_file_location(module_name, str(mod_path))
    if spec is None or spec.loader is None:
        raise ImportError(f"Could not load module spec for {mod_path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)  # type: ignore[attr-defined]
    return mod


def load_horns() -> tuple[ServoHorn2D, ServoHorn2D, Path | None]:
    dxf_path = Path(__file__).with_name("Servo_Kinematics.dxf")
    if dxf_path.exists():
        upper, lower = horns_from_dxf(dxf_path)
        return upper, lower, dxf_path

    dxf_path2 = Path(__file__).with_name("Leg_Kinematics.dxf")
    if dxf_path2.exists():
        upper, lower = horns_from_dxf(dxf_path2)
        return upper, lower, dxf_path2

    upper = ServoHorn2D(name="upper", center_xy=_v2(0.0, 0.0), length=40.64, start_angle_deg=0.0)
    lower = ServoHorn2D(name="lower", center_xy=_v2(60.0, -60.0), length=40.64, start_angle_deg=60.0)
    return upper, lower, None


@dataclass
class LegModel:
    upper: ServoHorn2D
    lower: ServoHorn2D
    dxf_path: Path | None
    slc_ba: any
    ulc_llc: any
    flp_link: any
    foot_link: any
    ulc_llc_len: float

    @classmethod
    def load_default(cls) -> "LegModel":
        upper, lower, dxf_path = load_horns()
        slc_ba_mod = _load_module_by_filename("slc+ba.py", "slc_ba_module_shared")
        ulc_llc_mod = _load_module_by_filename("ulc+llc.py", "ulc_llc_module_shared")

        umm, uhm = upper.segment_xy()
        lmm, lhm = lower.segment_xy()

        slc_ba = slc_ba_mod.init_linkage(
            dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None,
            umm_xy=umm,
            uhm_xy=uhm,
        )
        slc = slc_ba.solve_slc(uhm)
        ba = slc_ba.ba_xy

        ulc_llc = ulc_llc_mod.init_linkage(
            dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None,
            ba_xy=ba,
            slc_xy=slc,
            uhm_xy=uhm,
            lmm_xy=lmm,
            lhm_xy=lhm,
        )
        ulc = ulc_llc.solve_ulc(ba_xy=ba, slc_xy=slc)
        llc_raw = ulc_llc.solve_llc(lmm_xy=lmm, lhm_xy=lhm, lower_cmd_deg=float(lower.command_deg))
        ulc_llc_len = float(np.linalg.norm(llc_raw - ulc))
        lhm_llc_len = _lhm_llc_len_from_linkage(ulc_llc)
        llc = _solve_llc_from_ulc_and_lhm(
            ulc_xy=ulc,
            ulc_llc_len=ulc_llc_len,
            lhm_xy=lhm,
            lhm_llc_len=lhm_llc_len,
            last_llc_xy=llc_raw,
        )
        if llc is None:
            llc = llc_raw
        ulc_llc.last_llc_xy = np.asarray(llc, dtype=np.float64).copy()

        flp_link = flp.init_linkage(
            dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None,
            ulc_xy=ulc,
            lhm_xy=lhm,
            llc_xy=llc,
        )
        flp_xy = flp_link.solve_flp(llc_xy=llc, ulc_xy=ulc, lower_cmd_deg=float(lower.command_deg))
        foot_link = foot_points.init_linkage(
            dxf_path=dxf_path if (dxf_path is not None and dxf_path.exists()) else None,
            ulc_xy=ulc,
            llc_xy=llc,
            flp_xy=flp_xy,
        )
        return cls(
            upper=upper,
            lower=lower,
            dxf_path=dxf_path,
            slc_ba=slc_ba,
            ulc_llc=ulc_llc,
            flp_link=flp_link,
            foot_link=foot_link,
            ulc_llc_len=ulc_llc_len,
        )

    def solve_target(
        self,
        target_flp_xy: Vec2,
        *,
        prefer_upper: float,
        prefer_lower: float,
        accurate: bool = False,
    ) -> tuple[float, float, float] | None:
        return _solve_cmds_for_flp_target(
            target_flp_xy=np.asarray(target_flp_xy, dtype=np.float64),
            upper=self.upper,
            lower=self.lower,
            slc_ba=self.slc_ba,
            ulc_llc=self.ulc_llc,
            flp_link=self.flp_link,
            foot=self.foot_link,
            ulc_llc_len=float(self.ulc_llc_len),
            cmd_min=-90.0,
            cmd_max=90.0,
            prefer_upper=float(prefer_upper),
            prefer_lower=float(prefer_lower),
            require_flat=False,
            flat_tol_y=1e9,
            allow_global=bool(accurate),
            profile="accurate" if accurate else "fast",
        )

    def flp_from_commands(self, upper_cmd: float, lower_cmd: float) -> Vec2 | None:
        th_u = float(np.deg2rad(float(self.upper.start_angle_deg + upper_cmd)))
        uhm_xy = np.asarray(self.upper.center_xy, dtype=np.float64) + np.array(
            [np.cos(th_u), np.sin(th_u)],
            dtype=np.float64,
        ) * float(self.upper.length)
        slc_xy = self.slc_ba.solve_slc(uhm_xy)
        ba_xy = np.asarray(self.slc_ba.ba_xy, dtype=np.float64)
        ulc_xy = _ulc_from_ba_slc(ba_xy=ba_xy, slc_xy=slc_xy, ulc_llc=self.ulc_llc)

        lhm_xy = _lhm_from_lower_cmd(lower=self.lower, lower_cmd_deg=float(lower_cmd))
        lhm_llc_len = _lhm_llc_len_from_linkage(self.ulc_llc)
        llc_xy = _solve_llc_from_ulc_and_lhm(
            ulc_xy=ulc_xy,
            ulc_llc_len=float(self.ulc_llc_len),
            lhm_xy=lhm_xy,
            lhm_llc_len=lhm_llc_len,
            last_llc_xy=getattr(self.ulc_llc, "last_llc_xy", None),
        )
        if llc_xy is None:
            return None
        self.ulc_llc.last_llc_xy = np.asarray(llc_xy, dtype=np.float64).copy()
        return _flp_from_llc_ulc_lowercmd(
            llc_xy=llc_xy,
            ulc_xy=ulc_xy,
            lower_cmd_deg=float(lower_cmd),
            flp_link=self.flp_link,
        )

    def neutral_flp(self) -> Vec2:
        flp_xy = self.flp_from_commands(0.0, 0.0)
        if flp_xy is None:
            raise RuntimeError("Could not solve neutral foot-link point")
        return np.asarray(flp_xy, dtype=np.float64)
