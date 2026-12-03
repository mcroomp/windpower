"""Resolve captured AP notch banks without modifying the shared arduloop port."""

import math
from dataclasses import replace

from arduloop.params import RateAxisParams


def rate_axis_params(params: dict[str, float], axis: str) -> RateAxisParams:
    notches: dict[str, float] = {}
    for kind in ("NTF", "NEF"):
        index = params.get(f"ATC_RAT_{axis}_{kind}", 0)
        if index == 0:
            continue
        if not math.isfinite(index) or not 1 <= index <= 8 or index != int(index):
            raise ValueError(f"Invalid ATC_RAT_{axis}_{kind} filter index: {index}")
        bank = f"FILT{int(index)}"
        if params[f"{bank}_TYPE"] != 1:
            raise ValueError(f"ATC_RAT_{axis}_{kind} requires enabled {bank}_TYPE=1")
        center = float(params[f"{bank}_NOTCH_FREQ"])
        quality = float(params[f"{bank}_NOTCH_Q"])
        attenuation = float(params[f"{bank}_NOTCH_ATT"])
        if (
            not all(math.isfinite(x) for x in (center, quality, attenuation))
            or center <= 0 or quality <= 0 or attenuation < 0
        ):
            raise ValueError(f"Invalid {bank} notch frequency, quality or attenuation")
        bandwidth = center / quality
        if not math.isfinite(bandwidth) or not 0 < bandwidth < 2 * center:
            raise ValueError(f"{bank} notch bandwidth cannot be represented")
        notches.update({
            f"{kind}_center_hz": center, f"{kind}_bandwidth_hz": bandwidth,
            f"{kind}_attn_db": attenuation,
        })
    return replace(RateAxisParams.from_ap_dict(params, axis), **notches)
