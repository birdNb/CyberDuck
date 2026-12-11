#!/usr/bin/env python3
"""Export the supplied rolling_h5_a10_bounded_v2_vx05 actor without PyTorch."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from roulade_policy import _load_actor

DEFAULT_BUNDLE = Path(__file__).resolve().parents[1] / "policies" / "cyberduck_v2_lateral"


def export(bundle: Path, output: Path) -> None:
    manifest = json.loads((bundle / "manifest.json").read_text())
    model = bundle / manifest["checkpoint"]
    if (
        manifest["contract"] != "rolling_h5_a10_bounded_v2_vx05"
        or hashlib.sha256(model.read_bytes()).hexdigest() != manifest["sha256"]
    ):
        raise ValueError("横移检查点 SHA-256 或训练契约不匹配")
    actor = _load_actor(model)
    dims = (225, 512, 256, 128, 10)
    spec = [("obs_normalizer._mean", (1, 225)), ("obs_normalizer._std", (1, 225))]
    for i, (ni, no) in enumerate(zip(dims, dims[1:])):
        spec += [(f"mlp.{2 * i}.weight", (no, ni)), (f"mlp.{2 * i}.bias", (no,))]
    blocks = []
    for name, shape in spec:
        arr = actor[name]
        if arr.shape != shape or not np.isfinite(arr).all() or (name.endswith("_std") and (arr < 0).any()):
            raise ValueError(f"{name} 的形状或数值不符合契约")
        blocks.append(arr.astype("<f4", copy=False).tobytes())
    tmp = output.with_suffix(output.suffix + ".tmp")
    tmp.write_bytes(b"LAT1" + b"".join(blocks))
    tmp.replace(output)
    print(f"横移权重已导出：{output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, default=DEFAULT_BUNDLE)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    export(args.bundle, args.output)
