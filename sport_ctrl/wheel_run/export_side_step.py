#!/usr/bin/env python3
"""把 cyberduck_side_step_v1 的 ONNX MLP 导出成轮行程序可读的 STS1 权重。"""

import argparse
from pathlib import Path

import numpy as np

DEFAULT_PACKAGE = Path(__file__).resolve().parents[1] / "policies" / "cyberduck_side_step_v1"


def _varint(buf, index):
    value = shift = 0
    while True:
        byte = buf[index]
        index += 1
        value |= (byte & 0x7F) << shift
        if byte < 128:
            return value, index
        shift += 7


def _fields(buf):
    index = 0
    while index < len(buf):
        key, index = _varint(buf, index)
        field, wire = key >> 3, key & 7
        if wire == 2:
            size, index = _varint(buf, index)
            yield field, buf[index : index + size]
            index += size
        elif wire == 0:
            value, index = _varint(buf, index)
            yield field, value
        elif wire == 5:
            yield field, buf[index : index + 4]
            index += 4
        elif wire == 1:
            yield field, buf[index : index + 8]
            index += 8
        else:
            raise ValueError(f"不支持的 protobuf 线型 {wire}")


def _tensor(blob):
    name = None
    dims = []
    raw = None
    external = {}
    for field, value in _fields(blob):
        if field == 1 and isinstance(value, int):
            dims.append(value)
        elif field == 1 and isinstance(value, (bytes, bytearray)):
            index = 0
            while index < len(value):
                dim, index = _varint(value, index)
                dims.append(dim)
        elif field == 8:
            name = value.decode()
        elif field == 9:
            raw = value
        elif field == 13:
            key = data = None
            for item, content in _fields(value):
                if item == 1:
                    key = content.decode()
                elif item == 2:
                    data = content.decode()
            if key:
                external[key] = data
    return name, dims, raw, external


def load_tensors(package: Path):
    model = (package / "policy.onnx").read_bytes()
    graph = next(value for field, value in _fields(model) if field == 7)
    weights = (package / "policy.onnx.data").read_bytes()
    tensors = {}
    for field, value in _fields(graph):
        if field != 5:
            continue
        name, dims, raw, external = _tensor(value)
        if raw is None:
            raw = weights[int(external["offset"]) : int(external["offset"]) + int(external["length"])]
        array = np.frombuffer(raw, dtype="<f4").reshape(dims)
        tensors[name] = np.array(array, dtype="<f4", copy=True)
    return tensors


def export(package: Path, output: Path) -> None:
    tensors = load_tensors(package)
    order = (
        "obs_normalizer._mean",
        "add",
        "mlp.0.weight",
        "mlp.0.bias",
        "mlp.2.weight",
        "mlp.2.bias",
        "mlp.4.weight",
        "mlp.4.bias",
        "mlp.6.weight",
        "mlp.6.bias",
    )
    expected = {
        "obs_normalizer._mean": (1, 59),
        "add": (1, 59),
        "mlp.0.weight": (512, 59),
        "mlp.0.bias": (512,),
        "mlp.2.weight": (256, 512),
        "mlp.2.bias": (256,),
        "mlp.4.weight": (128, 256),
        "mlp.4.bias": (128,),
        "mlp.6.weight": (10, 128),
        "mlp.6.bias": (10,),
    }
    blocks = []
    for name in order:
        array = tensors[name]
        if array.shape != expected[name] or not np.isfinite(array).all() or (name == "add" and (array <= 0).any()):
            raise ValueError(f"{name} 的形状或数值不符合侧移契约")
        blocks.append(array.reshape(-1).astype("<f4", copy=False).tobytes())
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix(output.suffix + ".tmp")
    temporary.write_bytes(b"STS1" + b"".join(blocks))
    temporary.replace(output)
    print(f"侧移权重已导出：{output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", type=Path, default=DEFAULT_PACKAGE)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    export(args.package, args.output)
