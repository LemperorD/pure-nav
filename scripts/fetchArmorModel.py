#!/usr/bin/env python3
"""下载并校验固定版本的 RobotPilots V8 装甲板模型，不下载 TensorRT engine。"""

import argparse
import hashlib
from pathlib import Path
import tempfile
from urllib.parse import quote
from urllib.request import urlopen

REVISION = "ccb5dfe09696edeea445ffb8f99adaa7c383ec3a"
BASE_URL = (
    "https://raw.githubusercontent.com/SZURPVision/"
    f"26_NNDeployment_Lib_and_Detection_Models/{REVISION}/"
)
MODEL_NAME = "Infantry-v8n-fp16-20260726-D1.8w-B16"
FILES = {
    "onnx": (
        f"所有模型/onnx/{MODEL_NAME}.onnx",
        "8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e",
    ),
    "xml": (
        f"所有模型/openvino/{MODEL_NAME}/{MODEL_NAME}.xml",
        "75b55eb48b911547cbc029961ddfd62cbbc961a9b5a792a0aa65485f23658c4a",
    ),
    "bin": (
        f"所有模型/openvino/{MODEL_NAME}/{MODEL_NAME}.bin",
        "622a4df2dae8d3fc640fd59ff294d756772ab1c045c2445e7415651653635cdf",
    ),
}


def download(extension: str, directory: Path) -> None:
    """只安装摘要正确的模型；已有不同内容的文件会被保留并报错。"""
    remote, expected = FILES[extension]
    target = directory / f"armor_v8.{extension}"
    if target.exists():
        if hashlib.sha256(target.read_bytes()).hexdigest() != expected:
            raise FileExistsError(f"已有不同版本文件，请另选输出目录: {target}")
        print(f"已校验: {target}")
        return

    temporary = None
    try:
        digest = hashlib.sha256()
        with tempfile.NamedTemporaryFile(dir=directory, delete=False) as output:
            temporary = Path(output.name)
            with urlopen(BASE_URL + quote(remote), timeout=60) as response:
                while True:
                    chunk = response.read(1024 * 1024)
                    if not chunk:
                        break
                    digest.update(chunk)
                    output.write(chunk)
        if digest.hexdigest() != expected:
            raise ValueError(f"模型 SHA256 不匹配: {remote}")
        temporary.replace(target)
        print(f"已下载并校验: {target}")
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--format", choices=["all", "onnx", "openvino"], default="all")
    parser.add_argument(
        "--output-dir", type=Path,
        default=Path(__file__).resolve().parent.parent / "assets/models/robotpilots",
    )
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    extensions = {"all": ("onnx", "xml", "bin"), "onnx": ("onnx",), "openvino": ("xml", "bin")}
    for extension in extensions[args.format]:
        download(extension, args.output_dir)


if __name__ == "__main__":
    main()
