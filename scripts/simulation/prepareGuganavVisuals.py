#!/usr/bin/env python3
"""Prepare visual-only STL copies with unit normals for Harmonic's renderer.

No vertex, triangle, collision model or original asset is changed. STL files
exported with raw cross products as normals render differently across engines.
"""
from functools import lru_cache
import hashlib
import math
from pathlib import Path
import struct
import tempfile
import os

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / 'assets/simulation/models'
CACHE = ROOT / 'assets/simulation/cache/pure_nav_visuals'


@lru_cache(maxsize=None)
def visual_uri(uri):
    if not uri.startswith('model://') or not uri.lower().endswith('.stl'):
        return uri
    relative = Path(uri.removeprefix('model://'))
    if relative.parts and relative.parts[0] == 'pure_nav_visuals':
        return uri
    source = MODELS / relative
    raw = source.read_bytes()
    digest = hashlib.sha256(raw).hexdigest() + ':unit-normals-v1'
    target = CACHE / relative
    stamp = target.with_suffix('.sha256')
    if not target.is_file() or not stamp.is_file() or stamp.read_text() != digest:
        data = bytearray(raw)
        count = struct.unpack_from('<I', data, 80)[0]
        if len(data) != 84 + count * 50:
            raise ValueError(f'Expected binary STL: {source}')
        for face in range(count):
            offset = 84 + face * 50
            n = struct.unpack_from('<3f', data, offset)
            length = math.sqrt(sum(v * v for v in n))
            if not math.isfinite(length):
                raise ValueError(f'Nonfinite STL normal: {source}/{face}')
            if length > 1e-15:
                struct.pack_into('<3f', data, offset, *(v / length for v in n))
        target.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix=target.stem, suffix='.tmp', dir=target.parent)
        try:
            with os.fdopen(fd, 'wb') as stream:
                stream.write(data)
            os.replace(temporary, target)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
        stamp.write_text(digest)
    return 'model://pure_nav_visuals/' + relative.as_posix()


if __name__ == '__main__':
    paths = sorted(MODELS.glob('*/meshes/*.stl'))
    for path in paths:
        visual_uri('model://' + path.relative_to(MODELS).as_posix())
    print(f'Prepared {len(paths)} visual meshes; original collision geometry unchanged.')
