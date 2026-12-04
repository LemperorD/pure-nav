"""Load an explicitly selected map-server PGM/YAML for read-only display."""
import base64
import math
from pathlib import Path
import re
import struct
import zlib

import yaml


def load_prior_map(path):
    metadata = yaml.safe_load(Path(path).read_text())
    resolution = float(metadata['resolution'])
    origin = list(map(float, metadata['origin']))
    if (not math.isfinite(resolution) or resolution <= 0 or len(origin) != 3
            or not all(map(math.isfinite, origin))):
        raise ValueError('invalid prior map coordinates')
    raw = (Path(path).parent / metadata['image']).read_bytes()
    # A P5 separator ends at exactly one whitespace (or CRLF); pixel 0 may
    # itself be whitespace, so stripping the payload corrupts valid images.
    pattern = rb'(?:\s|\#[^\r\n]*(?:\r?\n|$))*'
    match = re.match(rb'P5' + pattern + rb'(\d+)' + pattern + rb'(\d+)'
                     + pattern + rb'(\d+)(\r\n|\s)', raw)
    if not match:
        raise ValueError('prior map requires binary P5 PGM')
    width, height, maximum = map(int, match.group(1, 2, 3))
    if not 0 < width * height <= 16000000 or maximum != 255:
        raise ValueError('unsupported PGM dimensions/range')
    pixels = raw[match.end():]
    if len(pixels) != width * height:
        raise ValueError('truncated PGM')
    def chunk(kind, content):
        return (struct.pack('!I', len(content)) + kind + content
                + struct.pack('!I', zlib.crc32(kind + content)))
    rows = b''.join(b'\0' + pixels[y*width:(y+1)*width] for y in range(height))
    png = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!2I5B', width, height, 8, 0, 0, 0, 0))
           + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b''))
    return dict(frame=1, name=Path(path).stem, resolution_m=resolution,
                width=width, height=height, origin=origin,
                occupied_thresh=metadata.get('occupied_thresh', .65),
                free_thresh=metadata.get('free_thresh', .25),
                negate=metadata.get('negate', 0),
                data_url='data:image/png;base64,' + base64.b64encode(png).decode())
