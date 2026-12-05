#!/usr/bin/env python3
"""Verify migrated assets and optionally restore losslessly archived PCDs offline."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1] / 'assets' / 'simulation'


def digest(path):
    with path.open('rb') as source:
        return stream_digest(source)[0]


def stream_digest(source):
    sha = hashlib.sha256()
    size = 0
    for chunk in iter(lambda: source.read(1024 * 1024), b''):
        sha.update(chunk)
        size += len(chunk)
    return sha.hexdigest(), size


def verify(root, extract=False):
    manifest = json.loads((root / 'manifest.json').read_text())
    for entry in manifest['files']:
        path = root / entry['path']
        if 'archive' in entry:
            archive = root / entry['archive']
            if digest(archive) != entry['archive_sha256']:
                raise ValueError(f'archive checksum mismatch: {archive}')
            with gzip.open(archive, 'rb') as source:
                sha, size = stream_digest(source)
            if sha != entry['sha256'] or size != entry['size']:
                raise ValueError(f'PCD checksum/size mismatch: {archive}')
            with gzip.open(archive, 'rb') as source:
                header = source.read(4096)
            fields = re.search(rb'^FIELDS ([^\r\n]+)', header, re.MULTILINE)
            if not fields or not {b'x', b'y', b'z'}.issubset(fields[1].split()) or b'\nDATA ' not in header:
                raise ValueError(f'invalid PCD header: {archive}')
            if extract:
                if path.exists() and digest(path) != entry['sha256']:
                    raise ValueError(f'refusing to overwrite changed point cloud: {path}')
                if not path.exists():
                    # Publish only a complete file; never overwrite user maps.
                    temporary = None
                    try:
                        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as target:
                            temporary = Path(target.name)
                            with gzip.open(archive, 'rb') as source:
                                shutil.copyfileobj(source, target)
                        temporary.chmod(0o644)
                        temporary.replace(path)
                    finally:
                        if temporary is not None:
                            temporary.unlink(missing_ok=True)
        elif path.stat().st_size != entry['size'] or digest(path) != entry['sha256']:
            raise ValueError(f'asset checksum/size mismatch: {path}')

    # SDF/xmacro include paths and mesh/texture paths must all resolve locally.
    for entry in manifest['files']:
        path = root / entry['path']
        if path.suffix not in ('.sdf', '.xmacro', '.dae', '.config'):
            continue
        text = path.read_text()
        if path.parent == root / 'gui':
            # Gazebo GUI config is an XML fragment with sibling plugin elements.
            fragment = re.sub(r'<\?xml.*?\?>', '', text, flags=re.DOTALL)
            document = ET.fromstring('<gui>' + fragment + '</gui>')
        else:
            document = ET.parse(path)
        for uri in re.findall(r'''model://[^\s<>"']+''', path.read_text()):
            if not (root / 'models' / uri[8:]).exists():
                raise ValueError(f'missing model resource in {path}: {uri}')
        for image in document.iter('{http://www.collada.org/2005/11/COLLADASchema}image'):
            for source in image:
                if source.tag.endswith('}init_from') and not (path.parent / source.text).is_file():
                    raise ValueError(f'missing Collada texture in {path}: {source.text}')
    for path in (root / 'maps').glob('*.yaml'):
        data = yaml.safe_load(path.read_text())
        if not (path.parent / data['image']).is_file() or data['resolution'] <= 0:
            raise ValueError(f'invalid occupancy map: {path}')
    print(f"Verified {len(manifest['files'])} source assets, model/texture references and map images.")
    if extract:
        print(f'Restored PCDs: {root / "pointclouds"}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--extract', action='store_true', help='restore PCD files without network access')
    args = parser.parse_args()
    verify(ROOT, args.extract)


if __name__ == '__main__':
    main()
