#!/usr/bin/env python3
"""Import SimMaster's MuJoCo 2027 physics arenas into pure-nav.

Only the self-contained physics MJCF scenes are imported (inline mesh vertex
definitions, plus any local ``<include>`` such as ``props.xml``).  Electron,
web, QEMU and 3D glTF assets are intentionally left in the upstream checkout.
The imported scenes are normalized for pure-nav's kinematic MuJoCo navigation
backend (1 ms step, zero gravity) and written under
``assets/simulation/mujoco/simmaster_<arena>/``.
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
ARENAS = ('rmuc2027_7v7', 'rmul2027_3v3', 'rmul2027_1v1', 'lab_flat')
TIMESTEP = '0.001'
GRAVITY = '0 0 0'


def _sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _git_head(repo_dir: Path) -> str | None:
    try:
        return subprocess.check_output(
            ['git', '-C', str(repo_dir), 'rev-parse', 'HEAD'],
            text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def _normalize_xml(path: Path, tree: ET.ElementTree, is_model: bool) -> None:
    root = tree.getroot()

    # SimMaster only ships inline mesh vertices; the stale ``meshdir`` points
    # to an empty/non-existent directory and makes MuJoCo warn.
    for compiler in root.iter('compiler'):
        meshdir = compiler.get('meshdir')
        if meshdir and not (path.parent / meshdir).is_dir():
            del compiler.attrib['meshdir']

    if not is_model:
        return

    option = root.find('option')
    if option is None:
        option = ET.Element('option')
        compiler = root.find('compiler')
        index = list(root).index(compiler) + 1 if compiler is not None else 0
        root.insert(index, option)
    # Preserve integrator and other settings; only pin the kinematic contract.
    option.set('timestep', TIMESTEP)
    option.set('gravity', GRAVITY)


def _serialize_tree(tree: ET.ElementTree) -> bytes:
    ET.indent(tree.getroot(), space='  ')
    stream = io.BytesIO()
    tree.write(stream, encoding='utf-8', xml_declaration=True)
    return stream.getvalue()


def _validate_includes(planned: dict[Path, bytes], dest_dir: Path) -> None:
    """Every ``<include>`` must resolve to a file inside the output directory."""
    for relpath, data in planned.items():
        root = ET.parse(io.BytesIO(data)).getroot()
        for include in root.iter('include'):
            filename = (include.get('file') or '').strip()
            if not filename:
                raise ValueError(f'{relpath}: empty include file attribute')
            target = (dest_dir / relpath.parent / filename).resolve()
            try:
                target_rel = target.relative_to(dest_dir.resolve())
            except ValueError as error:
                raise ValueError(
                    f'{relpath}: include escapes output directory: {filename}'
                ) from error
            if target_rel not in planned and not target.is_file():
                raise FileNotFoundError(
                    f'{relpath}: include not found in output directory: {filename}')


def import_arena(arena: str, source: Path, output: Path,
                 dry_run: bool = False) -> dict:
    """Import one SimMaster arena and return a small JSON-serializable summary."""
    if arena not in ARENAS:
        raise ValueError(f'unknown SimMaster arena: {arena}')
    source = source.resolve()
    physics_dir = (source / 'assets/arenas' / arena / 'physics').resolve()
    model_source = physics_dir / 'mujoco.xml'
    if not model_source.is_file():
        raise FileNotFoundError(f'missing SimMaster arena MJCF: {model_source}')

    # Walk the model and its local includes, preserving relative layout.
    pending = [(Path('model.xml'), model_source, True)]
    planned: dict[Path, bytes] = {}
    sources: dict[Path, Path] = {}
    while pending:
        relpath, xml_source, is_model = pending.pop(0)
        if relpath in planned:
            continue
        tree = ET.parse(xml_source)
        _normalize_xml(xml_source, tree, is_model)
        sources[relpath] = xml_source
        planned[relpath] = _serialize_tree(tree)

        for include in tree.getroot().iter('include'):
            filename = (include.get('file') or '').strip()
            if not filename:
                raise ValueError(f'{xml_source}: empty include file attribute')
            include_source = (xml_source.parent / filename).resolve()
            if not include_source.is_file():
                raise FileNotFoundError(f'include not found: {filename} in {xml_source}')
            try:
                include_rel = include_source.relative_to(physics_dir)
            except ValueError as error:
                raise ValueError(
                    f'include escapes SimMaster arena physics directory: {filename}'
                ) from error
            if include_rel in planned:
                continue
            pending.append((include_rel, include_source, False))

    dest_dir = (output / f'simmaster_{arena}').resolve()
    _validate_includes(planned, dest_dir)

    commit = _git_head(source)
    files = []
    for relpath in sorted(planned):
        data = planned[relpath]
        try:
            source_label = str(sources[relpath].relative_to(source))
        except ValueError:
            source_label = str(sources[relpath])
        files.append({
            'path': relpath.as_posix(),
            'source': source_label,
            'sha256': _sha256(data),
            'size': len(data),
        })

    if not dry_run:
        if dest_dir.exists():
            shutil.rmtree(dest_dir)
        dest_dir.mkdir(parents=True)
        for relpath in sorted(planned):
            dest_file = dest_dir / relpath
            dest_file.parent.mkdir(parents=True, exist_ok=True)
            dest_file.write_bytes(planned[relpath])
        # Re-check on disk so symlinks/partial writes cannot hide a bad include.
        _validate_includes(planned, dest_dir)
        manifest = {
            'arena': arena,
            'world': f'simmaster_{arena}',
            'source_repo': str(source),
            'commit': commit,
            'files': files,
        }
        (dest_dir / 'manifest.json').write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + '\n',
            encoding='utf-8')

    return {
        'arena': arena,
        'world': f'simmaster_{arena}',
        'source_repo': str(source),
        'commit': commit,
        'destination': str(dest_dir),
        'dry_run': dry_run,
        'files': files,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--source', type=Path, default=Path('/tmp/SimMaster'),
                        help='Local clone of njupt-robomasters/SimMaster')
    parser.add_argument('--arenas', nargs='+', choices=ARENAS,
                        default=list(ARENAS),
                        help='Subset of SimMaster arenas to import (default: all)')
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'assets/simulation/mujoco',
                        help='Destination MuJoCo directory (default: '
                             'assets/simulation/mujoco)')
    parser.add_argument('--dry-run', action='store_true',
                        help='Validate inputs without writing assets or manifest')
    args = parser.parse_args()
    if not args.source.is_dir():
        parser.error(f'SimMaster source directory not found: {args.source}')
    summary = [
        import_arena(arena, args.source, args.output, dry_run=args.dry_run)
        for arena in dict.fromkeys(args.arenas)
    ]
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
