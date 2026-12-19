#!/usr/bin/env python3
"""Package the offline portal for Pages, retaining assets and fixing source links."""
import argparse
import re
import shutil
from pathlib import Path

from buildDocs import DOCS, ROOT, build


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--repository', required=True, help='GitHub owner/repository')
    parser.add_argument('--ref', default='main', help='Commit SHA or branch')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not re.fullmatch(r'[\w.-]+/[\w.-]+', args.repository):
        parser.error('--repository must be owner/repository')
    output = args.output.resolve()
    if output == ROOT or output in ROOT.parents or output == DOCS or DOCS in output.parents:
        parser.error('--output must not overwrite the repository or documentation sources')
    shutil.copytree(DOCS, output, dirs_exist_ok=True)
    # The portal's source links point outside assets/docs. Pages publishes only
    # documentation, so direct those links at the exact deployed source revision.
    html = build(github_repository=args.repository, github_ref=args.ref)
    (output / 'index.html').write_text(html)
    (output / '.nojekyll').touch()
    print(f'Prepared documentation site: {output}')


if __name__ == '__main__':
    main()
