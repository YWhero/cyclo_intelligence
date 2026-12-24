#!/usr/bin/env python3
"""Verify or export one local 1109 source snapshot without running its contents."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def relative(value):
    path = Path(value)
    if path.is_absolute() or '..' in path.parts or '.git' in path.parts or not path.parts:
        raise ValueError(f'unsafe path: {value}')
    return path


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def read_profile(profile):
    entries = {}
    with (profile / 'manifest.tsv').open(encoding='utf-8', newline='') as stream:
        for row in csv.DictReader(stream, delimiter='\t'):
            target = relative(row['path'])
            src = ROOT / relative(row['source'])
            mode = int(row['mode'], 8)
            if target in entries or not 0 <= mode <= 0o777:
                raise ValueError(f'invalid entry: {target}')
            if src.is_symlink() or not src.resolve(strict=True).is_relative_to(ROOT):
                raise ValueError(f'unsafe source: {src}')
            if digest(src) != row['sha256']:
                raise ValueError(f'modified backup file: {src}')
            entries[target] = (src, mode, row['sha256'])
    if not entries:
        raise ValueError('empty manifest')
    links = json.loads((profile / 'links.json').read_text(encoding='utf-8'))
    for name, link in links.items():
        path = relative(name)
        dest = relative(os.path.normpath(path.parent / link))
        if str(dest) in links or entries[path][2] != entries[dest][2]:
            raise ValueError(f'invalid link: {path}')
    return entries, links


def export(entries, links, out):
    if out.exists() or out.is_symlink():
        raise FileExistsError(f'choose a new output directory: {out}')
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent, prefix='.restore-') as tmp:
        base = Path(tmp) / 'snapshot'
        for path, (src, mode, expected) in entries.items():
            if str(path) in links:
                continue
            target = base / path
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, target)
            if digest(target) != expected:
                raise ValueError(f'copy verification failed: {path}')
            target.chmod(mode)
        for name, link in links.items():
            target = base / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.symlink_to(link)
            if digest(target) != entries[Path(name)][2]:
                raise ValueError(f'link verification failed: {name}')
        base.rename(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', choices=('bgf-final', 'sw', 'nam'))
    parser.add_argument('output', nargs='?', type=Path, help='new folder (omit to verify only)')
    args = parser.parse_args()
    entries, links = read_profile(HERE / args.profile)
    if args.output is not None:
        export(entries, links, args.output)
    print(f'{args.profile}: verified {len(entries)} paths including {len(links)} links'
          + (f' -> {args.output}' if args.output else ''))


if __name__ == '__main__':
    main()
