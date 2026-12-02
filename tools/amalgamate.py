#!/usr/bin/env python3
"""Generate Stampede2D.single.bf, a one-file distribution of the library.

Beef compiles every .bf file under a project's src/ folder, so copying the
generated file into another project's src/ is enough to use Stampede2D there.

Usage:
    python3 tools/amalgamate.py [--output PATH] [--check]

--check regenerates in memory and exits non-zero if the checked-in file is
stale, which is useful after editing src/.
"""

import argparse
import re
import sys
from pathlib import Path

USING_RE = re.compile(r'^using\s+[^;]+;$')


def collect(root):
    src_dir = root / 'src'
    if not src_dir.is_dir():
        raise SystemExit(f'error: {src_dir} does not exist')

    files = sorted(src_dir.rglob('*.bf'))
    usings = []
    bodies = []

    for path in files:
        text = path.read_text(encoding='utf-8-sig')
        body = []
        for line in text.splitlines():
            stripped = line.strip()
            if USING_RE.match(stripped):
                if stripped not in usings:
                    usings.append(stripped)
            else:
                body.append(line)

        while body and not body[0].strip():
            body.pop(0)
        while body and not body[-1].strip():
            body.pop()

        bodies.append((path.relative_to(src_dir).as_posix(), body))

    return files, usings, bodies


def render(root):
    files, usings, bodies = collect(root)

    out = [
        '// Stampede2D - single-file amalgamation.',
        f'// Generated from src/ ({len(files)} files) by tools/amalgamate.py. Do not edit.',
        "// Copy this file into another Beef project's src/ folder to use Stampede2D.",
        '',
    ]
    out.extend(usings)
    out.append('')

    for rel, body in bodies:
        out.append('// ' + '-' * 75)
        out.append(f'// src/{rel}')
        out.append('// ' + '-' * 75)
        out.extend(body)
        out.append('')
        out.append('')

    return '\n'.join(out).rstrip() + '\n'


def main(argv):
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('-o', '--output', type=Path, default=root / 'Stampede2D.single.bf',
                        help='output path (default: Stampede2D.single.bf next to the project)')
    parser.add_argument('--check', action='store_true',
                        help='verify the output is current instead of writing it')
    args = parser.parse_args(argv)

    content = render(root)
    output = args.output if args.output.is_absolute() else Path.cwd() / args.output

    if args.check:
        try:
            current = output.read_text(encoding='utf-8')
        except FileNotFoundError:
            print(f'{output} is missing; run python3 tools/amalgamate.py', file=sys.stderr)
            return 1
        if current != content:
            print(f'{output} is stale; run python3 tools/amalgamate.py', file=sys.stderr)
            return 1
        print(f'{output} is up to date')
        return 0

    output.write_text(content, encoding='utf-8')
    files = len(list((root / 'src').rglob('*.bf')))
    print(f'wrote {output} from {files} source files')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
