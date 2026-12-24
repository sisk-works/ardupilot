#!/usr/bin/env python3
'''
copy crates from their home repositories into this workspace, or check that
the copies are equal to the source

  ./copy-crates.py io-link=<dir> vesc-can=<dir> vesc-can-c=<dir>
  ./copy-crates.py --check io-link=<dir> ...
  ./copy-crates.py --verify

--verify needs no source. It compares the copies with the hashes in
copied-crates.txt, so a change in a copy that is not in the source is found.

AP_FLAKE8_CLEAN
'''

import argparse
import hashlib
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
LIST = HERE / 'copied-crates.txt'

# parts of the source that this tree does not use. The rest is copied as it is
SKIP = {
    'io-link': {'target'},
    'vesc-can': {'target', 'src/pack.rs', 'tests/packs.rs'},
    'vesc-can-c': {'target', 'tests-c'},
}

# lines that are different in the copy, None = the line is not in the copy
CHANGED_LINES = {
    'vesc-can/src/lib.rs': {
        # names of the skipped part
        'pub mod pack;': None,
        '//! - [`pack`]: the side of a battery pack: battery frames, load sharing, input limits, release': None,
    },
    'vesc-can-c/Cargo.toml': {
        # cargo makes all crate types also for a dependency, and a static
        # library without a panic handler is an error
        'crate-type = ["staticlib", "rlib"]': 'crate-type = ["rlib"]',
    },
}


def skipped(crate, rel):
    '''true when this file is not part of the copy'''
    name = rel.as_posix()
    return any(name == s or name.startswith(s + '/') for s in SKIP[crate])


def wanted(crate, source):
    '''files of the source as {name: content}'''
    out = {}
    for path in sorted(source.rglob('*')):
        rel = path.relative_to(source)
        if not path.is_file() or skipped(crate, rel):
            continue
        content = path.read_bytes()
        name = f'{crate}/{rel.as_posix()}'
        change = CHANGED_LINES.get(name)
        if change:
            lines = content.decode().split('\n')
            missing = change.keys() - set(lines)
            if missing:
                sys.exit(f'{name}: line not found: {missing}')
            lines = [change.get(line, line) for line in lines]
            content = '\n'.join(line for line in lines if line is not None).encode()
        out[name] = content
    if not out:
        sys.exit(f'{source}: no files')
    return out


def present(crate):
    '''files of the copy as {name: content}'''
    base = HERE / crate
    return {p.relative_to(HERE).as_posix(): p.read_bytes()
            for p in sorted(base.rglob('*'))
            if p.is_file() and 'target' not in p.relative_to(base).parts}


def differences(want, have):
    '''names of files that are not equal'''
    return sorted(n for n in want.keys() | have.keys() if want.get(n) != have.get(n))


def write_list():
    '''write the hashes of all copies'''
    with open(LIST, 'w') as f:
        f.write('# written by copy-crates.py: sha256 of each copied file\n')
        for crate in SKIP:
            for name, content in present(crate).items():
                f.write(f'{hashlib.sha256(content).hexdigest()}  {name}\n')


def verify():
    '''compare the copies with the list'''
    want = {}
    for line in LIST.read_text().splitlines():
        if not line.startswith('#'):
            digest, name = line.split('  ')
            want[name] = digest
    have = {}
    for crate in SKIP:
        for name, content in present(crate).items():
            have[name] = hashlib.sha256(content).hexdigest()
    return differences(want, have)


def main():
    '''command line'''
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--check', action='store_true', help='compare only, change nothing')
    parser.add_argument('--verify', action='store_true', help='compare with copied-crates.txt')
    parser.add_argument('crates', nargs='*', metavar='crate=dir')
    args = parser.parse_args()

    bad = []
    if args.verify:
        bad += verify()
    elif not args.crates:
        parser.error('no crate given')
    for item in args.crates:
        crate, _, source = item.partition('=')
        if crate not in SKIP or not source:
            parser.error(f'use one of {", ".join(SKIP)} and a directory: {item}')
        want = wanted(crate, pathlib.Path(source))
        have = present(crate)
        if args.check:
            bad += differences(want, have)
            continue
        for name in have.keys() - want.keys():
            (HERE / name).unlink()
        for name, content in want.items():
            path = HERE / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(content)
    if args.crates and not args.check:
        write_list()
    for name in bad:
        print(f'different: {name}')
    if not bad:
        print('equal' if args.check or args.verify else 'copied')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
