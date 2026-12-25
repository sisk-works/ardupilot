#!/usr/bin/env python3
'''
check the object file of the Rust code for a Cortex-M: no panic, no recursion,
no call through a pointer, and the largest stack of each C function

  ./check-object.py [--objdump arm-none-eabi-objdump] [--limit 700] ap_vesc_rust.o

It reads the disassembly, so it knows what is in the firmware. Functions of
the C library (memcpy and similar) are listed, their stack is not in the sum.

AP_FLAKE8_CLEAN
'''

import argparse
import re
import subprocess
import sys

FUNCTION = re.compile(r'^[0-9a-f]+ <(.+)>:$')
LINE = re.compile(r'^\s*[0-9a-f]+:\s+(\S+)\s*(.*)$')
RELOCATION = re.compile(r'^\s*[0-9a-f]+: R_ARM_(\w+)\s+(\S+)$')
CALLS = {'THM_CALL', 'THM_JUMP24', 'THM_JUMP19', 'THM_JUMP11'}


def registers(text):
    '''number of registers in {r4, r5-r7, lr}'''
    count = 0
    for part in text.strip('{} ').split(','):
        first, _, last = part.strip().partition('-')
        count += int(last[1:]) - int(first[1:]) + 1 if last else 1
    return count


class Function:
    '''stack and calls of one function'''
    def __init__(self):
        self.stack = 0
        self.calls = set()
        self.problems = []

    def add(self, name, args):
        '''one instruction'''
        name = name.split('.')[0]
        if name in ('push', 'stmdb') and (name == 'push' or args.startswith('sp!')):
            self.stack += 4 * registers(args[args.index('{'):])
        elif name == 'vpush':
            self.stack += (8 if '{d' in args else 4) * registers(args)
        elif name in ('sub', 'subw') and args.startswith('sp,'):
            size = re.search(r'#(\d+)', args)
            if size is None:
                self.problems.append('stack with a variable size')
            else:
                self.stack += int(size.group(1))
        elif name == 'str' and (m := re.search(r'\[sp, #-(\d+)\]!', args)):
            self.stack += int(m.group(1))
        elif name == 'blx' or name == 'bx' and args.split()[0] != 'lr':
            self.problems.append('call through a pointer')
        elif name in ('bl', 'b') and (m := re.search(r'<([^+>]+)>', args)):
            self.calls.add(m.group(1))


def read(objdump, path):
    '''{name: Function} from the disassembly'''
    text = subprocess.run([objdump, '-dr', '--no-show-raw-insn', path], check=True, capture_output=True, text=True).stdout
    functions = {}
    current = None
    for line in text.splitlines():
        if m := FUNCTION.match(line):
            current = functions.setdefault(m.group(1), Function())
        elif m := RELOCATION.match(line):
            if m.group(1) in CALLS:
                current.calls.add(m.group(2))
        elif current is not None and (m := LINE.match(line)):
            current.add(m.group(1), m.group(2))
    return functions


def deepest(functions, name, path=()):
    '''(bytes, call path) with the largest stack'''
    if name in path:
        raise RecursionError(' -> '.join(path + (name,)))
    f = functions.get(name)
    if f is None:
        return 0, (name,)
    best = (0, ())
    for call in f.calls - {name}:
        best = max(best, deepest(functions, call, path + (name,)))
    return best[0] + f.stack, (name,) + best[1]


def main():
    '''command line'''
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--objdump', default='arm-none-eabi-objdump')
    parser.add_argument('--limit', type=int, default=700, help='largest stack in bytes')
    parser.add_argument('object')
    args = parser.parse_args()

    functions = read(args.objdump, args.object)
    problems = [f'{name}: {p}' for name, f in functions.items() for p in sorted(set(f.problems))]
    symbols = subprocess.run([args.objdump, '-t', args.object], check=True, capture_output=True, text=True).stdout
    outside = sorted({line.split()[-1] for line in symbols.splitlines() if ' *UND*' in line and line.split()[-1] != '*UND*'})
    problems += [f'panic: {name}' for name in outside + list(functions) if 'panic' in name]
    entries = [name for name in functions if name.startswith('ap_')]
    if not entries:
        problems.append('no C functions')
    sizes = sorted((deepest(functions, name) for name in entries), reverse=True)
    for size, path in sizes:
        print(f'{size:5d} bytes  {" -> ".join(path)}')
    print(f'outside: {", ".join(outside)}')
    if sizes and sizes[0][0] > args.limit:
        problems.append(f'stack {sizes[0][0]} is more than {args.limit}')
    for p in problems:
        print(f'PROBLEM {p}')
    if not problems:
        print(f'{len(entries)} functions, no panic, largest stack {sizes[0][0]} bytes')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
