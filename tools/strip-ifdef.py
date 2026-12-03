#!/usr/bin/env python3
"""Resolve preprocessor conditionals for macros known to be undefined.

Usage: strip-ifdef.py -U NAME [-U NAME ...] [-D NAME ...] FILE...

Only #if/#ifdef/#ifndef/#elif/#else/#endif blocks whose condition can be
decided from the given macros are rewritten. Conditions that still depend
on other macros are kept as they are.
"""
import argparse
import re
import sys

TOKEN = re.compile(r'\s*(defined\s*\(\s*\w+\s*\)|defined\s+\w+|&&|\|\||!|\(|\)|\w+)')


def evaluate(expr, known):
    """Three-valued evaluation: True, False or None (unknown)."""
    tokens = []
    pos = 0
    expr = expr.split('//')[0].split('/*')[0].strip()
    while pos < len(expr):
        m = TOKEN.match(expr, pos)
        if not m:
            return None
        tokens.append(m.group(1))
        pos = m.end()
        if expr[pos:].strip() == '':
            break

    def atom(i):
        t = tokens[i]
        if t == '!':
            v, i = atom(i + 1)
            return (None if v is None else not v), i
        if t == '(':
            v, i = disj(i + 1)
            return v, i + 1
        m = re.match(r'defined\s*\(?\s*(\w+)', t)
        if m:
            return known.get(m.group(1)), i + 1
        return None, i + 1

    def conj(i):
        v, i = atom(i)
        while i < len(tokens) and tokens[i] == '&&':
            w, i = atom(i + 1)
            v = False if (v is False or w is False) else (None if v is None or w is None else True)
        return v, i

    def disj(i):
        v, i = conj(i)
        while i < len(tokens) and tokens[i] == '||':
            w, i = conj(i + 1)
            v = True if (v is True or w is True) else (None if v is None or w is None else False)
        return v, i

    try:
        v, i = disj(0)
    except IndexError:
        return None
    return v if i == len(tokens) else None


DIRECTIVE = re.compile(r'^\s*#\s*(ifdef|ifndef|if|elif|else|endif)\b(.*)$')


def process(lines, known):
    out = []
    # Each frame: [mode, taken, emitting_parent]
    # mode 'keep' copies directives; 'resolve' drops them.
    stack = []

    def emitting():
        return all(f['emit'] for f in stack)

    for line in lines:
        m = DIRECTIVE.match(line)
        if not m:
            if emitting():
                out.append(line)
            continue
        kind, rest = m.group(1), m.group(2).strip()
        parent = emitting()
        if kind in ('ifdef', 'ifndef', 'if'):
            if kind == 'ifdef':
                cond = known.get(rest.split()[0])
            elif kind == 'ifndef':
                v = known.get(rest.split()[0])
                cond = None if v is None else not v
            else:
                cond = evaluate(rest, known)
            if cond is None:
                stack.append({'resolve': False, 'emit': True, 'taken': None})
                if parent:
                    out.append(line)
            else:
                stack.append({'resolve': True, 'emit': cond, 'taken': cond})
        elif kind == 'elif':
            f = stack[-1]
            if not f['resolve']:
                if parent_of(stack):
                    out.append(line)
                continue
            if f['taken']:
                f['emit'] = False
                continue
            cond = evaluate(rest, known)
            if cond is None:
                # Turn the rest of the chain into a fresh #if.
                f['resolve'] = False
                f['emit'] = True
                f['restarted'] = True
                if parent_of(stack):
                    out.append(re.sub(r'#\s*elif', '#if', line, count=1))
            else:
                f['emit'] = cond
                f['taken'] = cond
        elif kind == 'else':
            f = stack[-1]
            if not f['resolve']:
                if parent_of(stack):
                    out.append(line)
                continue
            f['emit'] = not f['taken']
            f['taken'] = True
        else:
            f = stack.pop()
            if (not f['resolve'] or f.get('restarted')) and emitting():
                out.append(line)
    return out


def parent_of(stack):
    return all(f['emit'] for f in stack[:-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-U', action='append', default=[])
    ap.add_argument('-D', action='append', default=[])
    ap.add_argument('files', nargs='+')
    a = ap.parse_args()
    known = {n: False for n in a.U}
    known.update({n: True for n in a.D})
    for path in a.files:
        with open(path) as f:
            lines = f.readlines()
        new = process(lines, known)
        if new != lines:
            with open(path, 'w') as f:
                f.writelines(new)
            print(f'{path}: {len(lines) - len(new)} lines removed')


if __name__ == '__main__':
    sys.exit(main())
