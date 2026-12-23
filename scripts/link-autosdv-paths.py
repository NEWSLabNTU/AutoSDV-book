#!/usr/bin/env python3
"""Turn AutoSDV repo paths in the book into GitHub links pinned by [[ autosdv_src ]].

    scripts/link-autosdv-paths.py BOOK_SRC AUTOSDV_REPO REF [--write]

A path is linked when it is an inline code span outside fenced blocks and links,
names something that exists at REF (git cat-file), and is its page's first mention.
Existing github.com/NEWSLabNTU/AutoSDV/blob|tree/<branch>/ links are re-pinned.
"""
import re
import subprocess
import sys
from pathlib import Path

book, repo, ref = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
write = '--write' in sys.argv
VAR = '[[ autosdv_src ]]'
_exists = {}


def git(*a, cwd=repo):
    return subprocess.run(['git', '-C', cwd, *a], capture_output=True, text=True)


# submodules at REF: path -> (https url, pinned sha); nested ones resolved inside their parent
SUBS = {}


def load_subs(cwd, ref_, prefix=''):
    gm = git('show', f'{ref_}:.gitmodules', cwd=cwd)
    if gm.returncode:
        return
    for path, url in re.findall(r'path\s*=\s*(\S+)\s*\n\s*url\s*=\s*(\S+)', gm.stdout):
        ls = git('ls-tree', ref_, path, cwd=cwd).stdout.split()
        if len(ls) < 3 or ls[1] != 'commit':
            continue
        sha = ls[2]
        url = re.sub(r'\.git$', '', url.replace('git@github.com:', 'https://github.com/'))
        SUBS[prefix + path] = (url, sha, f'{cwd}/{path}')
        load_subs(f'{cwd}/{path}', sha, prefix + path + '/')


load_subs(repo, ref)


def resolve(p):
    """URL for repo path p at REF, or None. Superproject paths use [[ autosdv_src ]]."""
    p = p.rstrip('/')
    if p in _exists:
        return _exists[p]
    url = None
    sub = max((s for s in SUBS if p == s or p.startswith(s + '/')), key=len, default=None)
    if sub:
        surl, sha, clone = SUBS[sub]
        rest = p[len(sub) + 1:]
        if not rest:
            url = f'{surl}/tree/{sha}'
        elif git('cat-file', '-e', f'{sha}:{rest}', cwd=clone).returncode == 0:
            kind = 'tree' if git('cat-file', '-t', f'{sha}:{rest}', cwd=clone).stdout.strip() == 'tree' else 'blob'
            url = f'{surl}/{kind}/{sha}/{rest}'
    elif git('cat-file', '-e', f'{ref}:{p}').returncode == 0:
        url = f'{VAR}/{p}'
    _exists[p] = url
    return url


def exists(p):
    return resolve(p) is not None


PATHLIKE = re.compile(r'^(?:\./)?[A-Za-z0-9_.\-]+(?:/[A-Za-z0-9_.\-]+)+/?$|^[A-Za-z0-9_\-]+\.(?:md|yaml|yml|py|sh|txt|toml|xml|just)$|^justfile$')
SPAN = re.compile(r'(?<![\[`])`([^`\n]+)`(?![`\]])')
GHLINK = re.compile(r'https://github\.com/NEWSLabNTU/AutoSDV/(?:blob|tree)/(?:main|develop|master)/([^\s)#]+)')
stats = {'linked': 0, 'repinned': 0, 'missing': set(), 'repin_missing': set()}

for md in sorted(book.rglob('*.md')):
    text = md.read_text()
    out, seen, fence = [], set(), None
    for line in text.split('\n'):
        m = re.match(r'^\s*(```+|~~~+)', line)
        if m:
            fence = None if fence and line.strip().startswith(fence) else (fence or m.group(1))
            out.append(line)
            continue
        if fence:
            out.append(line)
            continue

        def repin(mm):
            p = mm.group(1)
            if exists(p):
                stats['repinned'] += 1
                return resolve(p)
            stats['repin_missing'].add(f'{md}: {p}')
            return mm.group(0)
        line = GHLINK.sub(repin, line)

        # re-pin links this script made earlier: [`path`](autosdv_src/... or a pinned submodule URL)
        def relink(mm):
            p = mm.group(1)
            q = p[2:] if p.startswith('./') else p
            url = resolve(q)
            return f'[`{p}`]({url})' if url else mm.group(0)
        line = re.sub(r'\[`([^`]+)`\]\((?:\[\[ autosdv_src \]\]/[^)]*|https://github\.com/[^)]*/(?:blob|tree)/[0-9a-f]{40}[^)]*)\)', relink, line)

        for mm in re.finditer(r'\[`([^`]+)`\]\(', line):   # already linked: counts as seen
            seen.add((mm.group(1)[2:] if mm.group(1).startswith('./') else mm.group(1)).rstrip('/'))
        # leave spans already inside a markdown link text alone
        masked = re.sub(r'\[[^\]]*\]\([^)]*\)', lambda mm: '\0' * len(mm.group(0)), line)

        def link(mm):
            if '\0' in masked[mm.start():mm.end()]:
                return mm.group(0)
            p = mm.group(1).strip()
            if not PATHLIKE.match(p) or p.startswith(('/', 'http', '~', '$')) or '$(' in p:
                return mm.group(0)
            q = p[2:] if p.startswith('./') else p
            if not exists(q):
                if '/' in q and not q.startswith('config/') and q.split('/')[0] in ('src', 'scripts', 'setup', 'docs', 'just', 'docker', 'data', 'demo', 'config'):
                    stats['missing'].add(f'{md}: {q}')
                return mm.group(0)
            if q.rstrip('/') in seen:
                return mm.group(0)
            seen.add(q.rstrip('/'))
            stats['linked'] += 1
            return f'[`{p}`]({resolve(q)})'
        line = SPAN.sub(link, line)
        out.append(line)
    new = '\n'.join(out)
    if new != text and write:
        md.write_text(new)

print(f"linked {stats['linked']}, re-pinned {stats['repinned']}")
print(f"repo-looking paths absent at {ref}: {len(stats['missing'])}")
for x in sorted(stats['missing']):
    print('  missing', x)
for x in sorted(stats['repin_missing']):
    print('  repin-missing', x)
