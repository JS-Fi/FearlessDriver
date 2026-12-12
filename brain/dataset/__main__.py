"""Training-set builder: ``python3 -m brain.dataset <logs...> [--all] [--since S] [--out DIR] [--val-frac F]``.

Writes ``rows.jsonl``, ``enc.jsonl`` and ``manifest.json`` (default ``data/learn/``) and prints the count report.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from brain.acceptance.__main__ import select

from .build import build, report, write


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m brain.dataset", description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+", type=Path, help="log file(s) or folder(s), e.g. data/pc/logs")
    ap.add_argument("--all", action="store_true", help="every log of a folder, not only the newest day's")
    ap.add_argument("--since", help="logs of a folder from this time stamp on, e.g. 20261126_1800")
    ap.add_argument("--out", type=Path, default=Path("data/learn"), help="output folder (default data/learn)")
    ap.add_argument("--val-frac", type=float, default=0.2, help="share of each source's rows in val, whole session+car groups (default 0.2)")
    ap.add_argument("--no-write", action="store_true", help="only print the report")
    ap.add_argument("--keep-faults", action="store_true", help="keep confirmed fault decision rows with their reason")
    args = ap.parse_args(argv)
    missing = [str(p) for p in args.paths if not p.exists()]
    if missing:
        print(f"not found: {', '.join(missing)}", file=sys.stderr)
        return 2
    files = select(args.paths, args.all, args.since)
    encounters = []
    rows, man = build(files, args.val_frac, keep_faults=args.keep_faults, encounters=None if args.no_write else encounters)
    if not args.no_write:
        write(args.out, rows, man, encounters)
    print(f"files: {len(files)}")
    print(report(man))
    return 0


if __name__ == "__main__":
    sys.exit(main())
