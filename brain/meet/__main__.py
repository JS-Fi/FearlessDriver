"""python3 -m brain.meet data/learn/rows.jsonl: can the logged narrow-road meetings train an outcome model?"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from brain.learn.train import version

from .meetings import load_rows, meetings
from .report import report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python3 -m brain.meet", description=__doc__)
    parser.add_argument("rows", type=Path, help="the dataset builder's rows.jsonl")
    parser.add_argument("--mod", help="minimum numeric mod version for the AI meetings (default: all)")
    args = parser.parse_args(argv)
    floor = None
    if args.mod is not None:
        floor = version(args.mod)
        if floor is None:
            parser.error("--mod must be a dotted numeric version")
    try:
        rows = load_rows(args.rows)
    except (OSError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 2
    print(report(meetings(rows, ("ai_meet",), floor), meetings(rows, ("hand_meet",), floor)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
