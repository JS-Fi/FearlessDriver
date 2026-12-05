"""Acceptance report from the mod's game logs.

Usage (repo root): ``python3 -m brain.acceptance data/pc/logs`` reads the
newest day's logs of a folder (``--all`` every log, ``--since`` from a time
stamp on) or the log files given.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .log import Run, read_runs, stamp
from .report import build


def select(paths: list[Path], every: bool, since: str | None) -> list[Path]:
    """The log files to read: files as given, folders' newest day (or all / since)."""
    files: list[Path] = []
    for p in paths:
        if p.is_dir():
            logs = sorted(p.glob("*.jsonl"), key=lambda f: (stamp(f.name), f.name))
            if since:
                logs = [f for f in logs if stamp(f.name) >= since]
            elif not every and logs:
                day = max(stamp(f.name)[:8] for f in logs)
                logs = [f for f in logs if stamp(f.name)[:8] == day]
            files += logs
        else:
            files.append(p)
    return files


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m brain.acceptance", description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+", type=Path, help="log file(s) or folder(s), e.g. data/pc/logs")
    ap.add_argument("--all", action="store_true", help="every log of a folder, not only the newest day's")
    ap.add_argument("--since", help="logs of a folder from this time stamp on, e.g. 20261126_1800")
    args = ap.parse_args(argv)
    missing = [str(p) for p in args.paths if not p.exists()]
    if missing:
        print(f"not found: {', '.join(missing)}", file=sys.stderr)
        return 2
    files = select(args.paths, args.all, args.since)
    runs: list[Run] = []
    for f in files:
        runs += read_runs(f)
    runs.sort(key=lambda r: (stamp(r.file), r.t0))
    used = sorted({r.file for r in runs if r.driving}, key=lambda n: (stamp(n), n))
    print(build(runs, used or [f.name for f in files]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
