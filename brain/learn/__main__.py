"""Train a pass value model and report session-held-out performance."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .report import compare_versions, drive_blockers, readiness, report
from .train import filter_rows, train, version


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python3 -m brain.learn", description=__doc__)
    parser.add_argument("rows", type=Path, help="the dataset builder's rows.jsonl")
    parser.add_argument("--since", help="minimum session stamp, e.g. 20261207_0000")
    parser.add_argument("--mod", default="0.4.21", help="minimum numeric mod version (default 0.4.21)")
    parser.add_argument("--hand-all", action="store_true", help="include hand_pass rows from every mod version")
    parser.add_argument("--mfv", type=int, choices=(1, 2, 3), help="override automatic model feature version selection")
    parser.add_argument("--export", type=Path, help="write the Lua model when ready for shadow")
    parser.add_argument("--force", action="store_true", help="allow export before the readiness thresholds are met")
    parser.add_argument("--drive", action="store_true",
                        help="let the exported model decide, if it is ready and its go starts ended better")
    args = parser.parse_args(argv)
    if args.drive and not args.export:
        parser.error("--drive needs --export")
    mod = version(args.mod)
    if mod is None:
        parser.error("--mod must be a dotted numeric version")
    try:
        rows = []
        with args.rows.open(encoding="utf-8") as file:
            for i, line in enumerate(file, 1):
                if not line.strip():
                    continue
                try:
                    row = json.loads(line)
                    if not isinstance(row, dict):
                        raise ValueError("expected a JSON object")
                except ValueError as exc:
                    raise ValueError(f"{args.rows}:{i}: {exc}") from exc
                rows.append(row)
        rows = filter_rows(rows, args.since, mod, args.hand_all)
        result = train(rows, args.mfv)
        print(report(rows, result))
        if result.model.mfv == 2:
            comparison, v2_blockers = compare_versions(rows, train(rows, 1), result)
        elif result.model.mfv == 3:
            comparison, v2_blockers = compare_versions(rows, train(rows, 2), result)
            v2_blockers = []  # (the blockers are about mfv 2 against 1)
        else:
            comparison, v2_blockers = compare_versions(rows, result, train(rows, 2))
        print(comparison)
        if args.export:
            if args.force or not readiness(rows):
                blockers = drive_blockers(rows, result) if args.drive else []
                if args.drive and result.model.mfv == 2:
                    blockers += v2_blockers
                if blockers:
                    print("Exported without drive: " + ", ".join(blockers), file=sys.stderr)
                args.export.write_text(result.model.lua(drive=args.drive and not blockers), encoding="utf-8")
            else:
                print("Export skipped: the readiness thresholds were not met.", file=sys.stderr)
    except (OSError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
