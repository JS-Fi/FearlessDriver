"""Automatic champion / challenger decisions after a drive.

``python3 -m brain.learn.auto decide --data DIR --current FILE --out FILE --report FILE [--models DIR] [--dry-run]``
makes at most one transition: the verdict of a running trial (promote, drop, continue) or, with no challenger, a
candidate check. Exit 0 = changed (``--out`` and ``<out>.state.json`` written), 10 = unchanged, 2 = error.
``python3 -m brain.learn.auto commit FILE.state.json`` installs the pending state after a successful deploy.

The PC's current file defines the champion: its hash is looked up in the registry, and a file that matches no known
model is registered as a "found" champion with no history.
"""

from __future__ import annotations

import argparse
import copy
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from . import luatable
from .gate import (Candidate, Verdict, check_candidate, model_from_table, tally, trial_verdict)
from .model import HEADS
from .registry import (DEFAULT_MODELS, Registry, atomic_write, commit_pending, found_model, new_meta, sha256,
                       write_pending)
from .report import CALIBRATION_BINS, switch_line
from .train import Row, filter_rows, version

MIN_MOD = "0.4.21"  # as brain.learn's default: older mods' rows are not training data
RULES_FILE = "return {}\n"  # what the PC gets when a dropped challenger leaves no champion: the rules drive
EXIT_CHANGED, EXIT_UNCHANGED, EXIT_ERROR = 0, 10, 2


def load_jsonl(path: Path, required: bool = False) -> list[dict[str, Any]]:
    if not path.exists():
        if required:
            raise ValueError(f"{path} does not exist")
        return []
    rows = []
    with path.open(encoding="utf-8") as file:
        for number, line in enumerate(file, 1):
            if line.strip():
                try:
                    row = json.loads(line)
                except ValueError as exc:
                    raise ValueError(f"{path}:{number}: {exc}") from exc
                if not isinstance(row, dict):
                    raise ValueError(f"{path}:{number}: expected a JSON object")
                rows.append(row)
    return rows


class Plan:
    """A working copy of the registry for the current decision."""

    def __init__(self, registry: Registry) -> None:
        self.registry = registry
        self.metas: dict[str, dict[str, Any]] = copy.deepcopy(registry.metas())
        self.new_lua: dict[str, str] = {}
        self.touched: set[str] = set()

    def lua(self, model_id: str) -> str:
        return self.new_lua[model_id] if model_id in self.new_lua else self.registry.lua(model_id)

    def table(self, model_id: str) -> dict[str, Any]:
        value = luatable.parse(self.lua(model_id))
        if not isinstance(value, dict):
            raise ValueError(f"model {model_id} is not a table")
        return value

    def add(self, meta: dict[str, Any], lua: str) -> None:
        self.metas[meta["id"]] = meta
        self.new_lua[meta["id"]] = lua
        self.touched.add(meta["id"])

    def status(self, model_id: str | None, status: str, only_from: tuple[str, ...] | None = None) -> None:
        meta = self.metas.get(model_id) if model_id else None
        if meta and meta["status"] != status and (only_from is None or meta["status"] in only_from):
            meta["status"] = status
            self.touched.add(model_id)

    def pending(self) -> dict[str, dict[str, Any]]:
        return {i: {"meta": self.metas[i], "lua": self.new_lua.get(i)} for i in sorted(self.touched)}


@dataclass
class Current:
    champion: str | None
    challenger: str | None
    notes: list[str] = field(default_factory=list)


def identify(path: Path, plan: Plan, state: dict[str, Any]) -> Current:
    """Who the PC file says the champion and challenger are; unknown models are registered as found."""
    if not path.exists() or not path.read_text(encoding="utf-8").strip():
        return _reconcile(plan, state, Current(None, None, ["no current file: the rules drive"]))
    data = path.read_bytes()
    text = data.decode("utf-8")
    digest = sha256(data)
    table = luatable.parse(text)
    if not isinstance(table, dict) or not ({"heads", "champ", "chall"} & table.keys()):
        return _reconcile(plan, state, Current(None, None, ["the current file holds no model: the rules drive"]))
    ids = (state.get("champion"), state.get("challenger"))
    if state.get("pc_sha256") == digest and all(i is None or i in plan.metas for i in ids):
        return Current(*ids, notes=["the current file is the one last deployed"])
    notes: list[str] = []
    if table.get("format", 1) == 2:
        known = _canonical_index(plan)
        champ_id = _register(plan, table.get("champ"), notes, "champion", known) if "champ" in table else None
        chall_id = None
        if "chall" in table:
            chall = table["chall"]
            match = known.get(_canonical_hash(chall)) if isinstance(chall, dict) else None
            if match is None:
                notes.append("the challenger in the current file matches no known model: ignored")
            elif plan.metas[match]["status"] != "challenger":
                notes.append(f"the challenger in the current file is model {match}, which is not the current "
                             "challenger: ignored, the file counts as champion only")
            else:
                chall_id = match
    elif "heads" in table:
        known = plan.registry.find_by_hash(digest)
        if known:
            champ_id = known["id"]
            notes.append(f"the current file is model {champ_id}")
        else:
            meta, lua = found_model(text)
            plan.add(meta, lua)
            champ_id = meta["id"]
            notes.append(f"the current file matches no known model: registered as found champion {champ_id}")
        chall_id = None
    else:
        raise ValueError("the current file is neither format 1 nor format 2")
    return _reconcile(plan, state, Current(champ_id, chall_id, notes))


def _canonical_hash(table: Any) -> str:
    """The sha256 of a table's canonical Lua text (``luatable.write``), the form embedded in a format 2 file."""
    return sha256(luatable.write(table))


def _canonical_index(plan: Plan) -> dict[str, str]:
    """canonical hash -> model id of every model the plan knows (the registry may store non-canonical text)."""
    index: dict[str, str] = {}
    for model_id in sorted(plan.metas):
        try:
            table = plan.table(model_id)
        except (OSError, ValueError):  # no .lua on disk: nothing to compare with
            continue
        index.setdefault(_canonical_hash(table), model_id)
    return index


def _register(plan: Plan, table: Any, notes: list[str], role: str, known: dict[str, str]) -> str:
    """The id of an inner table by its canonical hash, not by its id; no match = a found model."""
    if not isinstance(table, dict):
        raise ValueError(f"the {role} in the current file is not a table")
    match = known.get(_canonical_hash(table))
    if match:
        return match
    meta, lua = found_model(luatable.write(table))
    if meta["id"] not in plan.metas:
        plan.add(meta, lua)
    notes.append(f"the {role} in the current file matches no known model: registered as found {meta['id']}")
    return meta["id"]


def _reconcile(plan: Plan, state: dict[str, Any], cur: Current) -> Current:
    """Make the registry's statuses follow what the PC file says."""
    if state.get("champion") != cur.champion:
        plan.status(state.get("champion"), "retired", ("champion",))
    plan.status(cur.champion, "champion")
    if state.get("challenger") != cur.challenger:
        plan.status(state.get("challenger"), "dropped", ("challenger",))
    return cur


@dataclass
class Decision:
    changed: bool
    title: str
    reason: str
    out: str | None = None
    state: dict[str, Any] | None = None
    candidate: Candidate | None = None
    verdict: Verdict | None = None
    trial_sessions: list[str] = field(default_factory=list)


def judge_trial(cur: Current, plan: Plan, state: dict[str, Any], enc: list[dict[str, Any]]) -> Decision:
    assert cur.challenger is not None
    challenger = plan.metas[cur.challenger]
    trial = state.get("trial") or {}
    start = trial.get("start_session") or ""
    rows = [row for row in enc if isinstance(row.get("session"), str) and row["session"] > start]
    ids = frozenset(i for i in (challenger["id"], challenger.get("table_id")) if i)
    champion = plan.metas[cur.champion] if cur.champion else None
    champion_ids = frozenset(i for i in (champion["id"], champion.get("table_id")) if i) if champion else None
    verdict = trial_verdict(tally(rows, champion_ids, ids))
    sessions = list(verdict.trial_sessions)
    if verdict.action == "continue":
        return Decision(False, "trial continues", verdict.reason, verdict=verdict, trial_sessions=sessions)
    if verdict.action == "promote":
        plan.status(cur.champion, "retired")
        plan.status(cur.challenger, "champion")
        new_state = {"champion": cur.challenger, "challenger": None, "trial": None}
        out = plan.lua(cur.challenger)
        title = f"promote {cur.challenger}"
    else:
        plan.status(cur.challenger, "dropped")
        new_state = {"champion": cur.champion, "challenger": None, "trial": None}
        out = plan.lua(cur.champion) if cur.champion else RULES_FILE
        title = f"drop {cur.challenger}"
    new_state["pc_sha256"] = sha256(out)
    return Decision(True, title, verdict.reason, out, new_state, verdict=verdict, trial_sessions=sessions)


def judge_candidate(cur: Current, plan: Plan, rows: list[Row], newest: str) -> Decision:
    champion = plan.metas[cur.champion] if cur.champion else None
    model = model_from_table(plan.table(cur.champion)) if cur.champion else None
    cand = check_candidate(rows, model, champion.get("eval_cutoff") if champion else None)
    if not cand.accepted or cand.training is None:
        return Decision(False, "no new challenger", cand.reason, candidate=cand)
    lua = cand.training.model.lua(drive=True)
    table = luatable.parse(lua)
    known = next((m for m in plan.metas.values() if m["sha256"] == sha256(lua)), None)
    if known and known["status"] != "candidate":
        return Decision(False, "no new challenger",
                        f"the candidate is model {known['id']} again (status {known['status']}): "
                        "the same training sessions give the same model", candidate=cand)
    model_id = table["id"]
    plan.add(new_meta(model_id, lua, mfv=cand.training.model.mfv, train_sessions=cand.train_sessions,
                      eval_cutoff=cand.cutoff, parent=cur.champion, status="challenger",
                      origin="hybrid" if cand.transplanted else "trained", table_id=model_id,
                      heads_from={name: cur.champion for name in cand.transplanted} if cur.champion else None), lua)
    out = luatable.write({"format": 2, **({"champ": plan.table(cur.champion)} if cur.champion else {}),
                          "chall": table})
    new_state = {"champion": cur.champion, "challenger": model_id, "pc_sha256": sha256(out),
                 "trial": {"start_session": newest, "sessions": []}}
    return Decision(True, f"new challenger {model_id}", cand.reason, out, new_state, candidate=cand)


def _num(value: float | None, digits: int = 4) -> str:
    return "n/a" if value is None else f"{value:.{digits}g}"


def _calibration_lines(cand: Candidate) -> list[str]:
    """The held-out reliability tables (report only: the candidate check does not read them)."""
    edges = [f"{i / CALIBRATION_BINS:.1f}-{(i + 1) / CALIBRATION_BINS:.1f}" for i in range(CALIBRATION_BINS)]
    lines = ["", "## Calibration (held-out rows, episode-weighted; report only)", "",
             "Bin cells: rows, mean predicted, observed rate.", "",
             "| head | model | Brier | ECE | " + " | ".join(edges) + " |", "|---|---|---|---|" + "---|" * len(edges)]
    for name, pair in cand.calibration.items():
        for model, cal in zip(("candidate", "champion"), pair):
            if cal is None:
                continue
            cells = [f"{b.n}, {b.mean_p:.3f}, {b.rate:.3f}" if b.mean_p is not None and b.rate is not None else "—"
                     for b in cal.bins]
            lines.append(f"| {name} | {model} | {_num(cal.brier)} | {_num(cal.ece)} | {' | '.join(cells)} |")
    return lines


def render(decision: Decision, cur: Current, *, rows_total: int, rows_used: int, sessions: int, enc_rows: int,
           manifest: dict[str, Any], dry_run: bool) -> str:
    faults = manifest.get("faults")
    lines = ["# Learn after drive: decision", "",
             f"- decision: **{decision.title}** ({'changed' if decision.changed else 'unchanged'}"
             f"{', dry run: nothing written' if dry_run else ''})",
             f"- why: {decision.reason}",
             f"- champion: {cur.champion or 'none (rules)'}; challenger: {cur.challenger or 'none'}",
             f"- rows used: {rows_used} of {rows_total} in rows.jsonl, {sessions} sessions; enc rows: {enc_rows}",
             "- faults dropped: " + ("not reported in the manifest" if faults is None else json.dumps(faults))]
    lines.extend(f"- note: {note}" for note in cur.notes)
    cand = decision.candidate
    if cand is not None and cand.training is not None:
        lines.append("- " + switch_line(cand.training))
        if cand.transplanted:
            own = [name for name in HEADS if name not in cand.transplanted]
            lines.append(f"- heads: {', '.join(cand.transplanted)}: champion {cur.champion}; "
                         f"{'/'.join(own)}: new (refitted under the champion's scaling)")
    if cand is not None and cand.cand_loss:
        lines += ["", f"## Held-out scores (cutoff {cand.cutoff}, held-out sessions {len(cand.held_sessions)}, "
                      f"training sessions {len(cand.train_sessions)})", "",
                  "| head | metric | candidate | champion | scored rows | scored positives | "
                  "crashes dropped for missing inputs | comparison |",
                  "|---|---|---|---|---|---|---|---|"]
        for name in HEADS:
            loss, n = cand.cand_loss[name]
            champ = cand.champ_loss.get(name, (None, 0))[0]
            metric = "log-scale squared error" if name == "wait" else "log loss"
            positives = cand.positives.get(name, "—")
            dropped = cand.crash_dropped if name == "crash" else "—"
            comparison = "—"
            if name in cand.positives and cand.champ_loss:
                comparison = "compared" if n and (name != "crash" or positives) else "inconclusive"
            lines.append(f"| {name} | {metric} | {_num(loss)} | {_num(champ)} | {n} | "
                         f"{positives} | {dropped} | {comparison} |")
        candidate_wait, champion_wait, actual_wait = cand.wait_means
        lines += ["", f"- Mean wait (episode-weighted): candidate {_num(candidate_wait)} s, "
                      f"champion {_num(champion_wait)} s, actual {_num(actual_wait)} s"]
    if cand is not None and cand.calibration:
        lines += _calibration_lines(cand)
    v = decision.verdict
    if v is not None:
        lines += ["", f"## Trial ({v.sessions} sessions: {', '.join(decision.trial_sessions) or 'none'})", "",
                  "| arm | encounters | mean cost (s) | crash share |", "|---|---|---|---|",
                  f"| champion | {v.n_champ} | {_num(v.mean_champ)} | {_num(v.crash_champ)} |",
                  f"| challenger | {v.n_chall} | {_num(v.mean_chall)} | {_num(v.crash_chall)} |", "",
                  f"- P(challenger cheaper): {_num(v.p_better, 3)}; P(challenger worse): {_num(v.p_worse, 3)}",
                  f"- crash share difference, 90 % upper bound: {_num(v.crash_upper)}"]
    return "\n".join(lines) + "\n"


def decide(args: argparse.Namespace) -> int:
    data = Path(args.data)
    all_rows = load_jsonl(data / "rows.jsonl", required=True)
    enc = load_jsonl(data / "enc.jsonl")
    manifest_path = data / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else {}
    registry = Registry(args.models)
    state = registry.state()
    plan = Plan(registry)
    cur = identify(Path(args.current), plan, state)
    mod = version(MIN_MOD)
    rows = filter_rows(all_rows, None, mod)
    newest = max((str(r["session"]) for r in [*all_rows, *enc] if r.get("session")), default="")
    decision = judge_trial(cur, plan, state, enc) if cur.challenger else judge_candidate(cur, plan, rows, newest)
    sessions = len({r["session"] for r in rows if r.get("session")})
    report = render(decision, cur, rows_total=len(all_rows), rows_used=len(rows), sessions=sessions,
                    enc_rows=len(enc), manifest=manifest, dry_run=args.dry_run)
    atomic_write(Path(args.report), report)
    if not decision.changed:
        if not args.dry_run and cur.champion in plan.new_lua:
            registry.save_model(plan.metas[cur.champion], plan.new_lua[cur.champion])
        return EXIT_UNCHANGED
    if args.dry_run:
        return EXIT_CHANGED
    assert decision.out is not None and decision.state is not None
    out = Path(args.out)
    write_pending(Path(str(out) + ".state.json"), registry.dir, decision.state, plan.pending())
    atomic_write(out, decision.out)
    return EXIT_CHANGED


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python3 -m brain.learn.auto", description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    d = sub.add_parser("decide", help="one transition: trial verdict or candidate check")
    d.add_argument("--data", required=True, type=Path, help="dataset folder with rows.jsonl, enc.jsonl, manifest.json")
    d.add_argument("--current", required=True, type=Path, help="the PC's current learned file (may not exist)")
    d.add_argument("--out", required=True, type=Path, help="where to write the new learned file")
    d.add_argument("--report", required=True, type=Path, help="where to write the markdown report")
    d.add_argument("--models", type=Path, default=DEFAULT_MODELS, help=f"model registry (default {DEFAULT_MODELS})")
    d.add_argument("--dry-run", action="store_true", help="write only the report; the registry stays untouched")
    c = sub.add_parser("commit", help="install the pending state after a successful deploy")
    c.add_argument("pending", type=Path, help="the FILE.state.json that decide wrote")
    args = parser.parse_args(argv)
    try:
        if args.command == "commit":
            ids = commit_pending(args.pending)
            print("committed: " + (", ".join(ids) or "state only"))
            return EXIT_CHANGED
        return decide(args)
    except (OSError, ValueError, KeyError) as exc:
        print(f"error: {exc!r}", file=sys.stderr)
        return EXIT_ERROR


if __name__ == "__main__":
    sys.exit(main())
