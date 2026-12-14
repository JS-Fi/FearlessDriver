"""The model registry: data/learn/models/<id>.lua + <id>.json, and data/learn/state.json beside the models folder.

Deploy decisions leave a pending file (``<out>.state.json``) that ``commit_pending`` installs after a successful
deploy: model files first, the state last. An unchanged decision may save a found model by itself.
"""

from __future__ import annotations

import hashlib
import json
import os
import tempfile
from pathlib import Path
from typing import Any

from . import luatable

DEFAULT_MODELS = Path("data/learn/models")
STATUSES = ("candidate", "challenger", "champion", "dropped", "retired")
EMPTY_STATE: dict[str, Any] = {"champion": None, "challenger": None, "trial": None, "pc_sha256": None}


def sha256(data: bytes | str) -> str:
    return hashlib.sha256(data.encode() if isinstance(data, str) else data).hexdigest()


def atomic_write(path: Path, text: str) -> None:
    """Write beside the target and rename over it, so a reader never sees half a file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temp = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.", suffix=".tmp")
    try:
        with os.fdopen(handle, "w", encoding="utf-8", newline="") as file:
            file.write(text)
        os.replace(temp, path)
    except BaseException:
        if os.path.exists(temp):
            os.unlink(temp)
        raise


def new_meta(model_id: str, lua_text: str, *, mfv: int, train_sessions: list[str], eval_cutoff: str | None,
             parent: str | None, status: str, origin: str, table_id: str | None,
             heads_from: dict[str, str] | None = None) -> dict[str, Any]:
    """``heads_from`` (a hybrid): head name -> id of the model it was taken from; the other heads are this model's own."""
    meta = {"id": model_id, "sha256": sha256(lua_text), "mfv": mfv, "train_sessions": sorted(train_sessions),
            "eval_cutoff": eval_cutoff, "parent": parent, "status": status, "origin": origin, "table_id": table_id}
    if heads_from:
        meta["heads_from"] = dict(sorted(heads_from.items()))
    return meta


def found_model(lua_text: str, status: str = "champion") -> tuple[dict[str, Any], str]:
    """A file on the PC that matches no known model: a model with no history (id = first 12 hex of its hash)."""
    table = luatable.parse(lua_text)
    if not isinstance(table, dict):
        raise luatable.LuaError("the model file does not return a table")
    digest = sha256(lua_text)
    mfv = table.get("mfv")
    table_id = table.get("id")
    # The exported table carries no training-session provenance for an evaluation cutoff.
    meta = new_meta(digest[:12], lua_text, mfv=mfv if isinstance(mfv, int) else 1, train_sessions=[],
                    eval_cutoff=None, parent=None, status=status, origin="found",
                    table_id=table_id if isinstance(table_id, str) else None)
    return meta, lua_text


class Registry:
    def __init__(self, models_dir: Path | str = DEFAULT_MODELS) -> None:
        self.dir = Path(models_dir)

    @property
    def state_path(self) -> Path:
        return self.dir.parent / "state.json"

    def metas(self) -> dict[str, dict[str, Any]]:
        found: dict[str, dict[str, Any]] = {}
        for path in sorted(self.dir.glob("*.json")) if self.dir.is_dir() else ():
            meta = json.loads(path.read_text(encoding="utf-8"))
            found[meta["id"]] = meta
        return found

    def meta(self, model_id: str | None) -> dict[str, Any] | None:
        return None if model_id is None else self.metas().get(model_id)

    def lua(self, model_id: str) -> str:
        return (self.dir / f"{model_id}.lua").read_text(encoding="utf-8")

    def table(self, model_id: str) -> dict[str, Any]:
        value = luatable.parse(self.lua(model_id))
        if not isinstance(value, dict):
            raise luatable.LuaError(f"model {model_id} is not a table")
        return value

    def find_by_hash(self, digest: str) -> dict[str, Any] | None:
        return next((m for m in self.metas().values() if m["sha256"] == digest), None)

    def find_by_table_id(self, table_id: object) -> dict[str, Any] | None:
        if not isinstance(table_id, str):
            return None
        return next((m for m in self.metas().values() if m.get("table_id") == table_id), None)

    def state(self) -> dict[str, Any]:
        if not self.state_path.exists():
            return dict(EMPTY_STATE)
        return {**EMPTY_STATE, **json.loads(self.state_path.read_text(encoding="utf-8"))}

    def save_model(self, meta: dict[str, Any], lua: str | None) -> None:
        model_id = meta["id"]
        if meta["status"] not in STATUSES:
            raise ValueError(f"unknown status {meta['status']!r} for {model_id}")
        path = self.dir / f"{model_id}.lua"
        if lua is not None:
            if sha256(lua) != meta["sha256"]:
                raise ValueError(f"model {model_id}: the .lua text does not match its sha256")
            atomic_write(path, lua)
        elif not path.exists():
            raise ValueError(f"model {model_id}: no .lua text pending or on disk")
        atomic_write(path.with_suffix(".json"), json.dumps(meta, indent=2, sort_keys=True) + "\n")


def write_pending(path: Path, models_dir: Path | str, state: dict[str, Any],
                  models: dict[str, dict[str, Any]]) -> None:
    """``models`` maps id -> {"meta": full metadata, "lua": text or None (the .lua already exists)}."""
    document = {"pending": 1, "models_dir": str(models_dir), "state": state, "models": models}
    atomic_write(path, json.dumps(document, indent=2, sort_keys=True) + "\n")


def commit_pending(path: Path) -> list[str]:
    """Install a pending decision; returns the ids written. Safe to run again (every step is idempotent)."""
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    if document.get("pending") != 1:
        raise ValueError(f"{path} is not a pending state file")
    registry = Registry(document["models_dir"])
    written = []
    for model_id, entry in sorted(document["models"].items()):
        registry.save_model(entry["meta"], entry.get("lua"))
        written.append(model_id)
    atomic_write(registry.state_path, json.dumps(document["state"], indent=2, sort_keys=True) + "\n")
    return written
