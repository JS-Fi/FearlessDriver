"""Parse and write the Lua subset the learned model files use.

Supported: ``return {..}``, nested tables, arrays (``{1, 2}``) and records (``{k = v}``), strings, numbers (negative,
exponents), true / false / nil, trailing commas, ``--`` line and ``--[[ ]]`` block comments. An empty table parses to
an empty list. Mixed tables (positional and keyed items together) are an error: no model file has them.
"""

from __future__ import annotations

import math
import re
from typing import Any

_NUMBER = re.compile(r"-?(?:0[xX][0-9a-fA-F]+|(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][+-]?[0-9]+)?)")
_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
_ESCAPES = {"n": "\n", "t": "\t", "r": "\r", "\\": "\\", '"': '"', "'": "'", "0": "\0", "a": "\a", "b": "\b",
            "f": "\f", "v": "\v", "/": "/"}


class LuaError(ValueError):
    """The text is not in the supported Lua subset."""


class _Parser:
    def __init__(self, text: str) -> None:
        self.text = text
        self.pos = 0

    def fail(self, message: str) -> LuaError:
        line = self.text.count("\n", 0, self.pos) + 1
        return LuaError(f"line {line}: {message}")

    def skip(self) -> None:
        text = self.text
        while self.pos < len(text):
            ch = text[self.pos]
            if ch.isspace():
                self.pos += 1
            elif text.startswith("--", self.pos):
                block = re.match(r"--\[(=*)\[", text[self.pos:])
                if block:
                    close = "]" + block.group(1) + "]"
                    end = text.find(close, self.pos + block.end())
                    if end < 0:
                        raise self.fail("unterminated block comment")
                    self.pos = end + len(close)
                else:
                    end = text.find("\n", self.pos)
                    self.pos = len(text) if end < 0 else end + 1
            else:
                return

    def peek(self) -> str:
        self.skip()
        return self.text[self.pos] if self.pos < len(self.text) else ""

    def take(self, ch: str) -> None:
        if self.peek() != ch:
            raise self.fail(f"expected {ch!r}")
        self.pos += 1

    def document(self) -> Any:
        self.skip()
        if self.text.startswith("return", self.pos):
            self.pos += len("return")
        value = self.value()
        if self.peek() == ";":
            self.pos += 1
        if self.peek():
            raise self.fail("unexpected text after the table")
        return value

    def value(self) -> Any:
        ch = self.peek()
        if ch == "{":
            return self.table()
        if ch in ('"', "'"):
            return self.string()
        number = _NUMBER.match(self.text, self.pos)
        if number:
            self.pos = number.end()
            literal = number.group()
            if literal.lower().lstrip("-").startswith("0x"):
                return int(literal, 16)
            return float(literal) if re.search(r"[.eE]", literal) else int(literal)
        word = _NAME.match(self.text, self.pos)
        if word and word.group() in ("true", "false", "nil"):
            self.pos = word.end()
            return {"true": True, "false": False, "nil": None}[word.group()]
        raise self.fail("expected a value")

    def string(self) -> str:
        quote = self.text[self.pos]
        self.pos += 1
        out: list[str] = []
        while self.pos < len(self.text):
            ch = self.text[self.pos]
            self.pos += 1
            if ch == quote:
                return "".join(out)
            if ch == "\\":
                if self.pos >= len(self.text):
                    break
                esc = self.text[self.pos]
                digits = re.match(r"[0-9]{1,3}", self.text[self.pos:])
                if digits:
                    out.append(chr(int(digits.group())))
                    self.pos += digits.end()
                elif esc in _ESCAPES:
                    out.append(_ESCAPES[esc])
                    self.pos += 1
                else:
                    raise self.fail(f"unknown escape \\{esc}")
            else:
                out.append(ch)
        raise self.fail("unterminated string")

    def table(self) -> Any:
        self.take("{")
        items: list[Any] = []
        record: dict[str, Any] = {}
        while self.peek() != "}":
            if self.peek() == "":
                raise self.fail("unterminated table")
            key = self.key()
            if key is None:
                items.append(self.value())
            else:
                record[key] = self.value()
            if self.peek() in (",", ";"):
                self.pos += 1
            elif self.peek() != "}":
                raise self.fail("expected ',' or '}'")
        self.pos += 1
        if items and record:
            raise self.fail("mixed positional and keyed table items")
        return record if record else items

    def key(self) -> str | None:
        """A record key followed by '=', or None (the item is positional) with the position unchanged."""
        start = self.pos
        if self.peek() == "[":
            self.pos += 1
            raw = self.value()
            self.take("]")
            self.take("=")
            return str(raw)
        word = _NAME.match(self.text, self.pos)
        if word:
            self.pos = word.end()
            if self.peek() == "=" and not self.text.startswith("==", self.pos):
                self.pos += 1
                return word.group()
        self.pos = start
        return None


def parse(text: str) -> Any:
    """The Python value of a Lua file: tables become dicts or lists."""
    return _Parser(text).document()


def _scalar(value: Any) -> str:
    if value is None:
        return "nil"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise LuaError(f"cannot write {value!r}")
        return "%.17g" % value
    if isinstance(value, str):
        escaped = value.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n").replace("\r", "\\r")
        return '"' + escaped.replace("\t", "\\t") + '"'
    raise LuaError(f"cannot write {type(value).__name__}")


def _inline(value: Any) -> str:
    if isinstance(value, dict):
        return "{" + ", ".join(f"{_key(k)} = {_inline(v)}" for k, v in sorted(value.items())) + "}"
    if isinstance(value, (list, tuple)):
        return "{" + ", ".join(map(_inline, value)) + "}"
    return _scalar(value)


def _key(key: Any) -> str:
    if not isinstance(key, str):
        raise LuaError(f"table keys must be strings, not {key!r}")
    return key if _NAME.fullmatch(key) else f"[{_scalar(key)}]"


def write(value: Any) -> str:
    """Deterministic Lua text for ``value``: sorted record keys, one top-level record entry per line."""
    if not isinstance(value, dict):
        return f"return {_inline(value)}\n"
    lines = ["return {"]
    lines.extend(f"  {_key(k)} = {_inline(v)}," for k, v in sorted(value.items()))
    lines.extend(("}", ""))
    return "\n".join(lines)
