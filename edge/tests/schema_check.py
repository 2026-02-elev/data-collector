"""JSON Schema 검사 (시험용). jsonschema가 있으면 그것을, 없으면 (Pi·이 저장소 기본 환경) 이 파일의
작은 검사기를 쓴다. 작은 검사기는 schemas/*.json이 쓰는 키워드만 본다:
type, enum, const, required, properties, additionalProperties(false), items, minItems, maxItems,
minimum, maximum, minLength, oneOf, anyOf, allOf, if/then, format: date-time.
"""
from __future__ import annotations

import datetime as dt
import json
from pathlib import Path

SCHEMAS = Path(__file__).resolve().parents[2] / "schemas"


def load(name: str) -> dict:
    return json.loads((SCHEMAS / f"{name}.schema.json").read_text(encoding="utf-8"))


def errors(instance, schema: dict) -> list[str]:
    try:
        import jsonschema
    except ImportError:
        return list(_validate(instance, schema, "$"))
    v = jsonschema.Draft202012Validator(schema, format_checker=jsonschema.FormatChecker())
    return [f"{'/'.join(map(str, e.path)) or '$'}: {e.message}" for e in v.iter_errors(instance)]


def check(instance, name: str) -> None:
    errs = errors(instance, load(name))
    assert not errs, f"{name}: {errs[:8]}"


_TYPES = {"object": dict, "array": list, "string": str, "boolean": bool, "null": type(None)}


def _is_type(x, t: str) -> bool:
    if t == "integer":
        return isinstance(x, int) and not isinstance(x, bool)
    if t == "number":
        return isinstance(x, (int, float)) and not isinstance(x, bool)
    return isinstance(x, _TYPES[t])


def _validate(x, s: dict, path: str):
    if s is True or s == {}:
        return
    if "type" in s:
        types = s["type"] if isinstance(s["type"], list) else [s["type"]]
        if not any(_is_type(x, t) for t in types):
            yield f"{path}: {x!r} is not of type {types}"
            return
    if "const" in s and x != s["const"]:
        yield f"{path}: {x!r} != const {s['const']!r}"
    if "enum" in s and not any(x == e and type(x) is type(e) or (x is None and e is None) for e in s["enum"]):
        yield f"{path}: {x!r} not in {s['enum']}"
    if isinstance(x, (int, float)) and not isinstance(x, bool):
        if "minimum" in s and x < s["minimum"]:
            yield f"{path}: {x} < minimum {s['minimum']}"
        if "maximum" in s and x > s["maximum"]:
            yield f"{path}: {x} > maximum {s['maximum']}"
    if isinstance(x, str):
        if "minLength" in s and len(x) < s["minLength"]:
            yield f"{path}: shorter than {s['minLength']}"
        if s.get("format") == "date-time":
            try:
                dt.datetime.fromisoformat(x.replace("Z", "+00:00"))
                assert "T" in x
            except (ValueError, AssertionError):
                yield f"{path}: {x!r} is not a date-time"
    if isinstance(x, list):
        if "minItems" in s and len(x) < s["minItems"]:
            yield f"{path}: fewer than {s['minItems']} items"
        if "maxItems" in s and len(x) > s["maxItems"]:
            yield f"{path}: more than {s['maxItems']} items"
        if isinstance(s.get("items"), dict):
            for i, item in enumerate(x):
                yield from _validate(item, s["items"], f"{path}[{i}]")
    if isinstance(x, dict):
        for k in s.get("required", []):
            if k not in x:
                yield f"{path}: missing required {k!r}"
        props = s.get("properties", {})
        for k, v in x.items():
            if k in props:
                yield from _validate(v, props[k], f"{path}.{k}")
            elif s.get("additionalProperties") is False:
                yield f"{path}: additional property {k!r} not allowed"
    if "oneOf" in s:
        ok = sum(1 for sub in s["oneOf"] if not list(_validate(x, sub, path)))
        if ok != 1:
            yield f"{path}: matches {ok} of oneOf"
    if "anyOf" in s and not any(not list(_validate(x, sub, path)) for sub in s["anyOf"]):
        yield f"{path}: matches none of anyOf"
    for sub in s.get("allOf", []):
        if "if" in sub:
            if not list(_validate(x, sub["if"], path)) and "then" in sub:
                yield from _validate(x, sub["then"], path)
        else:
            yield from _validate(x, sub, path)
