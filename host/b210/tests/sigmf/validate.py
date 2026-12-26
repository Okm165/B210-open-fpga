# SPDX-License-Identifier: GPL-3.0-or-later
"""Validate a SigMF metadata file against a JSON Schema (SOURCE.md): standard library only.

    python3 -I validate.py SCHEMA META     # exit 0 valid, 1 with one line per error
"""
import json
import re
import sys

TYPES = {"object": dict, "array": list, "string": str, "boolean": bool, "null": type(None)}
KNOWN = {"$schema", "$id", "!comment", "title", "description", "default", "examples", "format", "type",
         "properties", "required", "additionalProperties", "items", "additionalItems", "minItems",
         "maxItems", "enum", "minimum", "maximum", "exclusiveMinimum", "pattern"}


def is_type(v, t):
    if t == "integer":
        return isinstance(v, int) and not isinstance(v, bool) or isinstance(v, float) and v.is_integer()
    if t == "number":
        return isinstance(v, (int, float)) and not isinstance(v, bool)
    return isinstance(v, TYPES[t])


def check(schema, v, at, errors):
    unknown = set(schema) - KNOWN
    if unknown:
        raise SystemExit(f"validate.py: keywords {sorted(unknown)} at {at} are not implemented")
    if "type" in schema:
        ts = schema["type"] if isinstance(schema["type"], list) else [schema["type"]]
        if not any(is_type(v, t) for t in ts):
            errors.append(f"{at}: {v!r} is not of type {schema['type']}")
            return
    if "enum" in schema and v not in schema["enum"]:
        errors.append(f"{at}: {v!r} not one of {schema['enum']}")
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        if "minimum" in schema and v < schema["minimum"]:
            errors.append(f"{at}: {v} < minimum {schema['minimum']}")
        if "maximum" in schema and v > schema["maximum"]:
            errors.append(f"{at}: {v} > maximum {schema['maximum']}")
        if "exclusiveMinimum" in schema and v <= schema["exclusiveMinimum"]:
            errors.append(f"{at}: {v} <= exclusiveMinimum {schema['exclusiveMinimum']}")
    if isinstance(v, str) and "pattern" in schema and not re.search(schema["pattern"], v):
        errors.append(f"{at}: {v!r} does not match {schema['pattern']!r}")
    if isinstance(v, dict):
        props = schema.get("properties", {})
        for k in schema.get("required", []):
            if k not in v:
                errors.append(f"{at}: {k!r} is required")
        for k, x in v.items():
            if k in props:
                check(props[k], x, f"{at}.{k}", errors)
            elif schema.get("additionalProperties") is False:
                errors.append(f"{at}: {k!r} is not allowed")
            elif isinstance(schema.get("additionalProperties"), dict):
                check(schema["additionalProperties"], x, f"{at}.{k}", errors)
    if isinstance(v, list):
        if "minItems" in schema and len(v) < schema["minItems"]:
            errors.append(f"{at}: fewer than {schema['minItems']} items")
        if "maxItems" in schema and len(v) > schema["maxItems"]:
            errors.append(f"{at}: more than {schema['maxItems']} items")
        items = schema.get("items")
        if isinstance(items, dict):
            for i, x in enumerate(v):
                check(items, x, f"{at}[{i}]", errors)
        elif isinstance(items, list):
            for i, x in enumerate(v):
                if i < len(items):
                    check(items[i], x, f"{at}[{i}]", errors)
                elif isinstance(schema.get("additionalItems"), dict):
                    check(schema["additionalItems"], x, f"{at}[{i}]", errors)


def main():
    schema = json.load(open(sys.argv[1]))
    meta = json.load(open(sys.argv[2]))
    errors = []
    check(schema, meta, "$", errors)
    for e in errors:
        print(e)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
