# sigmf-schema.json

SigMF's JSON Schema, vendored unchanged for `tests/sigmf.rs`:

- URL: https://raw.githubusercontent.com/sigmf/SigMF/main/sigmf-schema.json (fetched 2026-12-26)
- `$id`: https://raw.githubusercontent.com/sigmf/SigMF/v1.2.6/sigmf-schema.json (SigMF v1.2.6)
- SHA-256: 1995bd03cd1486e116c7f72acb46d020ac442d12fa59e4c270d41beed536c79a

`validate.py` checks a metadata file against it with the standard library only: the keywords
this schema uses (type, properties, required, additionalProperties, items, additionalItems,
minItems, maxItems, enum, minimum, maximum, exclusiveMinimum, pattern; `format` is an annotation,
as in jsonschema's default). `pattern` uses Python's `re`, the engine jsonschema (sigmf-python's
validator) uses; the schema's date-time pattern needs its lookahead and back-references.
