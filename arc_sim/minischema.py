"""A small JSON Schema validator for the subset scenarios/schema.json uses.

`jsonschema` is used when it is installed. This fallback exists so that
`./arc` needs only Python 3 and PyYAML on a fresh machine or a Jetson. It
implements: $ref (local definitions), const, enum, type (incl. a list of
types), required, properties, additionalProperties: false, pattern, minimum,
maximum, exclusiveMinimum, minItems and items. Keywords apply only to values
of the type they belong to, as in JSON Schema.
"""
import re

_TYPES = {
    'object': lambda v: isinstance(v, dict),
    'array': lambda v: isinstance(v, list),
    'string': lambda v: isinstance(v, str),
    'boolean': lambda v: isinstance(v, bool),
    'integer': lambda v: isinstance(v, int) and not isinstance(v, bool),
    'number': lambda v: isinstance(v, (int, float)) and not isinstance(v, bool),
}


def validate(value, schema, root=None, where='scenario'):
    """Return a list of 'where: problem' strings; empty means valid."""
    root = root or schema
    if '$ref' in schema:
        name = schema['$ref'].split('/')[-1]
        return validate(value, root['definitions'][name], root, where)
    errors = []
    if 'const' in schema and value != schema['const']:
        return [f'{where}: must be {schema["const"]!r}']
    if 'enum' in schema and value not in schema['enum']:
        return [f'{where}: {value!r} is not one of {schema["enum"]}']
    types = schema.get('type')
    if types is not None:
        types = types if isinstance(types, list) else [types]
        if not any(_TYPES[t](value) for t in types):
            return [f'{where}: expected {" or ".join(types)}, got {type(value).__name__}']
    if isinstance(value, str) and 'pattern' in schema \
            and not re.search(schema['pattern'], value):
        errors.append(f'{where}: {value!r} does not match {schema["pattern"]}')
    if _TYPES['number'](value):
        if 'minimum' in schema and value < schema['minimum']:
            errors.append(f'{where}: {value} is below {schema["minimum"]}')
        if 'maximum' in schema and value > schema['maximum']:
            errors.append(f'{where}: {value} is above {schema["maximum"]}')
        if 'exclusiveMinimum' in schema and value <= schema['exclusiveMinimum']:
            errors.append(f'{where}: {value} must be above {schema["exclusiveMinimum"]}')
    if isinstance(value, dict):
        for key in schema.get('required', ()):
            if key not in value:
                errors.append(f'{where}: missing {key!r}')
        props = schema.get('properties', {})
        for key, item in value.items():
            if key in props:
                errors += validate(item, props[key], root, f'{where}.{key}')
            elif schema.get('additionalProperties') is False and \
                    ('properties' in schema or 'required' in schema):
                errors.append(f'{where}: unknown key {key!r}')
    if isinstance(value, list):
        if len(value) < schema.get('minItems', 0):
            errors.append(f'{where}: needs at least {schema["minItems"]} item(s)')
        if 'items' in schema:
            for i, item in enumerate(value):
                errors += validate(item, schema['items'], root, f'{where}[{i}]')
    return errors
