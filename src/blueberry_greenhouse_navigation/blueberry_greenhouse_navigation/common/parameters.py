"""Helpers for declaring and loading ROS node parameters."""

from dataclasses import MISSING, fields


def declare_parameters(node, defaults):
    """Declare a mapping of parameter name to default value.

    Tuple entries ``(default, kind)`` from older code are accepted too; the
    kind is ignored because ROS derives the type from the default value.
    """
    for name, spec in defaults.items():
        default = spec[0] if isinstance(spec, tuple) else spec
        node.declare_parameter(name, default)


def _field_default(field):
    if field.default is not MISSING:
        return field.default
    if field.default_factory is not MISSING:
        return field.default_factory()
    raise ValueError(f'parameter field {field.name} has no default')


def declare_dataclass_parameters(node, dataclass_type):
    """Declare one ROS parameter per initialised dataclass field."""
    for field in fields(dataclass_type):
        if not field.init:
            continue
        node.declare_parameter(field.name, _field_default(field))


def load_dataclass_parameters(node, dataclass_type):
    """Read parameters matching dataclass fields, coercing to default types."""
    values = {}
    for field in fields(dataclass_type):
        if not field.init:
            continue
        default = _field_default(field)
        raw = node.get_parameter(field.name).value
        if isinstance(default, bool):
            raw = bool(raw)
        elif isinstance(default, int):
            raw = int(raw)
        elif isinstance(default, float):
            raw = float(raw)
        elif isinstance(default, str):
            raw = str(raw)
        values[field.name] = raw
    return dataclass_type(**values)
