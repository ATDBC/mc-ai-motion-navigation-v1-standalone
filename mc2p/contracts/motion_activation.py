"""Immutable value checks shared by ordinary motion contracts."""
from __future__ import annotations

from collections.abc import MutableMapping, MutableSequence, MutableSet
from dataclasses import fields, is_dataclass
from enum import Enum
from functools import lru_cache
import math
import sys
from types import MemberDescriptorType, UnionType
from typing import get_args, get_origin, get_type_hints

from mc2p.contracts.action_v1 import MovementTickWindowV1
from mc2p.contracts.common import ContractViolation


def require_immutable_graph(value: object) -> None:
    """Reject mutable containers even when hidden inside a frozen dataclass.

    MappingProxyType is rejected too: its backing mapping can still change.
    Arbitrary owner/port objects are not serializable preparation data.
    """
    active: set[int] = set()
    checked: set[int] = set()
    # Class layout is shared by all instances encountered in this traversal.
    # Keep this local: a later validation must inspect the class layout again.
    layouts = {}

    def visit(node: object) -> None:
        if node is None or type(node) in (str, bytes, bool, int):
            return
        if type(node) is float:
            if not math.isfinite(node):
                raise ContractViolation("immutable graph contains a nonfinite number")
            return
        if (type(node) not in (tuple, frozenset)
                and isinstance(node, (MutableSequence, MutableMapping, MutableSet, list, dict, set, bytearray))):
            raise ContractViolation("immutable graph cannot contain mutable container storage or subclasses")
        if isinstance(node, Enum):
            kind = type(node)
            module = sys.modules.get(kind.__module__)
            if (not kind.__module__.startswith("mc2p.") or module is None
                    or vars(module).get(kind.__name__) is not kind):
                raise ContractViolation("immutable graph accepts only project-defined enum members")
            # Standard Enum members have these interpreter-owned entries. A
            # project enum is a trusted constant, not an arbitrary data carrier.
            storage = vars(node)
            if (set(storage) != {"_value_", "_name_", "__objclass__", "_sort_order_"}
                    or storage["__objclass__"] is not kind
                    or type(storage["_name_"]) is not str
                    or type(storage["_sort_order_"]) is not int
                    or storage["_sort_order_"] < 0
                    or kind.__members__.get(storage["_name_"]) is not node):
                raise ContractViolation("project enum contains nonstandard member storage")
            if any(base.__dict__.get("__slots__", ())
                   or any(type(item) is MemberDescriptorType for item in vars(base).values())
                   for base in kind.__mro__):
                raise ContractViolation("project enum cannot contain additional instance slots")
            if type(node.value) not in (str, bytes, bool, int, float, type(None)):
                raise ContractViolation("project enum value must be an ordinary immutable scalar")
            visit(node.value)
            return
        identity = id(node)
        if identity in active:
            raise ContractViolation("immutable graph contains a cycle")
        if identity in checked:
            return
        active.add(identity)
        if type(node) in (tuple, frozenset):
            for item in node:
                visit(item)
        elif is_dataclass(node) and not isinstance(node, type):
            if not node.__dataclass_params__.frozen:
                raise ContractViolation("immutable graph contains an unfrozen dataclass")
            if hasattr(node, "__dict__"):
                raise ContractViolation("immutable graph dataclasses cannot have a writable instance dictionary")
            # The preparation schema declares no opaque scalar/value bases.
            # Only object and explicitly frozen dataclass layers are allowed;
            # C-level container storage is not visible as Python slot fields.
            for base in type(node).__mro__:
                if base is object:
                    continue
                parameters = vars(base).get("__dataclass_params__")
                if parameters is None or not parameters.frozen:
                    raise ContractViolation("immutable graph dataclass has an undeclared or unfrozen storage base")
            kind = type(node)
            layout = layouts.get(kind)
            if layout is None:
                names = tuple(field.name for field in fields(node))
                declared = set(names)
                descriptors = []
                for base in kind.__mro__:
                    for name, descriptor in vars(base).items():
                        if type(descriptor) is MemberDescriptorType:
                            descriptors.append((name, descriptor))
                layout = (names, declared, tuple(descriptors))
                layouts[kind] = layout
            names, declared, descriptors = layout
            stored_fields = {}
            for name, descriptor in descriptors:
                # Inspect actual descriptors, including mangled private
                # slots and a base slot shadowed by a subclass field.
                if name not in declared:
                    raise ContractViolation("immutable graph dataclass contains a nonfield instance slot")
                try:
                    stored = descriptor.__get__(node, kind)
                except AttributeError:
                    continue  # An unset shadowed base slot holds no object.
                visit(stored)
                stored_fields[name] = stored
            for name in names:
                item = getattr(node, name)
                if name not in stored_fields or item is not stored_fields[name]:
                    visit(item)
        else:
            raise ContractViolation("immutable graph contains a mutable or opaque object")
        active.remove(identity)
        checked.add(identity)

    visit(value)


def _matches(value: object, annotation: object) -> bool:
    if annotation is object:
        return True
    origin = get_origin(annotation)
    args = get_args(annotation)
    if origin is UnionType:
        return any(_matches(value, item) for item in args)
    if origin is tuple:
        if type(value) is not tuple:
            return False
        if len(args) == 2 and args[1] is Ellipsis:
            return all(_matches(item, args[0]) for item in value)
        return len(value) == len(args) and all(_matches(item, kind) for item, kind in zip(value, args))
    if origin is frozenset:
        return (type(value) is frozenset and len(args) == 1
                and all(_matches(item, args[0]) for item in value))
    if annotation is float:
        return type(value) in (int, float)
    return type(value) is annotation


@lru_cache(maxsize=256)
def _contract_type_hints(kind: type):
    return tuple(get_type_hints(kind).items())


def validate_frozen_value(value: object) -> None:
    """Shared constructor validation, never a hot-path query operation."""
    require_immutable_graph(value)
    for name, kind in _contract_type_hints(type(value)):
        if not _matches(getattr(value, name), kind):
            raise ContractViolation(f"{name} must match its declared contract type")
