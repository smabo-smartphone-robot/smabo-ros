"""Messages <-> plain values ({field: value}, as they look in JSON)."""

from __future__ import annotations

from copy import deepcopy

from rosidl_runtime_py import message_to_ordereddict, set_message_fields


def values(msg) -> dict:
    return message_to_ordereddict(msg)


def message(cls, fields: dict):
    """A ``cls`` with these fields; those left out keep their default."""
    msg = cls()
    set_message_fields(msg, deepcopy(fields))   # it changes what it is given
    return msg
