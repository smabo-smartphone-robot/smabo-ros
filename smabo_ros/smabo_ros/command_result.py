"""What became of a JSON command that has an id (no ROS here).

/robot/command and /nav/command take an optional "id" (any string not used before).
Their state topics then carry it as ``result``, for the last command with one:

    {"id", "status", "reason"?}

status: accepted (working on it), then succeeded or aborted; or rejected (nothing was
done). The same words as smabo-protocol's commands. Commands without an id work as ever
and leave ``result`` as it was.
"""

from __future__ import annotations

ACCEPTED = "accepted"
SUCCEEDED = "succeeded"
ABORTED = "aborted"
REJECTED = "rejected"


def command_id(cmd: object) -> str | None:
    """The command's id, or None when it has none."""
    got = cmd.get("id") if isinstance(cmd, dict) else None
    return got if isinstance(got, str) and got else None


def result(cid: str, status: str, reason: str = "") -> dict:
    return {"id": cid, "status": status, **({"reason": reason} if reason else {})}
