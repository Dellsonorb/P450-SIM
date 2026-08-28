"""Small atomic evidence writers used before and during a trial."""

from __future__ import annotations

import json
import os
import pathlib
import tempfile
from typing import Any


def _fsync_directory(path: pathlib.Path) -> None:
    descriptor = os.open(str(path), os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def atomic_write_json(path: pathlib.Path, payload: Any, *,
                      overwrite: bool = True) -> pathlib.Path:
    """Write canonical JSON through a same-directory durable rename/link."""
    target = pathlib.Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    body = (json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) +
            "\n").encode("utf-8")
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{target.name}.tmp-", dir=str(target.parent))
    temporary = pathlib.Path(temporary_name)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(body)
            stream.flush()
            os.fsync(stream.fileno())
        os.chmod(temporary, 0o644)
        if overwrite:
            os.replace(str(temporary), str(target))
        else:
            os.link(str(temporary), str(target))
            temporary.unlink()
        _fsync_directory(target.parent)
        return target
    except BaseException:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass
        raise
