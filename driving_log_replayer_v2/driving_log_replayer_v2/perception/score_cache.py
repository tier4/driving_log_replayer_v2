# Copyright (c) 2026 TIER IV.inc
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# cspell:ignore getpid

"""
Per-frame scoring results computed during the replay (speculative scoring).

Without tracking metrics the expensive part of scoring a frame (matching, frame evaluation,
criteria, markers) depends only on the objects message, the dataset and the configuration
(`runner.compute_frame`). The speculative scorer computes it while the bag is being recorded and
stores it here under the sha256 of (topic, message bytes); the post process looks every deferred
frame up and computes only the misses. A wrong or missing entry is therefore impossible to use
for a different input; the namespace (scenario file, dataset path and the scoring code) makes sure
the cache was written for this run's inputs and code.
"""

from __future__ import annotations

import functools
import hashlib
import os
from pathlib import Path
import pickle
from typing import Any

CACHE_ENV = "DLR2_SCORE_CACHE"
NAMESPACE_FILE = "namespace"

_namespace: str | None = None


def _code_digest() -> str:
    """Digest of the scoring code: this package's perception/criteria code and perception_eval."""
    import perception_eval  # noqa: PLC0415

    package = Path(__file__).resolve().parent.parent
    roots = [
        package / "perception",
        package / "criteria",
        package / "perception_eval_conversions.py",
        package / "post_process",
        Path(perception_eval.__file__).resolve().parent,
    ]
    digest = hashlib.sha256()
    for root in roots:
        files = [root] if root.is_file() else sorted(root.rglob("*.py"))
        for path in files:
            digest.update(path.name.encode())
            digest.update(path.read_bytes())
    return digest.hexdigest()


def configure(scenario_path: str, t4_dataset_path: str) -> str:
    """Set (and return) the namespace of this run's inputs and code."""
    global _namespace  # noqa: PLW0603
    digest = hashlib.sha256()
    digest.update(Path(scenario_path).read_bytes())
    digest.update(str(Path(t4_dataset_path).resolve()).encode())
    digest.update(_code_digest().encode())
    _namespace = digest.hexdigest()
    return _namespace


def cache_dir() -> Path | None:
    value = os.environ.get(CACHE_ENV)
    return Path(value) if value else None


def key(topic: str, data: bytes) -> str:
    return hashlib.sha256(topic.encode() + b"\0" + bytes(data)).hexdigest()


def lazy_data(kwargs: dict) -> bytes | None:
    """Return the message bytes of a deferred frame converted from a LazyMessage (else None)."""
    estimated = kwargs.get("estimated_objects")
    if isinstance(estimated, functools.partial) and len(estimated.args) >= 2:  # noqa: PLR2004
        lazy = estimated.args[1]
        if type(lazy).__name__ == "LazyMessage":
            return lazy.data
    return None


def write_namespace(directory: Path, namespace: str) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    (directory / NAMESPACE_FILE).write_text(namespace)


def store(directory: Path, entry_key: str, value: Any) -> None:
    tmp = directory / f".{entry_key}.{os.getpid()}.tmp"
    tmp.write_bytes(pickle.dumps(value, protocol=pickle.HIGHEST_PROTOCOL))
    tmp.replace(directory / entry_key)  # atomic: a reader sees all of it or nothing


def has(directory: Path, entry_key: str) -> bool:
    return (directory / entry_key).is_file()


def load_all(pending: list, need: dict) -> dict[int, tuple]:
    """
    Return the cached results of the deferred frames by index (the shape of `compute_frame`).

    The markers/criteria part is kept only for the frames that are written as valid (`need`),
    like a fresh computation.
    """
    directory = cache_dir()
    if directory is None or _namespace is None or not directory.is_dir():
        return {}
    try:
        if (directory / NAMESPACE_FILE).read_text() != _namespace:
            return {}
    except OSError:
        return {}
    found: dict[int, tuple] = {}
    for index, (_, kwargs, topic) in enumerate(pending):
        data = lazy_data(kwargs)
        if data is None:
            continue
        path = directory / key(topic, data)
        try:
            frame_name, detection_frame, blob, extra = pickle.loads(path.read_bytes())
        except (OSError, pickle.UnpicklingError, EOFError, ValueError):
            continue
        found[index] = (frame_name, detection_frame, blob, extra if index in need else None)
    return found
