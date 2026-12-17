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

"""A post process (scoring) that fails must not leave a passing verdict behind."""

from importlib.util import module_from_spec
from importlib.util import spec_from_file_location
import json
from pathlib import Path
from types import ModuleType
from types import SimpleNamespace

import pytest

from driving_log_replayer_v2.result import append_post_process_error

LAUNCH_DIR = Path(__file__).resolve().parents[2] / "launch"


def _load_launch(name: str) -> ModuleType:
    spec = spec_from_file_location(name.replace(".", "_"), LAUNCH_DIR / name)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _passing_line() -> str:
    return json.dumps({"Result": {"Success": True, "Summary": "Passed"}, "Stamp": {}, "Frame": {}})


def test_append_makes_last_line_a_failure(tmp_path: Path) -> None:
    path = tmp_path / "result.jsonl"
    path.write_text(_passing_line() + "\n")
    append_post_process_error(path.as_posix(), ValueError("need at least one array to stack"))
    lines = path.read_text().splitlines()
    assert len(lines) == 2  # noqa: PLR2004
    last = json.loads(lines[-1])
    assert last["Result"]["Success"] is False
    assert last["Result"]["Summary"] == (
        "PostProcessError: ValueError: need at least one array to stack"
    )
    assert last["Frame"] == {}


def test_append_creates_missing_file(tmp_path: Path) -> None:
    path = tmp_path / "out" / "result.jsonl"
    append_post_process_error(path.as_posix(), RuntimeError("boom"))
    assert json.loads(path.read_text())["Result"]["Success"] is False


def test_evaluate_error_is_marked_and_raised_again(tmp_path: Path) -> None:
    post_process = _load_launch("post_process.launch.py")
    path = tmp_path / "result.jsonl"
    path.write_text(_passing_line() + "\n")

    def crash(*_: str) -> None:
        msg = "need at least one array to stack"
        raise ValueError(msg)

    with pytest.raises(ValueError, match="stack"):
        post_process._evaluate_or_mark_failed(path.as_posix(), crash, "a", "b")  # noqa: SLF001
    assert json.loads(path.read_text().splitlines()[-1])["Result"]["Success"] is False


def test_evaluate_success_writes_nothing(tmp_path: Path) -> None:
    post_process = _load_launch("post_process.launch.py")
    path = tmp_path / "result.jsonl"
    path.write_text(_passing_line() + "\n")
    calls: list[tuple[str, ...]] = []
    post_process._evaluate_or_mark_failed(path.as_posix(), lambda *a: calls.append(a), "x")  # noqa: SLF001
    assert calls == [("x",)]
    assert path.read_text() == _passing_line() + "\n"


def test_top_level_launch_fails_on_post_process_error() -> None:
    top = _load_launch("driving_log_replayer_v2.launch.py")
    top.fail_on_post_process_error(SimpleNamespace(returncode=0), None)  # no error
    with pytest.raises(RuntimeError, match="exited with code 1"):
        top.fail_on_post_process_error(SimpleNamespace(returncode=1), None)
