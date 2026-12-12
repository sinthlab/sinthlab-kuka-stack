"""config_source/build.py: the task settings files in config/ are built from shared sections and each task's own
lines, and --from-config splits them back."""
import importlib.util
import shutil
from pathlib import Path

import pytest
import yaml

BRINGUP = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("config_build", BRINGUP / "config_source" / "build.py")
build = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(build)


@pytest.fixture
def tree(tmp_path):
    """A copy of config/ and config_source/ to edit."""
    shutil.copytree(build.CONFIG, tmp_path / "config")
    shutil.copytree(build.SOURCE, tmp_path / "config_source", ignore=shutil.ignore_patterns("*.py", "__pycache__"))
    return tmp_path / "config_source", tmp_path / "config"


def _task_texts(config):
    return {p.stem: build.strip_header(p.read_text()) for p in build.config_tasks(config)}


def test_config_is_what_config_source_builds():
    assert build.check() == [], "run python3 sinthlab_bringup/config_source/build.py (see its docstring)"


def test_every_task_file_has_a_source_and_the_header():
    tasks = {p.stem for p in build.config_tasks()}
    assert tasks == {p.stem for p in build.task_sources()}
    assert tasks >= {"free_move", "reach_map", "move_horizontal", "move_vertical", "move_rails", "move_free",
                     "colour_rule", "n_choice", "forage", "maze_gen"}
    for p in build.config_tasks():
        assert p.read_text().startswith(build.HEADER), p.name
    for name in build.NOT_TASKS:
        assert (build.CONFIG / name).is_file(), name


def test_splitting_the_files_and_building_them_again_gives_them_back():
    texts = _task_texts(build.CONFIG)
    shared, sources = build.split(texts)
    sections = build.read_shared(shared)
    for task, text in texts.items():
        assert build.expand(task, sources[task], sections) == text, task


def test_a_shared_section_is_the_same_in_every_task_that_has_it_so_there_are_no_variants():
    shared = build.read_shared((build.SOURCE / build.SHARED).read_text())
    names = [n.split("..")[0] for n in shared]
    assert len(names) == len(set(names))
    for text in shared.values():
        assert len(text.splitlines()) >= build.MIN_LINES


def test_a_hand_edit_in_config_is_caught(tree):
    source, config = tree
    p = config / "forage.yaml"
    p.write_text(p.read_text().replace("height_m: 0.88", "height_m: 0.90"))
    problems = build.check(source, config)
    assert len(problems) == 1 and "config/forage.yaml is not what config_source/ builds" in problems[0]


def test_editing_a_shared_section_changes_every_task(tree):
    source, config = tree
    s = source / build.SHARED
    s.write_text(s.read_text().replace("height_m: 0.88", "height_m: 0.90"))
    changed = build.write_config(source, config)
    assert {p.name for p in changed} == {p.name for p in build.config_tasks(config)}
    for p in build.config_tasks(config):
        assert yaml.safe_load(p.read_text())["/**"]["ros__parameters"]["floor"]["height_m"] == 0.90
    assert build.check(source, config) == []


def test_one_task_keeping_its_own_value_moves_the_line_out_of_the_shared_section(tree):
    """--from-config after one task's file is edited: no section comes in two versions, so the floor's lines move
    into each task's own file and the others keep 0.88."""
    source, config = tree
    p = config / "forage.yaml"
    p.write_text(p.read_text().replace("height_m: 0.88", "height_m: 0.90"))
    build.from_config(source, config)
    assert build.check(source, config) == []
    assert "height_m: 0.90" in (source / "forage.yaml").read_text()
    assert "height_m: 0.88" in (source / "maze_gen.yaml").read_text()
    assert "height_m" not in (source / build.SHARED).read_text()
    for q in build.config_tasks(config):
        floor = yaml.safe_load(q.read_text())["/**"]["ros__parameters"]["floor"]["height_m"]
        assert floor == (0.90 if q.stem == "forage" else 0.88), q.name


def test_a_new_task_file_is_taken_in_by_from_config(tree):
    source, config = tree
    (config / "new_task.yaml").write_text(build.strip_header((config / "forage.yaml").read_text())
                                          .replace('experiment: "forage"', 'experiment: "new_task"'))
    assert any("new_task.yaml has no source" in p for p in build.check(source, config))
    build.from_config(source, config)
    assert build.check(source, config) == []
    assert (config / "new_task.yaml").read_text().startswith(build.HEADER)
    assert "# @shared floor..quiet_ramp" in (source / "new_task.yaml").read_text()


def test_used_by_lists_are_kept_up_to_date(tree):
    source, config = tree
    s = source / build.SHARED
    s.write_text(s.read_text().replace("# @section haptic.enabled..max_pct  (used by move_horizontal, move_rails, "
                                       "move_vertical)", "# @section haptic.enabled..max_pct"))
    assert any("used-by list is out of date" in p for p in build.check(source, config))
    build.write_config(source, config)
    assert build.check(source, config) == []


def test_mistakes_in_the_sources_are_reported(tree):
    source, config = tree
    t = source / "forage.yaml"
    t.write_text(t.read_text().replace("    # @shared visual_cue\n", "    # @shared nsp_sink\n"))
    assert "no shared section nsp_sink" in build.check(source, config)[0]
    t.write_text(t.read_text().replace("    # @shared nsp_sink\n", "      # @shared visual_cue\n"))
    assert "indented 6 spaces, its keys 4" in build.check(source, config)[0]
    s = source / build.SHARED
    s.write_text(s.read_text() + "\n# @section unused_one\n    unused: 1  # nothing\n# @end\n")
    t.write_text(t.read_text().replace("      # @shared visual_cue\n", "    # @shared visual_cue\n"))
    assert "no task uses section(s) unused_one" in build.check(source, config)[0]
    with pytest.raises(build.BuildError, match="no # @end"):
        build.read_shared("# @section a\n    a: 1\n")
    with pytest.raises(build.BuildError, match="not a `key:` line"):
        build.split({"a": "/**:\n  ros__parameters:\n    x:\n      - 1\n", "b": "/**:\n"})
