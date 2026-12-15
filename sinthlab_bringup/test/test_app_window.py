"""The dashboard's own window (experiment_ctrl_gui/app_window.py, server.py --open): which browser, one window per
dashboard over restarts, and which dashboard a page belongs to (/api/server, /icon.svg).

    python3 -m pytest sinthlab_bringup/test
"""
import json
import os
import queue
import subprocess
import sys
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

import pytest

GUI = Path(__file__).resolve().parents[2] / "experiment_ctrl_gui"
sys.path.insert(0, str(GUI))

import app_window  # noqa: E402
import server  # noqa: E402

URL = "http://localhost:8081"


@pytest.fixture
def fake_browser(tmp_path, monkeypatch):
    """A browser that writes down what it was asked to open."""
    exe, asked = tmp_path / "browser", tmp_path / "asked"
    exe.write_text(f'#!/bin/sh\necho "$@" > "{asked}.part" && mv "{asked}.part" "{asked}"\n')
    exe.chmod(0o755)
    monkeypatch.setenv("KUKA_BROWSER", str(exe))
    return asked


def _wait_for(path):
    for _ in range(100):
        if path.exists():
            return path.read_text().strip()
        threading.Event().wait(0.05)
    raise AssertionError("the browser was not started")


def test_edge_on_windows_is_found_from_wsl(tmp_path, monkeypatch):
    monkeypatch.delenv("KUKA_BROWSER", raising=False)
    edge = tmp_path / "msedge.exe"
    edge.touch()
    monkeypatch.setattr(app_window, "EDGE_ON_WINDOWS", (str(tmp_path / "absent.exe"), str(edge)))
    assert app_window.browser() == str(edge)


def test_the_window_is_an_app_window(fake_browser):
    assert app_window.open_window(URL)
    assert _wait_for(fake_browser) == f"--app={URL}"


def test_no_browser_says_where_to_go(monkeypatch, capsys):
    monkeypatch.setenv("KUKA_BROWSER", "no-such-browser")
    assert not app_window.open_window(URL)
    app = SimpleNamespace(window_open=threading.Event())
    monkeypatch.setattr(server, "WINDOW_BACK_SEC", 0)
    server.open_when_needed(app, URL)
    assert URL in capsys.readouterr().out


def test_a_window_left_open_is_used_again(fake_browser, capsys):
    app = SimpleNamespace(window_open=threading.Event())
    app.window_open.set()
    server.open_when_needed(app, URL)
    assert "already open" in capsys.readouterr().out and not fake_browser.exists()


def test_open_is_off_unless_asked_for(monkeypatch):
    monkeypatch.delenv("KUKA_OPEN", raising=False)
    assert not server.parse_args([]).open and server.parse_args(["--open"]).open
    monkeypatch.setenv("KUKA_OPEN", "1")                 # as kuka.sh sets it
    assert server.parse_args([]).open and not server.parse_args(["--no-open"]).open


def test_kuka_open_refuses_when_no_dashboard_runs():
    env = {**os.environ, "KUKA_BROWSER": "no-such-browser"}
    p = subprocess.run([sys.executable, str(GUI / "app_window.py"), "http://localhost:1"], env=env,
                       capture_output=True, text=True, timeout=20)
    assert p.returncode == 1 and "No dashboard is running" in p.stderr


@pytest.fixture
def serve():
    running = []

    def start(**target):
        app = SimpleNamespace(server={"id": "x", "target": "", "branch": "", "data": "", **target},
                              window_open=threading.Event(), subscribe=queue.Queue, unsubscribe=lambda q: None,
                              state=lambda: {})
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(app))
        httpd.daemon_threads = True
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        running.append(httpd)
        return app, f"http://127.0.0.1:{httpd.server_address[1]}"
    yield start
    for httpd in running:
        httpd.shutdown()
        httpd.server_close()


def _get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.read()


def test_the_test_dashboard_has_its_own_icon(serve):
    _, main = serve(target="main", branch="main")
    _, test = serve(target="test", branch="feature")
    _, bare = serve()                                     # server.py started by hand
    own, other = (GUI / "static" / "icon.svg").read_bytes(), (GUI / "static" / "icon-test.svg").read_bytes()
    assert own != other
    assert _get(main + "/icon.svg") == own == _get(bare + "/icon.svg") and _get(test + "/icon.svg") == other
    assert json.loads(_get(test + "/api/server"))["branch"] == "feature"


@pytest.mark.parametrize("path, counts", [("/api/events?window=1", True), ("/api/events", False)])
def test_only_an_app_window_counts_as_the_window(serve, path, counts):
    app, url = serve()
    with urllib.request.urlopen(url + path, timeout=5) as r:
        assert r.readline().startswith(b"retry:")
    assert app.window_open.is_set() is counts
