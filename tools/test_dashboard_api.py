"""Automated API tests for the Robot-01 web dashboard (run against a live robot).

    set ROBOT_URL=http://192.168.10.16      (Windows)   /  export ROBOT_URL=...  (Linux)
    python -m pytest tools/test_dashboard_api.py -v

The robot must be idle on the floor or on a stand. Tests only use safe commands.
"""
import os
import time

import pytest
import requests

URL = os.environ.get("ROBOT_URL", "http://192.168.4.1").rstrip("/")
T = 5


def get(path, **kw):
    return requests.get(URL + path, timeout=T, **kw)


def cli(cmd):
    r = get("/api/cli", params={"c": cmd})
    assert r.status_code == 200
    return r.text


@pytest.fixture(scope="module", autouse=True)
def robot_online():
    try:
        get("/api/state")
    except requests.RequestException:
        pytest.skip(f"robot not reachable at {URL}")
    yield
    cli("stop")
    cli("ready")


def state():
    r = get("/api/state")
    assert r.status_code == 200
    return r.json()


def test_dashboard_page_loads():
    r = get("/")
    assert r.status_code == 200 and "<html" in r.text.lower()


def test_state_has_all_fields():
    s = state()
    for k in ("fw", "mode", "dL", "dF", "dR", "okL", "okF", "okR", "imu", "x", "y", "head",
              "obst", "avoided", "coll", "temp", "hz", "boots", "brown", "set"):
        assert k in s, k


def test_state_values_in_range():
    s = state()
    for k in ("dL", "dF", "dR"):
        assert 0 <= s[k] <= 8200
    assert 0 <= s["temp"] < 100
    assert s["hz"] == 0 or 30 <= s["hz"] <= 70
    assert 0 < s["set"]["speed"] <= 0.25            # NFR-01 speed limit


def test_sensors_ok():
    s = state()
    assert s["okL"] and s["okF"] and s["okR"] and s["imu"]   # FR-14 self-check passed


def test_state_refreshes():
    a = state()["t"]; time.sleep(1.1); b = state()["t"]
    assert b > a


def test_map_incremental():
    j = get("/api/map", params={"p": 0, "h": 0, "e": 0}).json()
    for k in ("p", "h", "e", "path", "hits", "ev"):
        assert k in j


def test_log_endpoint():
    j = get("/api/log", params={"since": 0}).json()
    assert "next" in j and isinstance(j["lines"], list)


def test_diag_is_list_with_levels():
    d = get("/api/diag").json()
    assert isinstance(d, list) and d
    assert all(x["l"] in ("ok", "info", "warn", "bad") for x in d)


def test_learn_endpoint():
    j = get("/api/learn").json()
    for k in ("on", "speed", "obst", "side", "turnv", "def", "hist"):
        assert k in j


def test_status_command():
    assert len(cli("status")) > 10


def test_unknown_command_gives_help():
    assert cli("no-such-command").strip() != ""


def test_estop_blocks_mission():                      # FR-17 / UC05
    cli("stop")
    assert state()["mode"] in ("STOPPED", "ESTOP")
    cli("mission 0.5")
    time.sleep(0.5)
    assert state()["mode"] in ("STOPPED", "ESTOP")
    cli("ready")
    assert state()["mode"] == "IDLE"


def test_wifi_list_has_no_passwords():                 # NFR-13
    nets = get("/api/wifi/list").json()
    assert isinstance(nets, list) and len(nets) <= 5
    assert all(isinstance(n, str) for n in nets)


def test_set_command_changes_setting():
    old = state()["set"]["obst"]
    cli(f"set obst {old + 10}")
    assert state()["set"]["obst"] == old + 10
    cli(f"set obst {old}")
