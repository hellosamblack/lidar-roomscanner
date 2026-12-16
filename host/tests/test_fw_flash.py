"""fw_flash's choice of machine and its refusal to flash blind (issue #232)."""
import hashlib

import pytest
from tools import pi_bridge

from roomscan.mcp_server import tools_build as tb

GOOD = "Found 1 stlink programmers\n  chipid:     0x484\n"
NONE = "Found 0 stlink programmers\n"
DONE = "Flash written and verified! jolly good!"


@pytest.fixture
def rig(monkeypatch, tmp_path):
    """Fake both transports; `probe` sets what each side's st-info prints."""
    fw = tmp_path / "fw.bin"
    fw.write_bytes(b"firmware")
    state = {"local": NONE, "bridge": GOOD, "flash": DONE, "sha": None, "calls": []}

    def side(where):
        def run(tool, args, timeout):
            state["calls"].append((where, tool))
            out = state[where] if tool == "st-info" else state["flash"]
            return {"ok": True, "stdout": out, "stderr": ""}
        return run

    monkeypatch.setattr(tb, "_stlink_local", side("local"))
    monkeypatch.setattr(tb, "_stlink_bridge", side("bridge"))
    monkeypatch.setattr(tb, "rel", str)
    monkeypatch.setattr(pi_bridge, "_scp", lambda *a, **k: {"ok": True})
    monkeypatch.setattr(pi_bridge, "ssh_run", lambda *a, **k: {
        "ok": True, "stdout": state["sha"] or hashlib.sha256(fw.read_bytes()).hexdigest()})
    state["fw"] = str(fw)
    return state


def flashed(state):
    return [w for w, tool in state["calls"] if tool == "st-flash"]


def test_auto_falls_back_to_the_bridge_when_no_local_programmer(rig):
    r = tb.fw_flash(rig["fw"])
    assert r["ok"] and r["verified"] and r["via"] == "bridge"
    assert flashed(rig) == ["bridge"]


def test_auto_prefers_a_local_programmer(rig):
    rig["local"] = GOOD
    assert tb.fw_flash(rig["fw"])["via"] == "local"
    assert flashed(rig) == ["local"]


def test_unpowered_board_is_not_flashed(rig):
    rig["bridge"] = GOOD.replace("0x484", "0x000")
    r = tb.fw_flash(rig["fw"])
    assert not r["ok"] and "power" in r["error"]
    assert flashed(rig) == []


def test_corrupt_copy_is_not_flashed(rig):
    rig["sha"] = "0" * 64
    assert not tb.fw_flash(rig["fw"])["ok"]
    assert flashed(rig) == []


def test_unverified_write_is_not_ok(rig):
    rig["flash"] = "something else"
    assert not tb.fw_flash(rig["fw"])["ok"]


def test_missing_binary_fails_before_touching_the_board(rig):
    assert not tb.fw_flash("/nonexistent.bin")["ok"]
    assert rig["calls"] == []


def test_payload_ships_everything_install_sh_copies():
    """install.sh runs under `set -e`: a missing file would abort a first boot."""
    src = tb.REPO / "pi-bridge/payload/usr/local/lib/stlink-h5"
    for name in ("st-flash", "st-info"):
        data = (src / name).read_bytes()
        assert data.startswith(b"\x7fELF") and f"{tb.BRIDGE_STLINK}/chips".encode() in data
    assert list((src / "chips").glob("*.chip")) and (src / "LICENSE").is_file()
    text = (tb.REPO / "pi-bridge/payload/install.sh").read_text()
    assert 'chips/"*.chip ' in text and "    install_stlink_h5\n" in text
