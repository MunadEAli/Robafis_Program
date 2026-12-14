"""Offline acceptance checks. No serial devices are opened and no run history is changed."""

import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "bench_compare"))
import launcher
import megapi
import usb_mission
import delivery_usb


class BenchBoard:
    """Bench transport test double with explicit capability and stop acknowledgement."""

    def __init__(self, correct=True, compatible=True, fault=None):
        self.correct = correct
        self.compatible = compatible
        self.fault = fault
        self.commands = []
        self.pending = []
        self.stream = False
        self.active = None
        self.port = "offline board"

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def reset_input_buffer(self):
        self.pending.clear()

    def write(self, data):
        key = data.decode().strip()
        self.commands.append(key)
        if key == "?":
            self.pending += ["COLONY_BENCH,2,5,S2_LEFT,FjB,140,700,1"] if self.compatible else [
                "# VER,0.2.0,hw_robot,build", "j gripper line-up"]
        elif key == "n":
            self.stream = not self.stream
            self.pending += ["line follower live " + ("ON" if self.stream else "OFF") + " (port 5)"]
        elif key in ("F", "j", "B"):
            self.active = key
            if self.fault == "malformed":
                self.pending += ["T,invalid,-255,-248,0"]
            elif key == "j":
                self.pending += ["R,STOPPED,LEFT_EYE_ON_LINE,700,110,590,0,0,0,-260,-250,0.0", "A4_TIME_UP"]
            else:
                self.pending += ["T,700,-255,-248,0"]
        elif key == "s":
            self.active = None
            if self.fault != "unconfirmed":
                self.pending += ["# all motors off"]
        else:
            raise AssertionError(key)

    def collect(self, seconds, *, transcript=None):
        rows, self.pending = self.pending, []
        if self.active and self.fault == "disconnect":
            if transcript is not None:
                transcript.append("E,200,-140,-140,0,-10,-10,0,20,20,0")
            raise OSError("USB disconnected")
        if self.stream:
            rows.append("N,500,1," + ("0" if self.correct else "1"))
        if transcript is not None:
            transcript.extend(rows)
        return rows


def check_bench_controls():
    cases = (
        ("straight", BenchBoard(), "RUN", "F", None),
        ("line", BenchBoard(), "RUN", "j", None),
        ("direct", BenchBoard(), "RUN", "B", None),
        ("line", BenchBoard(compatible=False), "RUN", None, "does not advertise"),
        ("line", BenchBoard(correct=False), "RUN", None, "Reposition"),
        ("straight", BenchBoard(), "", None, "Trial cancelled"),
        ("straight", BenchBoard(fault="malformed"), "RUN", "F", "Malformed MegaPi trial result"),
        ("straight", BenchBoard(fault="unconfirmed"), "RUN", "F", "STOP was sent"),
        ("straight", BenchBoard(fault="disconnect"), "RUN", "F", "USB disconnected"),
    )
    for task, board, answer, key, error in cases:
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(launcher, "RESULTS", Path(directory)),
            patch.object(megapi, "connection", return_value=board),
            patch.object(megapi, "collect", BenchBoard.collect),
            patch("builtins.input", side_effect=[answer, ""]),
        ):
            try:
                launcher.trial(task, "real")
            except (OSError, ValueError) as exc:
                assert error and error in str(exc), (error, str(exc))
                failed, = (Path(directory) / "failed").glob("*.json")
                record = json.loads(failed.read_text())
                assert error in record["error"] and record["trace"]
                assert not list(Path(directory).glob("*-real.json"))
            else:
                assert error is None
                record, = Path(directory).glob(f"*-{task}-real.json")
                saved = json.loads(record.read_text())
                assert saved["outcome"] == "timed stop" and min(saved["left"], saved["right"]) > 0
            assert set(board.commands) & {"F", "j", "B", "g", "f"} == ({key} if key else set())
            assert board.active is None and not board.stream

def check_images(tmp):
    harness = launcher.BENCH / "tests/usb_endpoint"
    verifier = tmp / "endpoint-test"
    subprocess.run(
        [
            "/usr/bin/clang++",
            "-std=c++17",
            "-I",
            str(harness),
            "-I",
            str(launcher.BENCH / "include"),
            "-I",
            str(launcher.BENCH / "src"),
            str(harness / "check.cpp"),
            "-o",
            str(verifier),
        ],
        check=True,
    )
    subprocess.run([str(verifier)], check=True)
    manifest = json.loads((launcher.BENCH / "firmware/manifest.json").read_text())
    for name in ("hw_robot", "usb_delivery", "hw_team"):
        record = manifest["images"][name]
        for relative, expected in {
            **record["sources"], f"firmware/{name}.hex": record["sha256"]
        }.items():
            assert hashlib.sha256((launcher.BENCH / relative).read_bytes()).hexdigest() == expected, relative
        command = usb_mission.firmware_command(launcher.BENCH, name, "unused")
        tool, _, conf = command[:3]
        # AVRDUDE's dryrun programmer stores the image in RAM and verifies it.
        subprocess.run(
            [tool, "-C", conf, "-p", "atmega2560", "-c", "dryrun", "-U", command[-1]],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )


class MissionPort:
    """Replay Webots sensor frames through the production USB host routine."""

    def __init__(self, frames, drop):
        self.frames = iter(frames[1:])
        self.first = frames[0]
        self.drop = drop
        self.pending = []
        self.commands = []
        self.armed = False

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def reset_input_buffer(self):
        self.pending.clear()

    def write(self, data):
        key = data.decode().strip()
        self.commands.append(key)
        if key == "?":
            self.pending.append(usb_mission.IDENTITY)
        elif key.startswith("INIT "):
            self.pending.append("READY")
        elif key.startswith("REF "):
            self.pending.append("REFERENCED")
        elif key == "ARM":
            self.armed = True
            self.pending.append("ARMED")
        elif key == "!":
            self.armed = False
            self.pending.append("STOPPED")

    def readline(self):
        if self.pending:
            line = self.pending.pop(0)
        elif self.armed:
            if self.drop and any(s.startswith("D ") for s in self.commands):
                return b"WATCHDOG_STOP\n"
            line = next(self.frames)
        else:
            fields = self.first.split(",")
            fields[12] = "0"
            line = ",".join(fields)
        return (line + "\n").encode()


def check_mission_transport(tmp, fixture):
    p = fixture["profile"]
    initial = usb_mission.telemetry(fixture["frames"][0])
    # Cached telemetry and ambiguous colour cannot advance a grasp.
    drive = usb_mission.MissionDrive(p, initial, [490, 420], 0)
    drive.mission.enter("grasp", 0)
    row = dict(initial, jaw_state=3, colour_kind=2, colour_status=1)
    for i in range(1, 21):
        action, _ = drive.update(dict(row, tick=initial["tick"] + i * 40))
        assert action["phase"] == "grasp"
    row.update(tick=initial["tick"] + 840, colour_seq=initial["colour_seq"] + 1, colour_status=2)
    assert drive.colour(row) == "Unknown"
    row.update(jaw_state=0)
    try:
        drive.update(row)
    except ValueError as exc:
        assert "unknown jaw" in str(exc)
    else:
        raise AssertionError("A lost reference was accepted")
    profile = tmp / "profile.json"
    # Only the fake transport accepts an explicitly commissioned replay copy.
    profile.write_text(json.dumps(dict(fixture["profile"],simulation_only=False,route_and_retention_verified=True)))
    for drop in (False, True):
        port = MissionPort(fixture["frames"], drop)
        with (
            patch.object(usb_mission, "PROFILE", profile),
            patch.object(megapi, "choose_port", return_value="offline"),
            patch.object(usb_mission.serial, "Serial", return_value=port),
            patch.object(usb_mission.time, "sleep"),
            patch("builtins.input", side_effect=["RUN", "offline fixture"]),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            if drop:
                try:
                    usb_mission.run(tmp, launcher.load_profile())
                except ValueError as exc:
                    assert "WATCHDOG_STOP" in str(exc)
                else:
                    raise AssertionError("Lost link did not abort the mission")
            else:
                usb_mission.run(tmp, launcher.load_profile())
        assert port.commands[-1] == "!" and not port.armed
        latest = sorted((tmp / "logs/delivery").glob("*.jsonl"))[-1]
        rows = [json.loads(line) for line in latest.read_text().splitlines()]
        assert rows[-1]["event"] == ("interrupted" if drop else "empty gripper observed")


def main():
    with tempfile.TemporaryDirectory(prefix="offline-bench-") as directory:
        check_images(Path(directory))
        with contextlib.redirect_stdout(io.StringIO()):
            check_bench_controls()
    print(
        "PASS  Firmware images, on-board stop/watchdog, USB bench commands and recorded reports",
        flush=True,
    )
    for task in ("direct", "straight", "line"):
        r = launcher.simulated(task, fast=True)
        assert r["ms"] == 700 and min(r["left"], r["right"]) > 0
        assert len(r["trace"]) == 141 and (task != "line" or 0 <= r["edge_pct"] <= 100)
        print(
            f"PASS  {task}: {r['left']}/{r['right']} ticks, stationary offset {r['offset_mm']:+.1f} mm",
            flush=True,
        )
    with tempfile.TemporaryDirectory(prefix="mission-replay-") as directory:
        tmp = Path(directory)
        replay = tmp / "frames.json"
        with patch.dict(os.environ, COLONY_USB_REPLAY=str(replay)):
            delivery_usb.run(("nominal",))
        check_mission_transport(tmp, json.loads(replay.read_text()))
        print("PASS  USB mission handshake, controls, release, link loss and stop", flush=True)
    delivery_usb.run(("shifted", "empty", "wrong-colour"))


if __name__ == "__main__":
    main()
