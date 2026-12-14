"""Local transport rehearsal using the production parser, Governor and endpoint."""

import json
import os
from pathlib import Path
import pty
import tempfile
import select
import socket
from threading import Event, Thread
from time import monotonic, sleep
import tty

from colony.navigation import WHEEL_RADIUS_M, observation_band, resource_colour
from colony.relocalization import BorderSearch
from colony.host import Governor, run_transport, serve_connection
from colony.protocol import MAX_FRAME, PacketStream
from colony.supervision import Endpoint


class Actuators:
    def __init__(self):
        self.held = False

    def hold(self):
        self.held = True

    def drive(self, command):
        self.held = False


def sample(time):
    return dict(time_s=time, wheel_rad=[0, 0], rack_m=0, sonar_m=.4, rgb=[180, 180, 180],
                line_offset_m=None, line_dark_fraction=0, gyro_rad_s=[0, 0, 0], accel_m_s2=[0, 0, 9.81],
                jaw_measured_rad=[-.3, .3], rack_stowed=True)


def serial_loopback():
    """Exercise the actual pySerial host path through a macOS pseudo-terminal."""
    governor = Governor(mission="y-first", supervised=True)
    endpoint = Endpoint(Actuators(), "y-first", recovery="in-place")
    closing = Event()
    master, slave = pty.openpty()
    tty.setraw(slave)
    worker = Thread(target=run_transport,
                    args=(governor, None, os.ttyname(slave), 115200, closing, None), daemon=True)
    worker.start()
    pending = bytearray()

    def exchange(seq, time):
        data = sample(time)
        frame = json.dumps(endpoint.packet(seq, data), separators=(",", ":")).encode("ascii") + b"\n"
        os.write(master, frame)
        deadline = monotonic() + 1
        while b"\n" not in pending:
            readable, _, _ = select.select([master], [], [], max(0, deadline - monotonic()))
            if not readable:
                raise TimeoutError("The serial rehearsal did not receive a reply.")
            pending.extend(os.read(master, 2048))
        line, _, rest = pending.partition(b"\n")
        pending[:] = rest
        reply = json.loads(line)
        endpoint.supervise(reply, seq, data)
        return reply["action"]

    try:
        # An openpty slave is also held locally, so an early write can be queued.
        # Give pySerial time to configure the slave before entering the exchange.
        sleep(.1)
        assert exchange(1, 1.0) == "idle" and governor.start()
        assert exchange(2, 1.032) == "start" and endpoint.state == "running"
        assert exchange(3, 1.064) == "idle"
        governor.stop()
        assert exchange(4, 1.096) == "stop" and endpoint.state == "stopped" and endpoint.devices.held
        assert exchange(5, 1.128) == "stop"
    finally:
        closing.set()
        os.close(master)
        worker.join(2)
        os.close(slave)
    return True


def check_colours():
    readings = [([10, 150, 15], "STABLE"), ([155, 140, 10], "ALERT"), ([160, 85, 10], "CRISIS"),
                ([160, 15, 14], "CRITICAL"), ([12, 12, 12], "COLLAPSE")]
    for rgb, state in readings:
        assert observation_band(rgb, card_present=True) == state
    assert observation_band([12, 12, 12]) is None
    assert observation_band([140, 140, 140], card_present=True) is None
    assert resource_colour(readings[1][0]) == "Energy"
    assert resource_colour(readings[3][0]) == "Materials"
    assert resource_colour([12, 12, 12]) is None
    return True


def check_checkpoint():
    with tempfile.TemporaryDirectory() as directory:
        checkpoint = Path(directory) / "onboard.json"
        progress = dict(territory_known="ALERT", sources_seen={"D2": "WATER"}, source_observed={"D2": 15},
                        source_status={"D2": "identified"}, failed_observation=None,
                        bins={"FARM": ["WATER"]}, buildings={"FARM": 1}, deliveries=3, stability_visits=1)
        state = dict(placement="y-first", duration=360, epoch=1, observed_at=30,
                     uncertain_cargo=False, progress=progress)
        checkpoint.write_text(json.dumps(state))
        for time, expected in ((360, None), (362, "The match is over.")):
            device = Actuators()
            endpoint = Endpoint(device, "y-first", match_duration=360, checkpoint=checkpoint, interrupted=True)
            endpoint.still_since = time - .2
            data = sample(time)
            assert endpoint.state == "stopped" and endpoint.epoch == 1
            assert endpoint.report["deliveries_inferred"] == 3 and endpoint.observed_at == 30
            assert endpoint.resume_blocker(data) == expected
            endpoint.supervise(dict(v=1, kind="command", seq=1, action="start", boot=endpoint.boot), 1, data)
            assert endpoint.state == "stopped"
        checkpoint.write_text('{"epoch":')
        endpoint = Endpoint(Actuators(), "y-first", match_duration=360, checkpoint=checkpoint, interrupted=True)
        assert endpoint.state == "stopped" and endpoint.resume_blocker(sample(370)).startswith("No usable")
    return True


def check_unknown_position():
    endpoint = Endpoint(Actuators(), "y-first", match_duration=360)
    endpoint.state = "running"
    endpoint.report = dict(estimate_m=[.1, .2], heading_deg=90, station="Industry",
                           position_reference="Colony stripe", deliveries_inferred=1)
    endpoint.stop("Maintenance")
    report = endpoint.packet(1, sample(10))["supervision"]["report"]
    assert report["estimate_m"] is None and report["station"] is None
    assert "heading_deg" not in report and "position_reference" not in report
    assert report["quality"] == "Position unknown" and report["deliveries_inferred"] == 1
    endpoint.epoch = 0
    endpoint.mission = object()
    endpoint.still_since = 9
    data = sample(10)
    assert endpoint.ready_to_resume(data)
    assert not endpoint.packet(2, data)["supervision"]["can_locate"]
    endpoint.supervise(dict(v=1, kind="command", seq=1, action="resume", boot=endpoint.boot,
                            locate=True), 1, data)
    assert endpoint.state == "stopped" and endpoint.search is None
    for reading in (None, True, False):
        search = BorderSearch("y-first")
        search.heading = 0.
        search.enter("locate_border", 0)
        for i in range(240):
            packet = dict(sample(i * .032), wheel_rad=[-i * .001 / WHEEL_RADIUS_M] * 2,
                          line_offset_m=0., rear_border_dark=reading)
            report = search.step(packet)
            assert report["estimate_m"] is None and report["rack_m"] == 0
            if search.phase == "fault":
                assert report["wheel_rad_s"] == [0, 0]
                break
        else:
            raise AssertionError("Expected bounded border recovery stop")
    return True


def link():
    governor = Governor(mission="y-first", supervised=True)
    endpoint = Endpoint(Actuators(), "y-first", recovery="in-place")
    results = {"card_and_resource_contexts": check_colours(), "checkpoint_restart_and_expiry": check_checkpoint()}
    results["missing_or_obscured_border_stops"] = check_unknown_position()
    governor.disconnected("Radio absent before first Start")
    assert governor.mode == "idle" and not governor.start()
    results["prestart_retry_stays_disarmed"] = True
    endpoint_socket, host_socket = socket.socketpair()
    failures = []

    def serve():
        try:
            serve_connection(governor, host_socket, Event(), None)
        except (OSError, EOFError, ValueError) as error:
            failures.append(str(error))
            governor.disconnected(str(error))

    with endpoint_socket, host_socket:
        thread = Thread(target=serve)
        thread.start()
        stream = PacketStream(endpoint_socket)
        endpoint.exchange(stream, 1, sample(1.0))
        assert governor.start()
        endpoint.exchange(stream, 2, sample(1.032))
        assert endpoint.state == "running"
        results["explicit_start"] = True
        try:
            endpoint.exchange(stream, 2, sample(1.064))
        except TimeoutError:
            pass
        thread.join(1)
        assert endpoint.state == "stopped" and endpoint.devices.held and failures == ["Stale telemetry sequence"]
        results["duplicate_telemetry_stopped"] = True

    def reply(seq, action, boot=None):
        return dict(v=1, kind="command", seq=seq, action=action, boot=endpoint.boot if boot is None else boot)

    restarted = Governor(mission="y-first", supervised=True)
    for seq in range(3, 11):
        data = sample(1.032 + (seq - 2) * .032)
        endpoint.supervise(restarted.respond(endpoint.packet(seq, data)), seq, data)
    assert endpoint.state == "stopped" and not restarted.start()
    results["new_governor_requires_resume"] = True
    assert restarted.resume()
    data = sample(1.32)
    endpoint.supervise(restarted.respond(endpoint.packet(11, data)), 11, data)
    assert endpoint.state == "running" and endpoint.epoch == 1.032
    results["resume_preserves_clock"] = True

    for label, invalid in (
        ("truncated_reply", b'{"v":1'),
        ("invalid_json", b'bad\n'),
        ("stale_reply", b'{"v":1,"kind":"command","seq":11,"action":"idle"}\n'),
        ("no_reply", b""),
    ):
        endpoint.state = "running"
        endpoint.devices.held = False
        robot_socket, peer_socket = socket.socketpair()
        with robot_socket, peer_socket:
            if invalid:
                peer_socket.sendall(invalid)
            before = monotonic()
            try:
                endpoint.exchange(PacketStream(robot_socket), 12, sample(1.352))
            except (ValueError, TimeoutError):
                pass
            assert endpoint.state == "stopped" and endpoint.devices.held
            results[label] = round(monotonic() - before, 4)

    boot = Endpoint(Actuators(), "y-first")
    try:
        boot.supervise(reply(1, "start"), 1, sample(0))
    except ValueError:
        results["old_boot_command_rejected"] = boot.state == "idle"
    assert results["old_boot_command_rejected"]
    endpoint.state = "stopped"
    endpoint.still_since = 1.4
    endpoint.match_duration = 360
    data = sample(endpoint.epoch + endpoint.match_duration + .2)
    assert endpoint.resume_blocker(data) == "The match is over."
    endpoint.supervise(reply(13, "resume"), 13, data)
    assert endpoint.state == "stopped"
    results["expired_match_resume_rejected"] = True
    endpoint.match_duration = None
    endpoint.recovery = "return"
    endpoint.cargo_at_stop = "Water"
    assert endpoint.resume_blocker(data) == "Cargo needs reconciliation before return recovery."
    results["uncertain_return_cargo_blocks_resume"] = True
    endpoint.report.update(
        mission="standard match", phase="confirm_drop_line", estimate_m=[.233456789, .199999999],
        heading_deg=179.6754321987, x_allowance_m=.01512345678, detected="Materials", collected="Materials",
        target_station="INDUSTRY", destination="INDUSTRY", quality="Stripe referenced / x by odometry",
        turn=dict(phase="face_habitat", settled=True, target_deg=179.987654321, requested_deg=179.765432189,
                  achieved_deg=178.765432189, encoder_deg=178.765432189, error_deg=1.0123456789),
        deposits={"D1": ["MATERIAL", "identified", 305.2], "D2": ["WATER", "no usable return", 310.3],
                  "D3": ["ENERGY", "possible occupancy", 320.1]},
        ingredients={"HABITAT": {"WATER": 1}, "FARM": {"WATER": 1}, "RECYCLING": {"MATERIAL": 1}},
        decision="Industrie recipe needs MATERIAL", failed_observation_s=325.1,
        territory_known="CRITICAL", territory_observed_at_s=305.238098765, deliveries_inferred=65,
        infrastructure_inferred=dict(FARM=10, INDUSTRY=6, RECYCLING=14, HABITAT=5))
    packet = endpoint.packet(14, data)
    results["supervised_match_frame_bytes"] = len(json.dumps(packet, separators=(",", ":")).encode("ascii")) + 1
    assert results["supervised_match_frame_bytes"] <= MAX_FRAME
    results["pyserial_pseudoterminal_start_stop"] = serial_loopback()
    return dict(case="link", checks=results, **{"pass": True})
