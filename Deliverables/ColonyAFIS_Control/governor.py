"""Laptop operator interface for ColonyAFIS."""
import argparse
from collections import deque
from contextlib import nullcontext
import math
from pathlib import Path
import os
from runpy import run_path
from threading import Event, Thread
import time
import tkinter as tk
from tkinter import messagebox, ttk

from colony.arena import LINE_Y, SOURCES, STATIONS, STATION_Y
from colony.host import Governor, run_transport
from colony.protocol import PORT, SAMPLE_MAX_AGE


STATION_LABELS = {"OBSERVATION": "Obs. Env.", "RECYCLING": "Recyclage", "INDUSTRY": "Industrie",
                  "FARM": "Ferme", "HABITAT": "Habitat"}
RESOURCE_LABELS = {"WATER": "Eau", "MATERIAL": "Matériaux", "ENERGY": "Énergie"}
TERRITORY_COLOURS = {"STABLE": "Green", "ALERT": "Yellow", "CRISIS": "Orange",
                     "CRITICAL": "Red", "COLLAPSE": "Black"}
RULES = Path(os.environ.get("ROBAFIS_ROOT", Path(__file__).resolve().parents[2])) / "robafis/core/rules.py"
RECIPES = run_path(str(RULES))["RECIPES"] if RULES.is_file() else {}


def station_label(name):
    return STATION_LABELS.get(name, name or "Unassigned")


def match_details(command):
    elapsed = command.get("elapsed_s", 0)
    deposits = command.get("deposits") or {}
    lines = []
    for name in ("D1", "D2", "D3"):
        resource, evidence, stamp = deposits.get(name, (None, "unvisited", None))
        if name == command.get("candidate") and command.get("object_seen") and evidence == "unvisited":
            evidence = "sonar return"
        age = f" · {max(0, elapsed - stamp):.1f} s ago" if stamp is not None else ""
        lines.append(f"{name}   {RESOURCE_LABELS.get(resource, resource or 'Unknown')} · {evidence}{age}")
    ingredients = command.get("ingredients") or {}
    buildings = command.get("infrastructure_inferred") or {}
    lines.append("")
    for name in ("HABITAT", "FARM", "INDUSTRY", "RECYCLING"):
        recipe = RECIPES.get(name)
        contents = ingredients.get(name, {})
        count = buildings.get(name)
        lines.append(f"{station_label(name)}    " + (f"{count} built (inferred)" if count is not None else "Builds unavailable"))
        if recipe:
            required = ", ".join(f"{total} × {RESOURCE_LABELS[kind]}" for kind, total in recipe.items())
            pending = ", ".join(f"{max(0, total - contents.get(kind, 0))} × {RESOURCE_LABELS[kind]}"
                                for kind, total in recipe.items() if contents.get(kind, 0) < total)
            lines.append(f"Recipe   {required}")
            if command.get("ingredients") is not None:
                deposited = ", ".join(f"{total} × {RESOURCE_LABELS[kind]}" for kind, total in contents.items())
                lines.append(f"Inferred at station   {deposited or 'None'}")
                lines.append(f"Still needed   {pending or 'Recipe filled'}")
    return "\n".join(lines)


PHASE_ACTION = {
    "locate_settle": "Position unknown · calibrating the stationary gyro",
    "locate_check_line": "Checking alignment along the colony stripe",
    "locate_face_home_entry": "Turning into the colony to begin the scan",
    "locate_face_home": "Turning into the colony for re-entry",
    "locate_reverse_to_line": "Backing up to the colony stripe",
    "locate_face_lane": "Aligning with the stripe",
    "locate_confirm_lane": "Confirming the stripe before resuming the match",
    "locate_stripe": "Looking for both edges of the stripe",
    "locate_scan_depth": "Moving to the row of printed station markings",
    "locate_face_panel": "Turning to read the station",
    "locate_border": "Backing parallel to the colony stripe to read the printed outer border",
    "rejoin_border_line": "Reacquiring the colony stripe before resuming the match",
    "leave_border": "Outer border detected · driving back toward the colony centre",
    "locate_panel": "Scanning station colours and borders with the rack stowed",
    "locate_return_lane": "Station identified · moving to the re-entry corridor",
    "locate_face_stripe": "Turning toward the shared area",
    "locate_back_up": "Preparing to reacquire the stripe",
    "located": "Position recovered",
    "ready": "Waiting for Start",
    "settle": "Measuring stationary gyro bias",
    "staging": "Driving inside the colony to the verified lane entry",
    "face_lane": "Pivoting toward the boundary stripe",
    "seek_stripe": "Driving along y and looking for both edges of the stripe",
    "centre_axle": "Moving the axle to the measured stripe centre",
    "lane": "Approaching the stripe with the downward line sensor",
    "face_source": "Aligning along the stripe with the gripper facing the deposits",
    "stage_source": "Positioning beside the selected deposit",
    "exit_observation": "Returning to the safe turn corridor",
    "confirm_source_line": "Checking for a stable stripe reading",
    "scan": "Scanning for the leading and trailing edges at the resource deposit",
    "align": "Positioning the gripper using the measured sonar profile",
    "extend": "Extending the rack after the reach check",
    "colour": "Reading the resource colour at the gripper",
    "grasp": "Closing the jaws to attempt pickup",
    "retract": "Retracting the rack with jaws closed",
    "verify_grip": "Checking whether Water is still visible in the jaws",
    "carry": "Moving along the stripe to the mapped building coordinate",
    "face_habitat": "Pivoting with the rack retracted toward the building",
    "confirm_drop_line": "Rechecking the stripe and gripper reach",
    "extend_drop": "Extending toward the estimated building position",
    "release": "Opening the jaws over the mapped building",
    "stow": "Retracting and checking the gripper colour after release",
    "observe_approach": "Moving to environmental observation",
    "observe_extend": "Reading the environmental indicator",
    "observe_stow": "Retracting from environmental observation",
    "transit_source": "Travelling along the stripe with the gripper toward the colony",
    "carry_colony": "Carrying the cube along the stripe toward the destination",
    "position_loaded_pivot": "Moving the loaded gripper to the selected turn point",
    "position_unloaded_pivot": "Moving to a clear turn point after a rejected deposit",
    "abort_pickup": "Pickup checks failed. Stowing the empty gripper before retrying",
    "hold": "Sequence complete",
    "fault": "Stopped after a navigation check failed",
}


class ArenaView(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, height=245, background="#f8fafb", highlightthickness=0)
        self.path = deque(maxlen=220)
        self.command = {}
        self.bind("<Configure>", lambda _: self.redraw())

    def update_pose(self, command, *, clear=False):
        self.command = command
        if clear or command.get("quality") == "Position unknown" or command.get("phase") == "locate_settle":
            self.path.clear()
        if command.get("estimate_m"):
            side = -1 if (command.get("frame_side") or "").startswith("south") else 1
            x, y = command["estimate_m"]
            point = (side * x, side * y)
            if not self.path or math.dist(point, self.path[-1]) >= .004:
                self.path.append(point)
        self.redraw()

    def redraw(self):
        self.delete("all")
        width, height = self.winfo_width(), max(self.winfo_height(), 1)
        scale = max(1, min((width - 36) / 1.30, (height - 34) / 1.10))

        def pixel(x, y):
            return width / 2 + x * scale, height / 2 - y * scale

        def rectangle(x, y, half_x, half_y, **style):
            return self.create_rectangle(*pixel(x - half_x, y + half_y), *pixel(x + half_x, y - half_y), **style)

        rectangle(0, 0, .65, .55, fill="#ffffff", outline="#334155", width=2)
        side = -1 if (self.command.get("frame_side") or "").startswith("south") else 1
        aim = self.command.get("target_station")
        for mirror in (1, -1):
            rectangle(0, mirror * .375, .65, .175, fill="#e5e9ed", outline="#334155")
            self.create_line(*pixel(-.65, mirror * LINE_Y), *pixel(.65, mirror * LINE_Y), fill="#253445", width=3)
            for name, x in STATIONS.items():
                target = name == aim and mirror == side
                rectangle(mirror * x, mirror * STATION_Y, .075, .075,
                          outline="#007783" if target else "#64748b", fill="#ccf4ed" if target else "#f8fafb",
                          width=3 if target else 1)
                label = station_label(name)
                self.create_text(*pixel(mirror * x, mirror * STATION_Y), text=label, fill="#172635", font=("Helvetica", 9))
        for number, x in enumerate(SOURCES, 1):
            name = f"D{number if side == 1 else 4 - number}"
            target = name == aim
            rectangle(x, 0, .10, .10, outline="#007783" if target else "#64748b",
                      fill="#ccf4ed" if target else "#f0f3f6", width=3 if target else 1)
            self.create_text(*pixel(x, 0), text=name, fill="#172635")
        if len(self.path) > 1:
            self.create_line(*(coordinate for point in self.path for coordinate in pixel(*point)),
                             fill="#2880a8", width=2)
        if self.command.get("estimate_m"):
            x, y = (side * value for value in self.command["estimate_m"])
            heading = math.radians(self.command.get("heading_deg", 0)) + (math.pi if side == -1 else 0)
            px, py = pixel(x, y)
            allowance = (self.command.get("x_allowance_m") or 0) * scale
            self.create_line(px - allowance, py, px + allowance, py, fill="#172635", width=2)
            self.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#125da6", outline="white")
            self.create_line(px, py, px + 18 * math.cos(heading), py - 18 * math.sin(heading),
                             fill="#125da6", width=3, arrow="last")


def show(governor, closing, endpoint, *, simulation):
    window = tk.Tk()
    window.title("ColonyAFIS Governor")
    window.minsize(780, 680)
    window.geometry("860x740")
    panel = ttk.Frame(window, padding=16)
    panel.pack(fill="both", expand=True)
    ttk.Label(panel, text="ColonyAFIS Governor", font=("Helvetica", 22, "bold")).pack(anchor="w")
    ttk.Label(panel, text=endpoint).pack(anchor="w", pady=(1, 10))
    state, details, check, technical, works, clock, safety = (tk.StringVar(window) for _ in range(7))
    ttk.Label(panel, textvariable=clock, anchor="w").pack(anchor="w")
    ttk.Label(panel, textvariable=state, font=("Helvetica", 15, "bold")).pack(anchor="w")
    controls = ttk.Frame(panel)
    controls.pack(anchor="w", pady=(8, 5))

    def start_run():
        try:
            if governor.start():
                view.update_pose({}, clear=True)
                check.set("")
            else:
                check.set("Wait for a fresh Idle reading before starting.")
        except (OSError, ValueError, SyntaxError) as error:
            check.set(f"Could not start. Check the setup or navigation code. {error}")

    start = ttk.Button(controls, text="Start", command=start_run)
    start.pack(side="left", padx=(0, 8))
    tk.Button(controls, text="Emergency stop", fg="#aa1926", command=governor.stop).pack(side="left")
    if governor.supervised:
        def resume_run(locate=False):
            status, _ = governor.current()
            if not status.supervision:
                return
            south = (status.sample.get("start_profile") or "").startswith("south")
            side, edge = ("south", "east") if south else ("north", "west")
            survey = (f"For y-first placement, the axle midpoint is 390 mm from the {edge} edge and 145 mm inside the {side} outer edge."
                      if status.sample.get("start_profile") in ("y-first", "south-y-first") else
                      "Use the surveyed location for the selected starting profile.")
            placement = (f"Confirm the robot is in its agreed colony placement with the rack stowed. {survey}"
                         if status.supervision["recovery"] == "return" else
                         "Confirm the robot has stayed in place since the stop.")
            if locate:
                placement = ("Use an empty robot with the rack stowed. For a grey-side return, face the shared area. "
                             "Place it roughly square to the stripe, with the forward line sensor 20–65 mm "
                             "inside the stripe on grey. For an authorized on-stripe recovery, align the axle along the stripe with the rack toward your colony. Use the clear central part of the field, from "
                             "170 mm left to 270 mm right of centre when viewing your colony north-up "
                             "(rotate for south). Confirm the scan, turn and return path is clear of previously delivered cubes and traffic.")
            if locate and status.supervision.get("locate_mode") == "border":
                placement = ("Confirm an authorized return, empty gripper and stowed rack. With your colony "
                             "north-up, use the clear gap between Recycling and Industry, axle 34–38 cm left "
                             "of centre (rotate for south). Face the shared area with the forward sensor "
                             "2–6.5 cm inside grey. Confirm the turn and the section of stripe toward "
                             "the near outer edge are clear.")
            if messagebox.askyesno("Find position" if locate else "Resume robot", placement, parent=window) and not governor.resume(placement_confirmed=True, locate=locate):
                check.set("Resume blocked. Check link freshness, motion, rack and cargo.")

        resume = ttk.Button(controls, text="Resume", command=resume_run)
        resume.pack(side="left", padx=(8, 0))
        locate_button = ttk.Button(controls, text="Find position & resume", command=lambda: resume_run(True))
        locate_button.pack(side="left", padx=(8, 0))

        def begin_maintenance():
            if messagebox.askyesno("Begin maintenance", "Can the maintainer at the field confirm the robot is stationary?",
                                   parent=window):
                governor.begin_maintenance()

        maintenance = ttk.Button(controls, text="Log maintenance", command=begin_maintenance)
        maintenance.pack(side="left", padx=(8, 0))
    if simulation:
        reset = ttk.Button(controls, text="Reset simulation", command=governor.reset_simulation)
        reset.pack(side="left", padx=(8, 0))
    ttk.Label(panel, textvariable=safety, wraplength=725).pack(anchor="w")
    ttk.Label(panel, textvariable=check, wraplength=725).pack(anchor="w", pady=(2, 5))

    tabs = ttk.Notebook(panel)
    tabs.pack(fill="both", expand=True)
    mission = ttk.Frame(tabs, padding=10)
    sensors = ttk.Frame(tabs, padding=12)
    tabs.add(mission, text="Mission")
    construction = ttk.Frame(tabs, padding=12)
    tabs.add(construction, text="Deposits and construction")
    tabs.add(sensors, text="Sensors and actuators")
    ttk.Label(construction, textvariable=works, justify="left").pack(anchor="w")
    ttk.Label(mission, textvariable=details, justify="left", wraplength=720).pack(anchor="w")
    view = ArenaView(mission)
    view.pack(fill="both", expand=True, pady=(8, 4))
    ttk.Label(mission, text="Estimated axle, heading and recent path", foreground="#42536a").pack(anchor="w")
    events = tk.Listbox(mission, height=5, highlightthickness=0, takefocus=False)
    events.pack(fill="x", pady=(5, 0))
    ttk.Label(sensors, textvariable=technical, justify="left", font=("Menlo", 12)).pack(anchor="w")
    last_status = None
    last_events = ()

    def refresh():
        nonlocal last_status, last_events
        status, mode = governor.current()
        history = governor.event_history()
        if history != last_events:
            events.delete(0, "end")
            for seconds, event in history:
                events.insert("end", f"{seconds:6.2f} s    {event}")
            events.see("end")
            last_events = history
        age = time.monotonic() - status.at
        fresh = status.sample is not None and age < SAMPLE_MAX_AGE
        requested, sent, acknowledged, stationary, outage = governor.safety_state()
        command = status.command or {}
        supervision = status.supervision or {}
        duration = supervision.get("duration_s")
        elapsed = command.get("elapsed_s", 0)
        scenario = command.get("mission") or ("Standard match" if duration else "Awaiting mission" if governor.supervised
                                               else "Water to Habitat" if governor.mission else "Engineering")
        side = command.get("frame_side") or (status.sample or {}).get("start_profile")
        side = "South" if (side or "").startswith("south") else "North" if side else "Side unavailable"
        clock.set(f"{scenario.capitalize()} · {side} · {elapsed:.1f} s elapsed"
                  + (f" · {max(0, duration - elapsed):.1f} s remaining" if duration is not None else "")
                  + (" · last robot clock sample" if not fresh else " · robot clock"))
        if requested is not None or mode == "stop" or status.robot_state == "stopped":
            signals = ["Stop requested locally" if requested is not None else "Motion inhibited by Governor"]
            if fresh:
                if acknowledged is not None:
                    signals.append("endpoint acknowledged")
                elif sent is not None:
                    signals.append("sent · awaiting acknowledgment")
                if stationary is not None:
                    signals.append("stationary from sensors")
            else:
                signals.append("robot offline · motion unconfirmed")
            if outage is not None:
                signals.append(f"outage {max(0, time.monotonic() - outage):.1f} s")
            maintenance_time = governor.maintenance_time()
            if maintenance_time is not None:
                signals.append(f"maintenance {maintenance_time:.1f} host s")
            safety.set(" · ".join(signals))
        else:
            safety.set("Low battery reported by endpoint" if fresh and status.sample.get("low_power") else "")
        if fresh:
            works.set(match_details(command))
        placement_agrees = not governor.supervised or not fresh or status.sample.get("start_profile") == governor.mission
        start.configure(state="normal" if placement_agrees and status.ready_at(time.monotonic()) and mode == "idle"
                        else "disabled")
        if governor.supervised:
            ready = governor.can_resume(status, time.monotonic())
            resume.configure(state="normal" if ready else "disabled")
            locate_button.configure(state="normal" if ready and supervision.get("can_locate") else "disabled")
            maintenance.configure(state="normal" if requested is not None and mode == "stop" else "disabled")
        if simulation:
            reset.configure(state="normal" if fresh and mode != "reset" else "disabled")
        if fresh:
            command, sample = status.command, status.sample
            age_ms = round(age * 1000)
            state.set(f"{status.link}    ·    {status.robot_state.capitalize()}    ·    Telemetry {age_ms} ms old")
            if status is not last_status:
                action = status.fault_reason or PHASE_ACTION.get(status.phase, status.phase.capitalize())
                if not placement_agrees:
                    action = "Governor and robot placement mismatch. Check launch settings."
                elif mode == "idle" and not sample.get("rack_stowed", True):
                    action = "Waiting for the rack to stow before Start"
                if mode == "stop" and not status.fault_reason:
                    action = "Waiting for robot stop confirmation" if status.robot_state == "running" else "Stopped"
                supervision = status.supervision
                if supervision and status.robot_state == "stopped":
                    still = "stationary from sensor samples" if supervision["stationary"] else "settling"
                    recovery = ("Return to the surveyed pose before Resume"
                                if supervision["recovery"] == "return" else "Leave the robot in place for Resume")
                    if supervision.get("can_locate"):
                        recovery = "Use Resume for surveyed placement or Find position for a clear recovery corridor"
                    action = f"{action} · {still} · {supervision.get('resume_blocker') or recovery}"
                elapsed = command.get("elapsed_s", 0)
                colour = command.get("detected") or "Unknown"
                colour = {"Water": "Blue · Water", "Materials": "Red · Materials",
                          "Energy": "Yellow · Energy"}.get(colour, colour)
                territory = command.get("territory_known")
                card = TERRITORY_COLOURS.get(territory)
                observed = command.get("territory_observed_at_s")
                failed = command.get("failed_observation_s")
                environment = (f"{card} · {territory.title()}" if card and observed is not None else territory or "Unknown")
                if observed is not None:
                    environment += f" · Obs. Env. · {max(0, elapsed - observed):.1f} s ago"
                elif territory and duration:
                    initial = supervision.get("initial_stability")
                    environment += " · supplied at setup"
                    if initial is not None:
                        environment += f" ({initial})"
                if failed is not None:
                    environment += f" · unreadable visit {max(0, elapsed - failed):.1f} s ago"
                carried = command.get("collected") or "Unconfirmed"
                if command.get("released"):
                    carried = "Released (inferred)"
                candidate = command.get("candidate") or "Unassigned"
                hit = "Return observed" if command.get("object_seen") else "No candidate yet"
                position = command.get("estimate_m")
                side = -1 if (command.get("frame_side") or "").startswith("south") else 1
                field_heading = (command.get("heading_deg", 0) + (180 if side == -1 else 0) + 180) % 360 - 180
                pose = (f"Axle x {side * position[0]:+.3f} m, y {side * position[1]:+.3f} m, heading {field_heading:+.1f}°"
                        if position else "Axle pose unavailable")
                details.set(
                    f"{elapsed:.1f} s   ·   {command.get('mission', 'ColonyAFIS').capitalize()}   ·   {action}\n"
                    f"Nearest mapped station  {command.get('station') or 'Uncertain'}    ·    Target  {command.get('target_station') or '—'}"
                    f"    ·    Destination  {station_label(command.get('destination'))}\n"
                    f"Requested  {command.get('requested_resource', '—')}    ·    {hit} ({candidate})    ·    Colour  {colour}"
                    f"    ·    Carrying  {carried}\n"
                    f"{pose}    ·    {command.get('quality', 'Waiting for estimate')}\n"
                    f"Territory  {environment}"
                    + (f"\nDecision  {command['decision']}" if command.get("decision") else "")
                    + (f"\nPosition reference  {command['position_reference']}" if command.get("position_reference") else "")
                    + (" · Estimated dwell  " + ", ".join(f"{name} {value:.1f}/20 s"
                       for name, value in command["dwell"].items()) if command.get("dwell") else "")
                    + (f"    ·    Deliveries inferred {command['deliveries_inferred']}"
                       if "deliveries_inferred" in command else "")
                    + ("\nBuilds inferred  " + ", ".join(f"{name.title()} {count}" for name, count in
                         command["infrastructure_inferred"].items()) if "infrastructure_inferred" in command else "")
                    + (f"    ·    Robot {supervision['boot']} / {supervision['firmware']}"
                       if supervision else "")
                )
                technical.set(format_sensors(sample, command if mode == "drive" or supervision and status.robot_state == "running" else {
                    key: value for key, value in command.items()
                    if key not in ("wheel_rad_s", "rack_m", "jaw_rad")
                }))
                view.update_pose(command, clear=status.phase == "ready" and not supervision.get("power_recovery"))
                last_status = status
        else:
            state.set(status.link if status.sample is None else "Telemetry stale · motion status unconfirmed")
            details.set("Press Play in Webots and wait for Idle." if simulation and not history
                        else "Last map estimate only. Before maintenance, request emergency stop and verify the robot is stationary at the field.")
            works.set("Last robot report · link unavailable\n\n" + match_details(command)
                      if command else "Awaiting fresh telemetry.")
            technical.set("Waiting for live sensor readings.")
        window.after(60, refresh)

    def close():
        governor.stop()
        closing.set()
        window.destroy()

    window.protocol("WM_DELETE_WINDOW", close)
    refresh()
    window.mainloop()


def format_sensors(sample, command):
    def scalar(value, *, factor=1, unit=""):
        return "—" if value is None else f"{value * factor:+.3f} {unit}".rstrip()

    def vector(values):
        return "—" if values is None else " / ".join(f"{value:+.3f}" for value in values)

    turn = command.get("turn") or {}
    direction = command.get("motion_m_s", 0)
    return "\n".join((
        "MEASURED",
        f"Line offset            {scalar(sample['line_offset_m'], factor=1000, unit='mm')}",
        f"Line dark fraction     {scalar(sample.get('line_dark_fraction'), factor=100, unit='%')}",
        f"Left / right encoder   {vector(sample['wheel_rad'])} rad (device origin)",
        f"Gyro x / y / z         {vector(sample['gyro_rad_s'])} rad/s",
        f"Accel x / y / z        {vector(sample['accel_m_s2'])} m/s²",
        f"Right sonar            {scalar(sample['sonar_m'], factor=100, unit='cm')}",
        f"Colour sensor RGB      {sample['rgb']} ({'Obs. Env. scan' if command.get('phase', '').startswith('observe') else 'gripper'})",
        f"Card band coverage     {scalar(sample.get('card_colour_coverage'), factor=100, unit='%')}",
        f"Battery                {scalar(sample.get('battery_v'), unit='V') if sample.get('battery_v') is not None else 'unavailable'}",
        f"Rack extension         {scalar(sample['rack_m'], factor=1000, unit='mm')}",
        f"Left / right jaw       {vector(sample.get('jaw_measured_rad'))} rad",
        "",
        "ESTIMATED",
        f"Left / right travel    {vector(command.get('wheel_m'))} m from Start",
        f"Along-stripe x margin  {scalar(command.get('x_allowance_m'), factor=1000, unit='mm')}",
        f"Travel direction       {'forward' if direction > .003 else 'reverse' if direction < -.003 else 'stationary'}",
        f"Gyro z bias            {scalar(command.get('yaw_bias_rad_s'), unit='rad/s')}",
        f"Apparent sonar width   {scalar(command.get('apparent_width_m'), factor=1000, unit='mm')}",
        f"Turn by gyro           {scalar(turn.get('achieved_deg'), unit='°')}",
        f"Turn by encoders       {scalar(turn.get('encoder_deg'), unit='°')}",
        f"Remaining turn error   {scalar(turn.get('error_deg'), unit='°')}",
        "",
        "COMMANDED",
        f"Target heading         {scalar(turn.get('target_deg'), unit='°')}",
        f"Wheel velocities       {vector(command.get('wheel_rad_s'))} rad/s",
        f"Rack target            {scalar(command.get('rack_m'), factor=1000, unit='mm')}",
        f"Jaw target             {scalar(command.get('jaw_rad'), unit='rad (symmetric)')}",
    ))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", help="Paired robot's Bluetooth serial device")
    parser.add_argument("--baud", type=int, help="Serial baud rate specified by the robot firmware")
    parser.add_argument("--record", type=Path, help="Write one JSON line per sensor/command exchange to a new file")
    parser.add_argument("--self-test", choices=["y-first", "west", "observation", "south", "south-y-first"],
                        help="Run the official Water-to-Habitat self-test with this placement")
    parser.add_argument("--supervised", action="store_true", help="Connect to a robot-side mission controller")
    parser.add_argument("--port", type=int, default=PORT, help="Loopback port for a generated Webots rehearsal")
    options = parser.parse_args()
    if bool(options.serial) != bool(options.baud and options.baud > 0):
        parser.error("Supply both --serial and a positive --baud for a physical serial adapter.")
    endpoint = f"Serial · {options.serial}" if options.serial else f"Webots · 127.0.0.1:{options.port}"
    if options.supervised:
        endpoint += f"  ·  Placement {options.self_test or 'y-first'}"
    elif options.self_test:
        endpoint += f"  ·  Water to Habitat ({options.self_test})"
    endpoint += "  ·  Robot supervision" if options.supervised else "  ·  Engineering"
    governor = Governor(reload_navigation=options.serial is None and not options.supervised,
                        mission=options.self_test or ("y-first" if options.supervised else None),
                        supervised=options.supervised)
    closing = Event()
    with (options.record.open("x", buffering=1) if options.record else nullcontext()) as record:
        transport = Thread(
            target=run_transport,
            args=(governor, ("127.0.0.1", options.port), options.serial, options.baud, closing, record),
            daemon=True,
        )
        transport.start()
        try:
            show(governor, closing, endpoint, simulation=options.serial is None and not options.supervised)
        finally:
            closing.set()
            transport.join()


if __name__ == "__main__":
    main()
