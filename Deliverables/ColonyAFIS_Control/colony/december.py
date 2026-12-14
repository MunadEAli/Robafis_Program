"""One surveyed December-chassis rehearsal. Distances are in metres."""
import math

from .navigation import resource_colour, angle_error

from .prototype import G, A, R
WHEEL_RADIUS=G["radius_mm"]*.001
TRACK=G["track_mm"]*.001
MAX_STROKE=A["stroke_mm"]*.001
GRIP_Y=G["jaw_home_mm"]*.001
SONAR_Y=G["sonar_left_mm"]*.001
SONAR_TO_JAWS_X=G["sonar_lead_mm"]*.001
OPEN = .30
CLOSED = -.09


class Delivery:
    def __init__(self, *, wheel_radius=WHEEL_RADIUS, track=TRACK, stroke_limit=MAX_STROKE,
                 sonar_y=SONAR_Y, grip_y=GRIP_Y, sonar_to_jaws_x=SONAR_TO_JAWS_X, timed_jaws=True, echo_max=.220, optical_to_jaws=0., grip_x=G["jaw_x_mm"]*.001):
        self.timed_jaws = timed_jaws
        self.echo_max = echo_max
        self.optical_to_jaws = optical_to_jaws
        self.echo_points = []
        self.empty_streak = 0
        self.colour_streak = 0
        self.colour_id = None
        self.last_colour = None
        self.observation_settled = False
        self.radius, self.track, self.limit = wheel_radius, track, stroke_limit
        self.sonar_y, self.grip_y, self.sonar_to_jaws_x = sonar_y, grip_y, sonar_to_jaws_x
        self.x, self.y = [v*.001 for v in R["start"]]
        self.heading = -math.pi/2
        self.drop_x=R["habitat"][0]*.001-grip_x
        self.drop_stroke=(R["habitat"][1]-R["drop_y"])*.001-grip_y
        self.last_echo_time=-1
        self.progress=None
        self.turn_progress=None
        self.phase = "settle"
        self.started = 0
        self.last = None
        self.pickup_x = self.x
        self.first_echo = None
        self.last_echo = None
        self.nearest_echo = .5
        self.rack = 0
        self.jaw = OPEN
        self.collected = None
        self.released = False
        self.fault_reason = None

    def enter(self, phase, now):
        self.phase, self.started = phase, now
        self.colour_streak = 0
        self.observation_settled = False

    def fault(self, reason, now):
        self.fault_reason = reason
        self.enter("fault", now)

    def scan_profiled(self, echo, now):
        """Use consecutive echoes and the near face to localize a cube candidate."""
        if now-self.last_echo_time < .049: return
        self.last_echo_time=now
        if .030 <= echo < self.echo_max:
            self.echo_points.append((self.x, echo))
            self.empty_streak = 0
        else:
            self.empty_streak += 1
        if self.echo_points and self.empty_streak >= 3:
            points, self.echo_points = self.echo_points, []
            nearest = min(echo for _, echo in points)
            core = [x for x, echo in points if echo <= nearest + .030]
            if len(core) >= 3:
                width = core[0] - core[-1]
                stroke = nearest + self.sonar_y + .015 - self.grip_y - self.optical_to_jaws
                if .040 <= points[0][0]-points[-1][0] < .180 and .012 <= width <= min(.118, .11 + .1 * (nearest - .12)) and 0 <= stroke <= self.limit + .003:
                    self.pickup_x = (core[0] + core[-1]) / 2 - self.sonar_to_jaws_x
                    self.stroke = min(stroke, self.limit)
                    self.enter("align", now)
                    return
        if self.x < R["end_scan_x"]*.001:
            self.fault("No cube detected in the D2 scan", now)

    def step(self, sample):
        now = sample["time_s"]
        travel = sum(sample["wheel_rad"]) * self.radius / 2
        if self.last is not None:
            previous_time, previous_travel = self.last
            delta = sample["gyro_rad_s"][2] * (now - previous_time)
            self.x += (travel - previous_travel) * math.cos(self.heading + delta / 2)
            self.y += (travel - previous_travel) * math.sin(self.heading + delta / 2)
            self.heading += delta
        self.last = now, travel
        elapsed = now - self.started
        phase = self.phase
        speed = spin = 0.
        # Maintain an absolute heading during each straight leg, including reverse.
        # Turn above the cube, then reverse obliquely to the sonar scan line.
        stage_heading=math.pi-math.atan2(R["pivot_y"]-R["scan_y"],R["stage_x"]-R["start"][0])
        legs = {"approach": (-math.pi/2, self.y - R["pivot_y"]*.001, "face_deposit"),
                "stage": (stage_heading,self.x-R["stage_x"]*.001,"square"),
                "align": (math.pi, self.x - self.pickup_x, "extend"),
                "clear_deposit": (math.pi/2, R["drop_y"]*.001 - self.y, "face_habitat"),
                "position_drop": (0., self.drop_x - self.x, "extend_at_habitat")}
        turns = {"face_deposit": (stage_heading, "stage"), "square": (math.pi,"scan"), "turn_home": (math.pi/2, "clear_deposit"),
                 "face_habitat": (0., "position_drop")}
        colour = sample["cube_colour"] if "cube_colour" in sample else resource_colour(sample["rgb"])
        if self.timed_jaws and sample["colour_id"] != self.colour_id:
            self.colour_id = sample["colour_id"]
            self.colour_streak = 1 + self.colour_streak if colour == self.last_colour else 1
            self.last_colour = colour
        elif self.timed_jaws and colour == "Unknown":
            self.colour_streak = 0
        if self.timed_jaws:
            settled = {
                "extend": abs(sample["rack_m"] - self.rack) < .0015,
                "grasp": sample["jaw_state"] == 3,
                "retract": sample["rack_stowed"],
                "extend_at_habitat": abs(sample["rack_m"] - self.drop_stroke) < .0015,
                "stow": sample["rack_stowed"],
            }.get(phase, True)
            if not settled or not self.observation_settled:
                self.colour_streak = 0
            self.observation_settled = settled
        if not 0 < self.drop_stroke <= self.limit:
            self.fault("Habitat beyond measured rack reach",now)
        elif phase == "settle" and elapsed >= .40:
            self.enter("approach", now)
        elif phase in legs:
            target_angle, distance, next_phase = legs[phase]
            if abs(distance) < .0015:
                self.enter(next_phase, now)
            else:
                speed = max(-.07, min(.07, 3 * distance))
                spin = 4 * angle_error(target_angle, self.heading)
        elif phase in turns:
            target, following = turns[phase]
            error = angle_error(target, self.heading)
            if abs(error) < .010:
                self.enter(following, now)
            else:
                spin = max(-1.3, min(1.3, 5 * error))
                # Require gyro progress even when encoders turn against an obstacle.
                last = self.turn_progress
                if last is None or last[0] != phase or abs(error) < last[1] - .005:
                    self.turn_progress = (phase, abs(error), now)
                elif now - last[2] > .8:
                    self.fault("Turn stalled or gyro unresponsive", now)
        elif phase == "scan":
            speed = .058
            spin = 4 * angle_error(math.pi, self.heading)
            echo = sample["sonar_m"]
            self.scan_profiled(echo, now)
        elif phase == "extend" and self.timed_jaws:
            self.rack = min(self.limit, self.stroke)
            if abs(sample["rack_m"] - self.rack) < .0015 and elapsed > .35 and self.colour_streak >= 2:
                if colour == "Water":
                    self.rack += self.optical_to_jaws
                    if self.rack > self.limit:
                        self.fault("Water is beyond usable jaw reach", now)
                    else:
                        self.enter("line_up_jaws", now)
                elif colour == "Other":
                    self.fault("Water colour not confirmed at the gripper", now)
        elif phase == "line_up_jaws":
            if abs(sample["rack_m"] - self.rack) < .0015:
                self.jaw = CLOSED
                self.enter("grasp", now)
        elif phase == "grasp" and self.timed_jaws:
            if sample["jaw_state"] == 3 and self.colour_streak >= 2:
                if colour == "Water":
                    self.rack = 0
                    self.enter("retract", now)
                elif colour in ("Other", "Empty"):
                    self.fault("Grip not confirmed", now)
        elif phase == "retract" and self.timed_jaws:
            if sample["rack_stowed"] and self.colour_streak >= 2:
                if colour == "Water":
                    self.collected = "Water (optically observed)"
                    self.enter("turn_home", now)
                elif colour in ("Other", "Empty"):
                    self.fault("Water was not retained through retraction", now)
        elif phase == "extend_at_habitat" and self.timed_jaws:
            self.rack = self.drop_stroke
            if abs(sample["rack_m"] - self.drop_stroke) < .0015 and self.colour_streak >= 2:
                if colour == "Water":
                    self.jaw = OPEN
                    self.enter("release", now)
                elif colour in ("Other", "Empty"):
                    self.fault("Lost Water before release", now)
        elif phase == "release" and self.timed_jaws:
            if sample["jaw_state"] == 5:
                self.rack = 0
                self.enter("stow", now)
        elif phase == "stow" and self.timed_jaws:
            if sample["rack_stowed"] and self.colour_streak >= 2:
                if colour == "Empty":
                    self.released = True
                    self.collected = None
                    self.enter("hold", now)
                elif colour == "Water":
                    self.fault("Water still visible after release and retraction", now)
        if phase in ("extend","line_up_jaws","retract","extend_at_habitat","stow") and abs(self.rack-sample["rack_m"])>.002:
            err=abs(self.rack-sample["rack_m"])
            if self.progress is None or err<self.progress[0]-.0005 or self.progress[2]!=phase:
                self.progress=(err,now,phase)
            elif now-self.progress[1]>.6:
                self.fault("Rack not making progress",now)
        else:
            self.progress=None
        if self.phase not in ("fault", "hold") and now - self.started > 12:
            self.fault("Timed out during " + self.phase, now)
        if now > 115 and self.phase not in ("fault", "hold"):
            self.fault("Delivery deadline reached", now)
        if self.phase != phase or self.phase in ("fault", "hold"):
            speed = spin = 0
        wheels = [(speed - spin * self.track / 2) / self.radius, (speed + spin * self.track / 2) / self.radius]
        peak = max(1., *(abs(w) / 3 for w in wheels))
        return dict(wheel_rad_s=[w / peak for w in wheels], rack_m=self.rack, jaw_rad=self.jaw,
                    phase=self.phase, mission="December D2 Water to Habitat", estimate_m=[self.x, self.y],
                    heading_deg=math.degrees(self.heading), quality=sample.get("odometry_source", "Surveyed start, encoders and gyro"),
                    destination="HABITAT", collected=self.collected, released=self.released,
                    fault_reason=self.fault_reason)
