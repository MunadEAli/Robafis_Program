"""Host navigation. One JSON sample in, one JSON command out."""
import json
import math
import sys

if __package__:
    from .arena import (
        CUBE_HALF, LINE_SENSOR_X, LINE_Y, RACK_TIP_X, RACK_TIP_Y, SONAR_X, SONAR_Y,
        SOURCES, STATIONS, STATION_HALF, STATION_Y, TRACK_WIDTH_M, facing_box, gripper_point, nearest_station, resource_at,
    )

SPEED_MULTIPLIER = 4.0  # 1.25 is 25% faster, 0.8 is 20% slower.
MAX_WHEEL_SPEED_RAD_S = 3.0  # Limit accepted by the robot command protocol.
WHEEL_RADIUS_M = 0.032  # Odometry experiment. The Webots wheels have a 0.032 m radius.
STROKE_M = 0.082
RACK_SPEED_M_S = 0.045
JAW_SPEED_RAD_S = 2.0
MAX_RACK_SPEED_M_S = 0.065
MAX_JAW_SPEED_RAD_S = 3.0


class Navigation:
    def __init__(self, speed_multiplier=SPEED_MULTIPLIER):
        if not math.isfinite(speed_multiplier) or speed_multiplier <= 0:
            raise ValueError("SPEED_MULTIPLIER must be a positive, finite number.")
        self.speed_multiplier = speed_multiplier
        self.rack_speed = min(RACK_SPEED_M_S * self.speed_multiplier, MAX_RACK_SPEED_M_S)
        self.jaw_speed = min(JAW_SPEED_RAD_S * self.speed_multiplier, MAX_JAW_SPEED_RAD_S)
        self.grasp_time = 0.6 * JAW_SPEED_RAD_S / self.jaw_speed
        self.phase = "settle"
        self.started = 0.0
        self.first_hit = None
        self.last_hit = None
        self.target = 0.0
        self.rack = 0.0
        self.pickup_stroke = STROKE_M
        self.jaw = 0.30
        self.previous_time = None
        self.bias_sum = 0.0
        self.bias_samples = 0
        self.turn_angle = 0.0
        self.colour = None
        self.fault_reason = None

    def enter(self, phase, now):
        self.phase = phase
        self.started = now

    def step(self, sample):
        now = sample["time_s"]
        dt = 0.0 if self.previous_time is None else now - self.previous_time
        self.previous_time = now
        travel = WHEEL_RADIUS_M * sum(sample["wheel_rad"]) / 2
        yaw_rate = sample["gyro_rad_s"][2]
        elapsed = now - self.started
        speed = steering = 0.0

        if self.phase == "settle":
            if elapsed >= 0.4:
                self.bias_sum += yaw_rate
                self.bias_samples += 1
            if elapsed >= 0.64:
                self.enter("scan", now)

        elif self.phase == "scan":
            speed = 1.4
            distance = sample["sonar_m"]
            if 0.04 < distance < 0.17:
                if self.first_hit is None:
                    self.first_hit = travel
                self.last_hit = travel
            elif self.last_hit is not None and travel > self.last_hit + 0.009:
                self.target = (self.first_hit + self.last_hit) / 2 - 0.056
                speed = 0.0
                self.enter("align", now)
            if travel >= 0.38:
                self.fault_reason = f"Estimated travel reached the 38 cm scan limit (wheel radius {WHEEL_RADIUS_M * 1000:g} mm)."
                self.enter("fault", now)
            elif elapsed > 10:
                self.fault_reason = "The scan timed out before finding the object edges."
                self.enter("fault", now)

        elif self.phase == "align":
            speed = -0.65
            if travel <= self.target:
                speed = 0.0
                self.enter("extend", now)
            elif elapsed > 6:
                self.enter("fault", now)

        elif self.phase == "extend":
            self.rack = self.pickup_stroke
            if abs(sample["rack_m"] - self.rack) < 0.001:
                self.enter("colour", now)
            elif elapsed > 4:
                self.enter("fault", now)

        elif self.phase == "colour" and elapsed > 0.15:
            self.colour = sample["rgb"]
            self.enter("grasp", now)

        elif self.phase == "grasp":
            self.jaw = -0.09
            if elapsed > self.grasp_time:
                self.enter("retract", now)

        elif self.phase == "retract":
            self.rack = 0.0
            if sample["rack_m"] < 0.001:
                self.enter("turn", now)
            elif elapsed > 4:
                self.enter("fault", now)

        elif self.phase == "turn":
            self.turn_angle += (yaw_rate - self.bias_sum / self.bias_samples) * dt
            remaining = math.pi - self.turn_angle
            if remaining <= math.radians(0.5):
                self.enter("hold", now)
            elif elapsed > 16:
                self.enter("fault", now)
            else:
                steering = min(2.1, max(0.35, 2.1 * remaining))

        if speed:
            offset = sample["line_offset_m"]
            if offset is None:
                self.enter("fault", now)
            else:
                steering = max(-0.55, min(0.55, offset * 100))

        if self.phase == "fault":
            speed = steering = 0.0
            self.rack = sample["rack_m"]

        return self.command(speed, steering, travel)

    def command(self, speed, steering, travel):
        left, right = speed - steering, speed + steering
        peak = max(abs(left), abs(right))
        # Limit both wheels equally so steering keeps the same wheel-speed ratio.
        if peak and self.speed_multiplier >= MAX_WHEEL_SPEED_RAD_S / peak:
            wheel_speeds = [left / peak * MAX_WHEEL_SPEED_RAD_S, right / peak * MAX_WHEEL_SPEED_RAD_S]
        else:
            wheel_speeds = [left * self.speed_multiplier, right * self.speed_multiplier]

        return {
            "phase": self.phase,
            "fault_reason": self.fault_reason,
            "wheel_rad_s": wheel_speeds,
            "rack_m": self.rack,
            "jaw_rad": self.jaw,
            "rack_speed_m_s": self.rack_speed,
            "jaw_speed_rad_s": self.jaw_speed,
            "travel_m": travel,
            "turn_deg": math.degrees(self.turn_angle),
            "apparent_width_m": None if self.last_hit is None else self.last_hit - self.first_hit,
            "sampled_rgb": self.colour,
        }


# Colony-relative frame. Rotating the layout half a turn keeps these coordinates.
STARTS = {"y-first": (-.26, .405, -math.pi / 2), "west": (-0.26, .355, 0.0), "observation": (.43, .355, math.pi),
          "south": (-.26, .355, 0.0), "south-y-first": (-.26, .405, -math.pi / 2)}
SOURCE_X = 0.0
DROP_EXTENSION = .050
PIVOT_TRACK_M = TRACK_WIDTH_M * 1.104  # Calibrated on the nominal Webots track.
TURN_DISAGREEMENT_RAD = .105
DROP_MARGIN = STATION_HALF - CUBE_HALF - .002
MAX_STROKE_M = .095
PICKUP_PHASES = {"scan", "align", "extend", "colour", "grasp", "retract"}
TURN_HEADINGS = {"face_lane": -math.pi / 2, "face_source": 0.0, "face_habitat": math.pi}


def angle_error(target, measured):
    return math.atan2(math.sin(target - measured), math.cos(target - measured))


def observation_band(rgb, *, card_present=False):
    red, green, blue = rgb
    if green > 1.4 * max(red, blue) and green > 50:
        return "STABLE"
    if red > 1.4 * blue and green > 1.4 * blue and green > .75 * red:
        return "ALERT"
    if red > 1.4 * blue and .40 * red <= green <= .75 * red:
        return "CRISIS"
    if red > 1.6 * max(green, blue) and red > 50:
        return "CRITICAL"
    if card_present and max(rgb) < 25:
        return "COLLAPSE"
    return None


def read_environment(sample):
    coverage = sample.get("card_colour_coverage")
    if coverage is not None and coverage < .6:
        return None
    return observation_band(sample["rgb"], card_present=sample.get("card_present", False))


def resource_colour(rgb):
    red, green, blue = rgb
    if blue > 45 and blue > green * 1.25 and blue > red * 1.35:
        return "Water"
    if red > 55 and red > 1.6 * max(green, blue):
        return "Materials"
    if min(red, green) > 55 and min(red, green) > 1.6 * blue and green > .65 * red:
        return "Energy"
    return None


class SelfTest(Navigation):
    """Water delivery using a known setup pose and onboard sensor samples."""

    def __init__(self, start, speed_multiplier, destination="HABITAT", observe_after=False):
        super().__init__(speed_multiplier)
        self.x, self.y, self.heading = STARTS[start]
        self.start = start
        self.destination = destination
        self.drop_x = STATIONS[destination] + RACK_TIP_X
        self.yaw_bias = 0.0
        self.wheel_m = None
        self.distance = 0.0
        self.path_length = 0.0
        self.velocity = 0.0
        self.mission_time = None
        self.encoder_heading = 0.0
        self.turn = None
        self.turn_settled_at = None
        self.crossing_start_m = None
        self.crossing_centre_m = None
        self.stripe_seen = False
        self.stripe_tracked_since = None
        self.stripe_locked = False
        self.candidate = None
        self.closest_range = None
        self.detected = None
        self.collected = None
        self.released = False
        self.observe_after = observe_after
        self.territory_known = None if observe_after else "Stable (self-test preset)"
        self.territory_observed_at = None
        self.recover_only = False
        self.source = "D2"
        self.expected = "Water"
        self.drop_extension = DROP_EXTENSION
        self.prepare_pickup = "scan"
        self.deadline = 118

    def fail(self, reason, now):
        self.fault_reason = reason
        self.enter("fault", now)

    def enter(self, phase, now):
        super().enter(phase, now)
        if phase in TURN_HEADINGS:
            error = angle_error(TURN_HEADINGS[phase], self.heading)
            if phase == "face_habitat":
                # Keep the verified positive sweep with the cube retracted.
                error %= math.tau
            self.turn = {
                "phase": phase, "target": self.heading + error, "origin": self.heading,
                "encoder_origin": self.encoder_heading, "settled": False,
            }
            self.turn_settled_at = None

    @property
    def x_allowance(self):
        # Provisional conservative gate for the placement and drift exercised here.
        return .008 + .025 * self.path_length

    def update_pose(self, sample):
        now = sample["time_s"]
        dt = 0.0 if self.mission_time is None else now - self.mission_time
        if self.mission_time is not None and not 0 < dt <= .2:
            self.fail("Sensor timestamps stopped advancing at the required rate.", now)
            return 0.0
        self.mission_time = now
        wheels = [value * WHEEL_RADIUS_M for value in sample["wheel_rad"]]
        left, right = (0.0, 0.0) if self.wheel_m is None else (
            value - previous for value, previous in zip(wheels, self.wheel_m)
        )
        self.wheel_m = wheels
        delta = (left + right) / 2
        self.distance += delta
        self.path_length += abs(delta)
        self.velocity = delta / dt if dt else 0.0
        self.encoder_heading += (right - left) / PIVOT_TRACK_M
        raw_yaw = sample["gyro_rad_s"][2]
        yaw_rate = raw_yaw - self.yaw_bias
        self.x += delta * math.cos(self.heading + yaw_rate * dt / 2)
        self.y += delta * math.sin(self.heading + yaw_rate * dt / 2)
        if self.phase != "settle":
            self.heading += yaw_rate * dt
        return yaw_rate

    def turn_toward_target(self, now, yaw_rate):
        error = self.turn["target"] - self.heading
        if now - self.started > 12:
            self.fail("Turn timed out before the heading settled.", now)
        elif abs(error) <= .015:
            if abs(yaw_rate) > .035:
                self.turn_settled_at = None
            elif self.turn_settled_at is None:
                self.turn_settled_at = now
            elif now - self.turn_settled_at >= .12:
                wheel_turn = self.encoder_heading - self.turn["encoder_origin"]
                gyro_turn = self.heading - self.turn["origin"]
                if abs(wheel_turn - gyro_turn) > TURN_DISAGREEMENT_RAD:
                    self.fail("Wheel encoders and gyro disagreed on the turn by more than 6°.", now)
                else:
                    self.turn.update(settled=True, achieved=gyro_turn, wheel_turn=wheel_turn, error=error)
                    self.turn_angle = gyro_turn
        else:
            self.turn_settled_at = None
            # Apply the speed multiplier downstream and retain deceleration near target.
            return math.copysign(min(1.2, max(.06, 1.45 * abs(error))), error)
        return 0.0

    def read_stripe(self, sample):
        offset = sample["line_offset_m"]
        if offset is not None:
            self.y = LINE_Y - LINE_SENSOR_X * math.sin(self.heading) - offset * math.cos(self.heading)
        return offset

    def confirm_stripe(self, sample, now):
        offset = self.read_stripe(sample)
        if offset is None or abs(offset) > .014:
            self.stripe_tracked_since = None
        elif self.stripe_tracked_since is None:
            self.stripe_tracked_since = now
        elif now - self.stripe_tracked_since >= .12:
            self.stripe_locked = True
            return True
        if now - self.started > 1:
            self.fail("Line sensor could not confirm the stripe after the turn.", now)
        return False

    def approach_along_y(self, sample, now, elapsed):
        # The camera crosses the stripe before the axle. Find both edges in
        # encoder distance so the pivot is independent of initial y error.
        if self.phase == "seek_stripe":
            darkness = sample.get("line_dark_fraction")
            if darkness is None:
                self.fail("Y-first start requires a calibrated cross-stripe reflectance reading.", now)
            elif self.distance > .10 or elapsed > 12:
                self.fail("No complete boundary stripe within the entry corridor.", now)
            elif darkness >= .65:
                if self.crossing_start_m is None:
                    self.crossing_start_m = self.distance
            elif darkness <= .20 and self.crossing_start_m is not None:
                width = self.distance - self.crossing_start_m
                if .004 <= width <= .022:
                    self.crossing_centre_m = self.distance - width / 2
                    self.y = LINE_Y + LINE_SENSOR_X - width / 2
                    self.stripe_seen = True
                    self.enter("centre_axle", now)
                else:
                    self.fail("Observed dark band did not match the boundary stripe width.", now)
        elif self.distance - self.crossing_centre_m >= LINE_SENSOR_X:
            self.enter("face_source", now)
            return 0.0, 0.0
        elif elapsed > 15:
            self.fail("Axle failed to reach the measured stripe crossing.", now)
        return .45, 1.8 * angle_error(-math.pi / 2, self.heading)

    def scan(self, sample, now):
        range_m = sample["sonar_m"]
        within_range = .04 < range_m < .17
        if within_range:
            if self.first_hit is None:
                self.first_hit = self.x
            self.last_hit = self.x
            self.closest_range = range_m if self.closest_range is None else min(range_m, self.closest_range)
        elif self.last_hit is not None and self.x > self.last_hit + .009:
            centre = (self.first_hit + self.last_hit) / 2 + SONAR_X
            self.candidate = resource_at(centre, self.x_allowance)
            if self.last_hit - self.first_hit > .125:
                self.fail("Sonar profile is too wide for one cube. The deposit may be occupied.", now)
            elif self.candidate != self.source:
                self.fail("Sonar return does not have an unambiguous position in the centre deposit.", now)
            else:
                self.target = centre - RACK_TIP_X
                self.enter("align", now)
            return 0.0
        if self.x > SOURCES[int(self.source[1]) - 1] + .12 or now - self.started > 16:
            self.fail("Centre deposit scan ended without a usable pair of sonar edges.", now)
            return 0.0
        return 1.4

    def pickup(self, sample, now, elapsed):
        speed = steer = 0.0
        if self.phase in ("scan", "align"):
            offset = self.read_stripe(sample)
            if offset is None:
                self.fail("Lost the boundary stripe while positioning for pickup.", now)
            elif self.phase == "scan":
                speed = self.scan(sample, now)
                steer = max(-.55, min(.55, offset * 100))
            elif abs(self.target - self.x) <= .003:
                # The minimum return approximates the near face. Check it against
                # the expected lateral reach before committing to the extension.
                sonar_stroke = self.closest_range - SONAR_Y + CUBE_HALF + RACK_TIP_Y
                needed = STROKE_M + self.y - LINE_Y
                if not (0 <= needed <= MAX_STROKE_M and .035 <= sonar_stroke <= MAX_STROKE_M + .010
                        and abs(sonar_stroke - needed) <= .026):
                    self.fail("The sonar and stripe estimates do not support pickup within the rack travel.", now)
                else:
                    self.pickup_stroke = needed
                    self.enter("extend", now)
            elif elapsed > 6:
                self.fail("Could not position the gripper at the sonar profile centre.", now)
            else:
                speed = math.copysign(min(.65, max(.15, 9 * abs(self.target - self.x))), self.target - self.x)
                steer = max(-.45, min(.45, offset * 100 + angle_error(0, self.heading)))
        elif self.phase == "extend":
            self.rack = self.pickup_stroke
            if abs(sample["rack_m"] - self.rack) < .001:
                self.enter("colour", now)
            elif elapsed > 4:
                self.fail("Rack failed to reach the pickup setpoint.", now)
        elif self.phase == "colour" and elapsed > .15:
            self.colour = sample["rgb"]
            self.detected = resource_colour(self.colour)
            if self.detected is None or (self.expected and self.detected != self.expected):
                self.fail("The gripper sensor did not confirm Water at the centre deposit.", now)
            else:
                self.enter("grasp", now)
        elif self.phase == "grasp":
            self.jaw = -.09
            if elapsed > self.grasp_time:
                self.enter("retract", now)
        elif self.phase == "retract":
            self.rack = 0.0
            if sample["rack_m"] < .001:
                self.enter("verify_grip", now)
            elif elapsed > 4:
                self.fail("Rack failed to retract after the pickup attempt.", now)
        return speed, steer

    def step(self, sample):
        now = sample["time_s"]
        yaw_rate = self.update_pose(sample)
        elapsed = now - self.started
        speed = steer = 0.0

        if self.phase in PICKUP_PHASES:
            speed, steer = self.pickup(sample, now, elapsed)
        elif self.phase == "settle":
            if elapsed >= .45:
                self.bias_sum += sample["gyro_rad_s"][2]
                self.bias_samples += 1
            if elapsed >= .72:
                if self.path_length > .003:
                    self.fail("Robot moved while the stationary gyro bias was being estimated.", now)
                else:
                    self.yaw_bias = self.bias_sum / self.bias_samples
                    first_phase = ("seek_stripe" if self.start.endswith("y-first")
                                   else "staging" if self.start == "observation" else "face_lane")
                    self.enter(first_phase, now)
        elif self.phase in ("seek_stripe", "centre_axle"):
            speed, steer = self.approach_along_y(sample, now, elapsed)
        elif self.phase == "staging":
            if self.x < -.29:
                self.enter("face_lane", now)
            else:
                speed = 1.5
                steer = 2 * angle_error(math.pi, self.heading)
        elif self.phase in TURN_HEADINGS:
            steer = self.turn_toward_target(now, yaw_rate)
            if self.phase != "fault" and self.turn["settled"]:
                if self.phase == "face_lane":
                    self.enter("lane", now)
                else:
                    self.stripe_tracked_since = None
                    self.enter("confirm_source_line" if self.phase == "face_source" else "confirm_drop_line", now)
        elif self.phase == "lane":
            # Crossing the stripe under the nose establishes the approach. Recheck
            # a lateral stripe profile after the axle reaches the turn point.
            lane_entry = LINE_Y + (.018 if self.start == "observation" else 0)
            if self.y <= LINE_Y + LINE_SENSOR_X + .014:
                self.stripe_seen |= (sample.get("line_dark_fraction", 0) >= .35
                                     or sample["line_offset_m"] is not None)
            if self.y <= lane_entry:
                if self.stripe_seen:
                    self.enter("face_source", now)
                else:
                    self.fail("Approach reached its travel limit without seeing the stripe.", now)
            elif elapsed > 8:
                self.fail("Approach to the boundary stripe timed out.", now)
            else:
                speed = .8
                steer = 1.8 * angle_error(-math.pi / 2, self.heading)
        elif self.phase == "confirm_source_line":
            if self.confirm_stripe(sample, now):
                self.enter("hold" if self.recover_only else self.prepare_pickup, now)
        elif self.phase == "verify_grip" and elapsed > .12:
            if self.detected is not None and resource_colour(sample["rgb"]) == self.detected:
                # A blue reading after retraction confirms retention. The rules
                # specify D2, but do not supply a measured cube centre for odometry.
                self.collected = self.detected
                self.enter("carry", now)
            else:
                self.fail("Water was no longer visible between the jaws after retraction.", now)
        elif self.phase == "carry":
            remaining = self.drop_x - self.x
            offset = self.read_stripe(sample)
            if offset is None:
                self.fail("Lost the colony boundary stripe while carrying Water.", now)
            elif abs(remaining) < .006:
                self.stripe_locked = False
                self.enter("face_habitat", now)
            else:
                speed = math.copysign(min(1.4, max(.20, 8 * abs(remaining))), remaining)
                correction = offset * 90 if speed > 0 else 0.0
                steer = max(-.45, min(.45, correction + angle_error(0, self.heading)))
        elif self.phase == "confirm_drop_line":
            if self.confirm_stripe(sample, now):
                tip_x, tip_y = gripper_point(self.x, self.y, self.heading, self.drop_extension)
                if (abs(tip_x - STATIONS[self.destination]) + self.x_allowance > DROP_MARGIN
                        or abs(tip_y - STATION_Y) > DROP_MARGIN):
                    self.fail(f"Estimated gripper reach does not safely fit {self.destination.title()}.", now)
                else:
                    self.enter("extend_drop", now)
        elif self.phase == "extend_drop":
            self.rack = self.drop_extension
            if abs(sample["rack_m"] - self.rack) < .001:
                self.enter("release", now)
            elif elapsed > 4:
                self.fail("Rack failed to reach the drop setpoint.", now)
        elif self.phase == "release":
            self.jaw = .30
            if elapsed > self.grasp_time:
                self.enter("stow", now)
        elif self.phase == "stow":
            self.rack = 0.0
            if sample["rack_m"] < .001:
                if resource_colour(sample["rgb"]) == self.collected and self.collected is not None:
                    self.fail("Water appears to remain in the gripper after release.", now)
                else:
                    self.collected = None
                    self.released = True
                    self.enter("observe_approach" if self.observe_after else "hold", now)
            elif elapsed > 4:
                self.fail("Rack failed to stow after release.", now)
        elif self.phase == "observe_approach":
            if self.x >= STATIONS["OBSERVATION"] + RACK_TIP_X:
                if facing_box(self.x, self.y, self.heading, .056) == "OBSERVATION":
                    self.enter("observe_extend", now)
                else:
                    self.fail("Estimated gripper pose does not face the observation zone.", now)
            else:
                speed = -.8
                steer = max(-.35, min(.35, 2 * angle_error(math.pi, self.heading)))
        elif self.phase == "observe_extend":
            self.rack = .056
            if abs(sample["rack_m"] - self.rack) < .001 and elapsed > 1.3:
                self.territory_known = read_environment(sample)
                self.territory_observed_at = round(now, 3) if self.territory_known else None
                self.enter("observe_stow", now)
            elif elapsed > 4:
                self.fail("Rack failed to reach the observation setpoint.", now)
        elif self.phase == "observe_stow":
            self.rack = 0.0
            if sample["rack_m"] < .001:
                self.enter("hold", now)
            elif elapsed > 4:
                self.fail("Rack failed to retract from the observation station.", now)

        if self.phase not in ("hold", "fault") and now >= self.deadline:
            self.fail("Self-test exceeded its allotted time.", now)
        if self.phase == "fault":
            speed = steer = 0
        return self.report(self.command(speed, steer, self.distance), sample)

    def report(self, command, sample):
        turn = None
        if self.turn:
            target = self.turn["target"]
            achieved = self.turn.get("achieved", self.heading - self.turn["origin"])
            wheel = self.turn.get("wheel_turn", self.encoder_heading - self.turn["encoder_origin"])
            error = self.turn.get("error", target - self.heading)
            turn = {"phase": self.turn["phase"], "settled": self.turn["settled"],
                    "target_deg": math.degrees(angle_error(target, 0)),
                    "requested_deg": math.degrees(target - self.turn["origin"]),
                    "achieved_deg": math.degrees(achieved), "encoder_deg": math.degrees(wheel),
                    "error_deg": math.degrees(error)}
        aim = "OBSERVATION" if self.phase.startswith("observe") else self.destination if (
            self.collected or self.released) else self.source
        side = "resources" if aim.startswith("D") else "colony"
        station, ambiguous = nearest_station(self.x, side, self.x_allowance)
        quality = ("Unavailable" if self.phase == "fault" else "Nearest station ambiguous" if ambiguous
                   else "Stripe referenced / x by odometry" if self.stripe_locked and sample["line_offset_m"] is not None
                   else "Placement and odometry")
        if self.start.startswith("south") and side == "resources":
            station = f"D{4 - int(station[1:])}"
        return dict(command, mission="self-test" if self.destination == "HABITAT" else "industry trial",
                    detected=self.detected, collected=self.collected, released=self.released,
                    requested_resource=self.expected, candidate=self.candidate, object_seen=self.first_hit is not None,
                    territory_known=self.territory_known, destination=self.destination, target_station=aim,
                    territory_observed_at_s=self.territory_observed_at, x_allowance_m=self.x_allowance,
                    estimate_m=[round(self.x, 4), round(self.y, 4)], heading_deg=math.degrees(angle_error(self.heading, 0)),
                    frame_side=self.start, station=None if ambiguous else station, quality=quality,
                    wheel_m=self.wheel_m, motion_m_s=self.velocity,
                    elapsed_s=sample["time_s"], yaw_bias_rad_s=self.yaw_bias, stripe_seen=self.stripe_seen, turn=turn)


if __name__ == "__main__":
    navigation = Navigation()
    for packet in sys.stdin:
        print(json.dumps(navigation.step(json.loads(packet)), allow_nan=False), flush=True)
