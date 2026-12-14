"""Identify a printed construction station with the stowed colour sensor."""
import math

from .arena import LINE_SENSOR_X, LINE_Y, RACK_TIP_X, STATIONS
from .navigation import SelfTest, angle_error, resource_colour

# North-up print, read from colony-relative east to west on either side.
RECIPES_ON_PRINT = {
    ("Water", "Materials"): "HABITAT",
    ("Water", "Water"): "FARM",
    ("Materials", "Materials", "Energy"): "INDUSTRY",
    ("Water", "Materials", "Energy"): "RECYCLING",
}
SCAN_Y = .300
BORDER_HALF_SPAN = .070
MAX_SCAN_M = .250


class StationSearch(SelfTest):
    """Along-stripe coordinate is local until a complete panel has been read."""

    def __init__(self, placement, *, match):
        super().__init__(placement, 1)
        self.match = match
        self.x = self.y = 0.
        self.heading = -math.pi / 2
        self.phase = "locate_settle"
        self.station_found = None
        self.edge = None
        self.previous_ink = None
        self.colours = []
        self.scan_origin = None
        self.ink_start = None
        self.crossing = None

    def pivot(self, target, phase, now):
        self.turn = dict(target=self.heading + angle_error(target, self.heading),
                         origin=self.heading, encoder_origin=self.encoder_heading, settled=False, phase=phase)
        self.turn_settled_at = None
        self.enter(phase, now)

    def read_panel(self, sample, now):
        rgb = sample["rgb"]
        ink = "border" if max(rgb) < 85 else resource_colour(rgb)
        if ink == self.previous_ink:
            return
        if self.previous_ink == "border" and .003 <= self.distance - self.ink_start <= .019:
            centre = (self.distance + self.ink_start) / 2
            name = RECIPES_ON_PRINT.get(tuple(colour for colour, _ in self.colours))
            if self.edge is not None and name and abs(centre - self.edge - 2 * BORDER_HALF_SPAN) < .010:
                offsets = [pos - (centre + self.edge) / 2 for _, pos in self.colours]
                # Marks are spaced about 19 mm and centred between the two borders.
                if all(abs(value - (i - (len(offsets) - 1) / 2) * .019) < .006
                       for i, value in enumerate(offsets)):
                    self.station_found = name
                    self.x = STATIONS[name] - BORDER_HALF_SPAN - (self.distance - centre) + RACK_TIP_X
                    if self.match:
                        self.pivot(math.pi / 2, "locate_face_home", now)
                    else:
                        self.enter("locate_return_lane", now)
            self.edge = centre
            self.colours = []
        elif self.previous_ink in ("Water", "Materials", "Energy") and self.edge is not None:
            width = self.distance - self.ink_start
            self.colours.append((self.previous_ink if .005 <= width <= .021 else "invalid",
                                 (self.distance + self.ink_start) / 2))
        self.previous_ink = ink
        self.ink_start = self.distance

    def step(self, sample):
        now = sample["time_s"]
        yaw = self.update_pose(sample)
        speed = steer = 0.
        if not sample.get("rack_stowed"):
            self.fail("Position unknown. Rack moved during search. Check the scan path and mechanism.", now)
        elif now > 63:
            self.fail("Position unknown. The bounded search timed out.", now)
        if self.phase == "locate_settle":
            self.bias_sum += sample["gyro_rad_s"][2]
            self.bias_samples += 1
            if self.path_length > .002 or abs(self.heading + math.pi / 2) > .015:
                self.fail("Position unknown. Robot moved during gyro calibration.", now)
            elif now >= .48:
                self.yaw_bias = self.bias_sum / self.bias_samples
                self.heading = -math.pi / 2
                offset = sample.get("line_offset_m")
                if offset is not None and abs(offset) < .009:
                    self.heading = -math.pi
                    self.y = LINE_Y + offset
                    self.enter("locate_check_line", now)
                else:
                    self.enter("locate_stripe", now)
        elif self.phase == "locate_check_line":
            offset = sample.get("line_offset_m")
            if offset is None or abs(offset) > .012:
                self.fail("Position unknown. Could not follow the initial stripe.", now)
            elif self.distance >= .018:
                self.y = LINE_Y + offset
                self.pivot(math.pi / 2, "locate_face_home_entry", now)
            else:
                speed = .60
                steer = max(-.25, min(.25, offset * 60))
        elif self.phase == "locate_stripe":
            dark = sample.get("line_dark_fraction")
            if dark is None or self.path_length > .085:
                self.fail("Position unknown. No complete stripe in the entry corridor.", now)
            else:
                speed = .80
                if dark >= .65 and self.crossing is None:
                    self.crossing = self.distance
                elif dark <= .20 and self.crossing is not None:
                    width = self.distance - self.crossing
                    if .004 <= width <= .022:
                        self.y = LINE_Y + LINE_SENSOR_X - width / 2
                        self.enter("locate_scan_depth", now)
                    else:
                        self.fail("Position unknown. Unexpected stripe width.", now)
        elif self.phase == "locate_scan_depth":
            if abs(self.y - SCAN_Y) < .0015:
                self.pivot(-math.pi, "locate_face_panel", now)
            else:
                speed = math.copysign(.8, (SCAN_Y - self.y) * math.sin(self.heading))
        elif self.phase in ("locate_face_panel", "locate_face_stripe", "locate_face_home_entry",
                            "locate_face_home", "locate_face_lane"):
            steer = self.turn_toward_target(now, yaw)
            if self.phase != "fault" and self.turn["settled"]:
                self.scan_origin = self.distance
                next_phase = {"locate_face_panel": "locate_panel", "locate_face_stripe": "locate_back_up",
                              "locate_face_home_entry": "locate_scan_depth", "locate_face_home": "locate_reverse_to_line",
                              "locate_face_lane": "locate_confirm_lane"}
                self.enter(next_phase[self.phase], now)
        elif self.phase == "locate_panel":
            if self.distance - self.scan_origin >= MAX_SCAN_M:
                self.fail("Position unknown. No complete mapped station pattern within 250 mm.", now)
            else:
                self.read_panel(sample, now)
                if self.phase == "locate_panel":
                    speed = .85
                    steer = 2 * angle_error(-math.pi, self.heading)
        elif self.phase == "locate_return_lane":
            # Rejoin the established y-first approach upstream of the centre deposit.
            if self.x <= -.26:
                self.pivot(-math.pi / 2, "locate_face_stripe", now)
            else:
                speed = 1.4
                steer = 2 * angle_error(-math.pi, self.heading)
        elif self.phase == "locate_reverse_to_line":
            # The nose and stowed rack stay on the colony side during re-entry.
            if self.y <= LINE_Y:
                self.pivot(math.pi, "locate_face_lane", now)
            else:
                speed = -.8
                steer = 2 * angle_error(math.pi / 2, self.heading)
        elif self.phase == "locate_confirm_lane":
            if self.confirm_stripe(sample, now):
                self.enter("located", now)
        elif self.phase == "locate_back_up":
            if self.y >= .395:
                self.enter("located", now)
            else:
                speed = -.85
                steer = 2 * angle_error(-math.pi / 2, self.heading)
        if self.phase == "fault":
            speed = steer = 0
        return dict(self.command(speed, steer, self.distance), released=False, mission="position recovery",
                    station=self.station_found, quality="Printed station confirmed" if self.station_found else "Position unknown",
                    position_reference=self.station_found and f"{self.station_found.title()} printed recipe and both borders",
                    estimate_m=[self.x, self.y] if self.station_found else None,
                    heading_deg=math.degrees(self.heading) if self.station_found else 0, frame_side=self.start)


class BorderSearch(SelfTest):
    """Read the fixed outer ink with a rear optical spot, then return inward."""

    # Colony-relative metres. The optical spot is 105 mm behind the axle.
    border_inner_x = -.640
    sensor_x = -.105
    sensor_y = -.070
    reverse_limit = .225

    def __init__(self, placement):
        super().__init__(placement, 1)
        self.x = 0.
        self.prepare_pickup = "locate_border"
        self.last_clear_x = None
        self.first_dark_x = None

    def approach_along_y(self, sample, now, elapsed):
        # The front sensor crosses the stripe while the axle is still in grey.
        # Pivot with the axle 35 mm short to keep the stowed mechanism out of D1.
        if (self.phase == "centre_axle"
                and self.distance - self.crossing_centre_m >= LINE_SENSOR_X - .035):
            self.enter("face_source", now)
            return 0., 0.
        return super().approach_along_y(sample, now, elapsed)

    def step(self, sample):
        now = sample["time_s"]
        if not sample.get("rack_stowed"):
            self.fail("Position unknown. Rack moved during recovery.", now)
        if self.phase == "confirm_source_line":
            self.enter("locate_border", now)
        if self.phase not in ("locate_border", "leave_border", "rejoin_border_line"):
            command = super().step(sample)
        else:
            self.update_pose(sample)
            speed = steer = 0.
            dark = sample.get("rear_border_dark")
            if self.phase == "fault":
                pass
            elif self.phase == "rejoin_border_line":
                offset = self.read_stripe(sample)
                if (offset is not None and abs(offset) < .012 and abs(self.y - LINE_Y) < .006
                        and abs(angle_error(0, self.heading)) < .045):
                    self.stripe_locked = True
                    self.enter("located", now)
                elif now - self.started > 16 or self.x > .15:
                    self.fail("Position unknown. Could not rejoin the colony stripe.", now)
                else:
                    target = max(-.22, min(.22, 8 * (LINE_Y - self.y)))
                    speed = 1.15
                    steer = 2 * angle_error(target, self.heading)
            elif abs(angle_error(0, self.heading)) > .10:
                self.fail("Position unknown. Lost heading during the border pass.", now)
            elif self.phase == "leave_border":
                if self.x >= -.21:
                    self.enter("rejoin_border_line", now)
                elif now - self.started > 14:
                    self.fail("Position unknown. Could not clear the border.", now)
                else:
                    speed = 1.15
                    steer = 2 * angle_error(0, self.heading)
            elif dark is None or self.x < -self.reverse_limit or now - self.started > 15:
                self.fail("Position unknown. No confirmed outer border within the search limit.", now)
            elif dark:
                if self.last_clear_x is None:
                    self.fail("Position unknown. Border sensor was obscured at the start.", now)
                elif self.first_dark_x is None:
                    self.first_dark_x = self.x
                else:
                    edge = (self.first_dark_x + self.last_clear_x) / 2
                    optical_x = self.sensor_x * math.cos(self.heading) - self.sensor_y * math.sin(self.heading)
                    self.x += self.border_inner_x - optical_x - edge
                    self.enter("leave_border", now)
            else:
                self.first_dark_x = None
                self.last_clear_x = self.x
                speed = -1.10
                steer = 2 * angle_error(0, self.heading)
            command = self.command(speed, steer, self.distance)
        known = self.phase == "located"
        return dict(command, phase=self.phase, mission="position recovery", released=False,
                    station="Outer border" if known else None, target_station=None,
                    quality="Outer border and stripe confirmed" if known else "Position unknown",
                    position_reference="Printed outer border and colony stripe" if known else None,
                    estimate_m=[self.x, self.y] if known else None,
                    heading_deg=math.degrees(self.heading) if known else 0, frame_side=self.start)
