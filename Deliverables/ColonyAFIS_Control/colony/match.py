"""Sensor-driven match policy for the Webots robot endpoint."""

from collections import Counter
import math

from .arena import LINE_Y, RACK_TIP_X, SONAR_X, SOURCES, STATIONS, STATION_HALF, STATION_Y, gripper_point
from .match_rules import RECIPES, territory
from .navigation import (
    DROP_MARGIN, MAX_STROKE_M, SPEED_MULTIPLIER, SelfTest, angle_error, read_environment, resource_colour,
)

RESOURCE_KEY = {"Water": "WATER", "Energy": "ENERGY", "Materials": "MATERIAL"}
# Keep the stowed jaws alongside the source until the loaded turn faces the
# colony. Crossing the next source while facing outward can count as entry.
LOADED_PIVOT_X = {"D1": -.36, "D2": -.02, "D3": .24}


class MatchMission(SelfTest):
    def __init__(self, placement, duration, *, progress=None, layout=None, stability=None, clock_offset=0):
        super().__init__(placement, SPEED_MULTIPLIER)
        self.deadline = duration
        self.clock_offset = clock_offset
        self.territory_known = (territory(stability) if stability is not None else None) if progress is None else (
            progress.territory_known)
        self.expected = None
        self.prepare_pickup = "stage_source"
        self.source_order = ("D2", "D3", "D1") if not placement.startswith("south") else ("D1", "D3", "D2")
        self.sources_seen = dict(zip(("D1", "D2", "D3"), layout or [])) if progress is None else (
            progress.sources_seen.copy())
        self.source_observed = {} if progress is None else progress.source_observed.copy()
        self.source_status = {} if progress is None else progress.source_status.copy()
        self.failed_observation = None if progress is None else progress.failed_observation
        self.decision = ""
        self.requested = None
        self.bins = {name: [] for name in RECIPES} if progress is None else progress.bins
        self.buildings = dict.fromkeys(RECIPES, 0) if progress is None else progress.buildings
        self.deliveries = 0 if progress is None else progress.deliveries
        self.stability_visits = 0 if progress is None else progress.stability_visits
        self.reference_path = 0.0
        self.landmark = None
        self.reference_error = .008
        self.card_entry = None
        self.next_after_west_turn = None
        self.cargo_seen_at = None
        self.slot_offset = 0.0
        self.plan_source()

    @property
    def x_allowance(self):
        return self.reference_error + .025 * (self.path_length - self.reference_path)

    def plan_source(self, exclude=None):
        preferred = None
        for building, deposit in self.bins.items():
            if deposit:
                preferred = next((kind for kind, count in RECIPES[building].items()
                                  if deposit.count(kind) < count), None)
                if preferred:
                    break
        options = [source for source in self.source_order if source != exclude]
        self.source = next((source for source in options if self.sources_seen.get(source) == preferred
                            and preferred is not None),
                           next((source for source in options if source not in self.sources_seen), options[0]))
        self.requested = preferred
        self.decision = ("Needs " + preferred if preferred else "Exploring deposits for a useful resource")
        self.first_hit = self.last_hit = self.closest_range = self.candidate = None
        self.released = False
        self.detected = None

    def enter(self, phase, now):
        super().enter(phase, now)
        heading = self.heading % math.tau
        if phase == "face_source" and math.pi / 2 < heading < 3 * math.pi / 2:
            # Retrace the safe half-turn from the drop orientation. A shortest
            # turn around pi can send the retracted jaws through a deposit.
            self.turn["target"] = self.heading - heading
        if phase == "observe_approach":
            self.card_entry = None

    def observe(self, sample, now):
        self.update_pose(sample)
        offset = self.read_stripe(sample)
        border = STATIONS["OBSERVATION"] - STATION_HALF + RACK_TIP_X
        speed = steer = 0
        if offset is None or now - self.started > 16:
            self.fail("Could not follow the stripe to the environmental indicator.", now)
        elif self.x < border - .024:
            speed = -.85
        else:
            self.rack = .056
            if abs(sample["rack_m"] - self.rack) < .001:
                colour = read_environment(sample)
                if colour is None:
                    self.card_entry = None
                elif self.card_entry is None and abs(self.x - border) <= self.x_allowance + .012:
                    self.card_entry = (self.x, colour)
                if self.card_entry and self.card_entry[1] == colour and self.x - self.card_entry[0] >= .045:
                    # A continuous wide colour band at the mapped edge is a modelled
                    # landmark. Calibrate the camera-edge offset on the real print.
                    self.x += border - self.card_entry[0]
                    self.reference_path = self.path_length
                    self.reference_error = .012
                    self.landmark = "observed card edge"
                    self.territory_known = colour
                    self.territory_observed_at = round(now, 3)
                    self.failed_observation = None
                    self.enter("observe_stow", now)
                elif self.x >= border + .084:
                    self.failed_observation = round(now + self.clock_offset, 3)
                    self.enter("observe_stow", now)
                else:
                    speed = -.5
        if speed:
            steer = max(-.35, min(.35, 2 * angle_error(math.pi, self.heading)))
        return self.report(self.command(speed, steer, self.distance), sample)

    def pickup(self, sample, now, elapsed):
        previous = self.phase
        speed, steer = super().pickup(sample, now, elapsed)
        if self.phase == "grasp" and self.detected:
            kind = RESOURCE_KEY[self.detected]
            self.sources_seen[self.source] = kind
            self.source_observed[self.source] = round(now + self.clock_offset, 3)
            self.source_status[self.source] = "identified"
            options = [name for name, recipe in RECIPES.items()
                       if self.bins[name].count(kind) < recipe.get(kind, 0)]
            if not options:
                self.fail("All modeled destinations for the detected resource are occupied.", now)
                return 0, 0
            default = {"WATER": "FARM", "MATERIAL": "HABITAT", "ENERGY": "INDUSTRY"}[kind]
            if self.territory_known in ("CRISIS", "CRITICAL") and kind in ("MATERIAL", "ENERGY"):
                default = "RECYCLING"
            self.destination = max(options, key=lambda name: (len(self.bins[name]), name == default))
            self.decision = f"{self.destination.title()} recipe needs {kind}"
            slot = len(self.bins[self.destination])
            self.slot_offset, self.drop_extension = ((0, .046), (-.018, .081), (.018, .081))[slot]
            self.drop_x = STATIONS[self.destination] + RACK_TIP_X + self.slot_offset
        elif self.phase == "fault" and self.fault_reason.startswith(("Centre deposit scan", "Sonar profile is too wide")):
            self.source_status[self.source] = ("possible occupancy" if "too wide" in self.fault_reason
                                               else "no usable return")
            self.source_observed[self.source] = round(now + self.clock_offset, 3)
            self.plan_source(exclude=self.source)
            self.fault_reason = None
            self.enter("position_unloaded_pivot", now)
        elif self.phase == "fault" and previous in ("align", "colour") and self.fault_reason.startswith((
                "The sonar and stripe estimates", "The gripper sensor did not confirm")):
            # No grasp was commanded. Stow the rack at this position before
            # any horizontal movement or retry at a different deposit.
            self.plan_source(exclude=self.source)
            self.fault_reason = None
            self.enter("abort_pickup", now)
            return 0, 0
        return speed, steer

    def scan(self, sample, now):
        # Leave room to turn away from an empty outer deposit before reaching
        # the robot-side border guard. Inner deposits use the normal scan limit.
        if self.source == "D3" and self.x + self.x_allowance >= .459:
            self.fail("Centre deposit scan stopped at the safe field margin without a usable return.", now)
            return 0.0
        speed = super().scan(sample, now)
        if self.phase == "align" and .045 <= self.last_hit - self.first_hit <= .115:
            # Reuse a complete, unambiguous return. The rule places the cube at
            # the deposit centre. Keep allowance for placement and sonar error.
            centre = (self.first_hit + self.last_hit) / 2 + SONAR_X
            mapped = SOURCES[int(self.source[1]) - 1]
            if abs(mapped - centre) <= self.x_allowance:
                correction = mapped - centre
                self.x += correction
                self.target += correction
                self.reference_path = self.path_length
                self.reference_error = .018
                self.landmark = "surveyed deposit centre + sonar return"
        return speed

    def face_colony(self, now, then):
        self.next_after_west_turn = then
        self.enter("face_habitat", now)

    def travel_west_heading(self, sample, now):
        self.update_pose(sample)
        offset = self.read_stripe(sample)
        collecting = self.phase == "transit_source"
        target = max(-.40, SOURCES[int(self.source[1]) - 1] - .125) if collecting else self.drop_x
        remaining = self.x - target
        speed = steer = 0
        if offset is None or now - self.started > 20:
            self.fail("Lost the stripe or timed out travelling with the gripper toward the colony.", now)
        elif abs(remaining) < .007:
            self.stripe_tracked_since = None
            self.enter("face_source" if collecting else "confirm_drop_line", now)
        else:
            speed = math.copysign(min(1.3, max(.18, 9 * abs(remaining))), remaining)
            steer = max(-.45, min(.45, (offset * 90 if speed > 0 else 0) + 2 * angle_error(math.pi, self.heading)))
        return self.report(self.command(speed, steer, self.distance), sample)

    def position_pivot(self, sample, now):
        self.update_pose(sample)
        offset = self.read_stripe(sample)
        loaded = self.phase == "position_loaded_pivot"
        if loaded:
            target = LOADED_PIVOT_X[self.source]
        else:
            target = max(-.30, min(.31, self.x))
        remaining = target - self.x
        speed = steer = 0
        if offset is None or now - self.started > 16:
            self.fail("Could not follow the stripe to a clear pivot point.", now)
        elif abs(remaining) < .008:
            self.face_colony(now, "carry_colony" if loaded else "transit_source")
        else:
            speed = math.copysign(min(1.1, max(.18, 9 * abs(remaining))), remaining)
            steer = max(-.45, min(.45, (offset * 90 if speed > 0 else 0) + angle_error(0, self.heading)))
        return self.report(self.command(speed, steer, self.distance), sample)

    def settle_on_stripe(self, sample, now):
        offset = self.read_stripe(sample)
        if offset is not None and abs(offset) <= .014:
            if self.stripe_tracked_since is None:
                self.stripe_tracked_since = now
            elif now - self.stripe_tracked_since >= .12:
                self.stripe_locked = True
                return True, 0, 0
        else:
            self.stripe_tracked_since = None
        elapsed = now - self.started
        if elapsed > 3:
            self.fail("Could not recenter on the stripe after the turn.", now)
        elif offset is not None and abs(offset) > .014 and elapsed <= 2.7:
            # The stripe is still visible under one edge of the sensor. Make
            # a slow forward correction with the rack stowed before extending.
            return False, .4, max(-.38, min(.38, offset * 90))
        return False, 0, 0

    def align_drop(self, sample, now):
        self.update_pose(sample)
        if self.phase == "fault":
            return self.report(self.command(0, 0, self.distance), sample)
        aligned, speed, steer = self.settle_on_stripe(sample, now)
        if aligned:
            extension = self.drop_extension + LINE_Y - self.y
            centre = STATIONS[self.destination]
            target = centre + self.slot_offset
            tip_x, tip_y = gripper_point(self.x, self.y, self.heading, extension)
            if not 0 <= extension <= MAX_STROKE_M or abs(tip_y - STATION_Y) > DROP_MARGIN:
                self.fail(f"The rack cannot reach the selected slot in {self.destination.title()}.", now)
            elif self.x_allowance + abs(self.slot_offset) >= DROP_MARGIN:
                self.fail(f"The along-stripe estimate is too uncertain for {self.destination.title()}.", now)
            elif abs(tip_x - target) > .005 or abs(tip_x - centre) + self.x_allowance >= DROP_MARGIN:
                speed = math.copysign(min(.5, max(.15, 9 * abs(tip_x - target))), tip_x - target)
                steer = 2 * angle_error(math.pi, self.heading)
                if now - self.started > 4:
                    self.fail("Could not align the loaded gripper with the destination.", now)
                    speed = steer = 0
            else:
                self.drop_extension = extension
                self.enter("extend_drop", now)
        return self.report(self.command(speed, steer, self.distance), sample)

    def step(self, sample):
        now = sample["time_s"]
        if self.collected and self.phase in ("position_loaded_pivot", "face_habitat", "carry_colony", "confirm_drop_line"):
            if resource_colour(sample["rgb"]) == self.collected:
                self.cargo_seen_at = now
            elif self.cargo_seen_at is not None and now - self.cargo_seen_at > .35:
                self.fail("Cargo colour disappeared while the gripper was closed. Check the carried cube.", now)
                return self.report(self.command(0, 0, self.distance), sample)
        if now >= self.deadline:
            self.enter("hold", now)
            return self.report(self.command(0, 0, self.distance), sample)
        if self.phase == "observe_approach":
            return self.observe(sample, now)
        if self.phase == "confirm_source_line":
            self.update_pose(sample)
            if self.phase == "fault":
                return self.report(self.command(0, 0, self.distance), sample)
            aligned, speed, steer = self.settle_on_stripe(sample, now)
            if aligned:
                self.enter("stage_source", now)
            return self.report(self.command(speed, steer, self.distance), sample)
        if self.phase == "abort_pickup":
            self.update_pose(sample)
            self.rack = 0
            if self.phase != "fault" and sample["rack_stowed"]:
                self.enter("position_unloaded_pivot", now)
            elif now - self.started > 4:
                self.fail("The rack did not stow after an aborted pickup.", now)
            return self.report(self.command(0, 0, self.distance), sample)
        if self.phase == "confirm_drop_line":
            if self.next_after_west_turn:
                self.update_pose(sample)
                if self.phase == "fault":
                    return self.report(self.command(0, 0, self.distance), sample)
                aligned, speed, steer = self.settle_on_stripe(sample, now)
                if aligned:
                    then, self.next_after_west_turn = self.next_after_west_turn, None
                    self.enter(then, now)
                return self.report(self.command(speed, steer, self.distance), sample)
            return self.align_drop(sample, now)
        if self.phase in ("transit_source", "carry_colony"):
            return self.travel_west_heading(sample, now)
        if self.phase in ("position_loaded_pivot", "position_unloaded_pivot"):
            return self.position_pivot(sample, now)
        if self.phase == "exit_observation":
            self.update_pose(sample)
            offset = self.read_stripe(sample)
            speed = steer = 0
            if offset is None:
                self.fail("Lost the stripe leaving Observation.", now)
            elif self.x <= .33:
                self.plan_source()
                self.enter("transit_source", now)
            else:
                speed = .65
                steer = max(-.35, min(.35, offset * 90 + angle_error(math.pi, self.heading)))
            return self.report(self.command(speed, steer, self.distance), sample)
        if self.phase == "stage_source":
            self.update_pose(sample)
            offset = self.read_stripe(sample)
            target = SOURCES[int(self.source[1]) - 1] - .125
            delta = target - self.x
            speed = steer = 0
            if offset is None or now - self.started > 16:
                self.fail("Could not stage beside the selected deposit.", now)
            elif abs(delta) < .008:
                self.enter("scan", now)
            else:
                speed = math.copysign(min(1.2, max(.17, 9 * abs(delta))), delta)
                steer = max(-.45, min(.45, (offset * 90 if speed > 0 else 0) + angle_error(0, self.heading)))
            return self.report(self.command(speed, steer, self.distance), sample)

        previous = self.phase
        command = super().step(sample)
        if previous == "verify_grip" and self.phase == "carry":
            self.cargo_seen_at = now
            self.enter("position_loaded_pivot", now)
            command["phase"] = self.phase
        elif previous == "stow" and self.released:
            self.deliveries += 1
            contents = self.bins[self.destination]
            contents.append(RESOURCE_KEY[self.detected])
            if all(contents.count(kind) >= count for kind, count in RECIPES[self.destination].items()):
                self.buildings[self.destination] += 1
                contents.clear()
            if not self.stability_visits or self.x_allowance > .027 or now - (self.territory_observed_at or 0) > 90:
                self.enter("observe_approach", now)
            else:
                self.plan_source()
                self.enter("transit_source", now)
            command["phase"] = self.phase
        elif previous == "observe_stow" and self.phase == "hold":
            self.stability_visits += 1
            self.enter("exit_observation", now)
            command["phase"] = self.phase
        return command

    def report(self, command, sample):
        return dict(super().report(command, sample), mission="standard match",
                    requested_resource=self.requested, decision=self.decision,
                    deposits={source: [self.sources_seen.get(source), self.source_status.get(source, "setup"),
                                       self.source_observed.get(source)]
                              for source in sorted(self.sources_seen.keys() | self.source_status.keys())},
                    ingredients={name: dict(Counter(contents)) for name, contents in self.bins.items() if contents},
                    failed_observation_s=self.failed_observation,
                    deliveries_inferred=self.deliveries, infrastructure_inferred=self.buildings.copy())
