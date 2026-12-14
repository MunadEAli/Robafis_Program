"""Referee model using Webots ground truth, outside the robot controller."""

from collections import Counter
import json
from math import hypot

from colony.arena import SOURCES, STATIONS, STATION_Y, footprint, overlaps, robot_footprints
from colony.match_rules import BONUSES, EFFECTS, EXTRACTION, RECIPES, RESPAWN, prosperity, territory

COLOURS = {"WATER": ".025 .12 .9", "ENERGY": ".95 .85 .025", "MATERIAL": ".90 .025 .025"}
INDICATORS = {"STABLE": [.03, .85, .05], "ALERT": [.95, .85, .025],
              "CRISIS": [.95, .42, .025], "CRITICAL": [.9, .025, .025], "COLLAPSE": [.01, .01, .01]}


def cube_node(name, resource, x):
    return (f'DEF {name} Solid {{ translation {x} 0 .015 name "{name}" contactMaterial "wood" '
            f'children [ Shape {{ appearance PBRAppearance {{ baseColor {COLOURS[resource]} roughness .7 '
            'metalness 0 } geometry Box { size .03 .03 .03 } } ] '
            'boundingObject Box { size .03 .03 .03 } physics Physics { density -1 mass .014 } }')


class MatchReferee:
    def __init__(self, supervisor, root, settings, planar_pose):
        self.supervisor = supervisor
        self.root = root
        self.planar_pose = planar_pose
        self.primary_side = -1 if settings["placement"].startswith("south") else 1
        self.duration = settings["duration"]
        self.stability = settings["stability"]
        self.layout = settings["layout"]
        self.robots = [supervisor.getFromDef(name) for name in ("CHASSIS", "OPPONENT")]
        self.mechanisms = [[supervisor.getFromDef(prefix + part) for part in ("CARRIAGE", "LEFT_PAD", "RIGHT_PAD")]
                           for prefix in ("", "OP_")]
        self.cubes = {f"CUBE_{index}": (index, supervisor.getFromDef(f"CUBE_{index}")) for index in range(3)}
        self.active = list(self.cubes)
        self.respawn = {}
        self.cargo = {}
        self.deposited = set()
        self.containers = [{name: [] for name in RECIPES} for _ in self.robots]
        self.buildings = [Counter(), Counter()]
        self.bonuses = [set(), set()]
        self.stopped = set()
        self.boundary_touched = set()
        self.entered = [{}, {}]
        self.margins = [.65, .65]
        self.max_dwell = [0.0, 0.0]
        self.trace = []
        self.epoch = None
        self.stop_at = None
        self.serial = 3
        self.set_indicators()

    def set_indicators(self):
        for name in ("NORTH_STATUS", "SOUTH_STATUS"):
            self.supervisor.getFromDef(name).getField("baseColor").setSFColor(INDICATORS[territory(self.stability)])

    def event(self, event, **data):
        item = dict(time_s=round(self.now, 3), event=event, **data)
        self.trace.append(item)
        with (self.root / "referee-events.jsonl").open("a") as stream:
            stream.write(json.dumps(item) + "\n")

    def adjust(self, change):
        self.stability = max(0, min(100, self.stability + change))
        self.set_indicators()

    def stop(self, team, reason):
        if team in self.stopped:
            return
        path = self.root / ("referee-stop" if team == 0 else "referee-stop-opponent")
        temp = path.with_suffix(".tmp")
        temp.write_text(reason)
        temp.replace(path)
        self.stopped.add(team)
        self.event("referee_stop", player=team, reason=reason, pose=self.planar_pose(self.robots[team]))

    def check_footprints(self, footprints):
        occupied = []
        previous = self.entered
        for team, parts in enumerate(footprints):
            margin = min(min(.64 - abs(x), .54 - abs(y)) for part in parts for x, y in part)
            self.margins[team] = min(self.margins[team], margin)
            if margin <= 0:
                self.boundary_touched.add(team)
                self.stop(team, "Outer boundary")
            side = self.primary_side if team == 0 else -self.primary_side
            if any(y * side <= -.195 for part in parts for _, y in part):
                self.stop(team, "Opponent colony")
            contacts = {i for i, x in enumerate(SOURCES) if any(
                overlaps(part, footprint((x, 0, 1, 0), (-.1, .1, -.1, .1))) for part in parts)}
            occupied.append(contacts)
            if len(contacts) > 1:
                self.stop(team, "Two deposits occupied")
        for team, contacts in enumerate(occupied):
            for index in contacts & occupied[1 - team] - previous[team].keys():
                self.stop(team, f"Entered occupied deposit D{index + 1}")
            self.entered[team] = {i: previous[team].get(i, self.now) for i in contacts}
            oldest = max((self.now - when for when in self.entered[team].values()), default=0)
            self.max_dwell[team] = max(self.max_dwell[team], oldest)
            if oldest > 20:
                self.stop(team, "Deposit dwell exceeded 20 seconds")
        if any(overlaps(a, b) for a in footprints[0] for b in footprints[1]):
            for team in range(2):
                self.stop(team, "Robot contact")

    def resources(self):
        for name, (index, cube) in list(self.cubes.items()):
            if name in self.deposited:
                continue
            x, y, z = cube.getPosition()
            resource = self.layout[index]
            orientation = cube.getOrientation()
            outline = footprint((x, y, orientation[0], orientation[3]), (-.015, .015, -.015, .015))
            if self.active[index] == name:
                source_box = footprint((SOURCES[index], 0, 1, 0), (-.1, .1, -.1, .1))
                for team, rig in enumerate(self.mechanisms):
                    side = self.primary_side if team == 0 else -self.primary_side
                    jaw = [part.getPosition() for part in rig[1:]]
                    if (y * side > .09 and not overlaps(outline, source_box)
                            and all(hypot(x - p[0], y - p[1]) < .060 for p in jaw)
                            and team not in self.stopped):
                        self.active[index] = None
                        self.cargo[name] = team
                        self.adjust(EXTRACTION[resource])
                        self.respawn[index] = self.now + RESPAWN[territory(self.stability)]
                        self.bonuses[team].add("collect")
                        self.event("resource_extracted", player=team, source=index + 1, resource=resource)
                        break
            if name not in self.cargo:
                continue
            team = self.cargo[name]
            side = self.primary_side if team == 0 else -self.primary_side
            velocity = cube.getVelocity()
            if (team in self.stopped or not .010 <= z <= .023
                    or hypot(*velocity[:2]) > .012 or abs(velocity[2]) > .012):
                continue
            station = next((name for name in RECIPES if overlaps(outline, footprint(
                (side * STATIONS[name], side * STATION_Y, 1, 0), (-.075, .075, -.075, .075)))), None)
            if station is None:
                continue
            # Test the pad tips. The jaw hinges are about 44 mm behind the pads,
            # so measuring to a hinge can count a cube that is still held.
            tips = []
            for sign, part in zip((1, -1), self.mechanisms[team][1:]):
                px, py, c, s = self.planar_pose(part)
                tips.append((px + sign * .0035 * c + .044 * s, py + sign * .0035 * s - .044 * c))
            if any(hypot(x - tx, y - ty) < .026 for tx, ty in tips):
                continue
            self.deposited.add(name)
            contents = self.containers[team][station]
            contents.append(name)
            self.bonuses[team].add("deposit")
            self.event("resource_deposited", player=team, station=station, resource=resource,
                       cube_m=[round(x, 4), round(y, 4), round(z, 4)])
            counts = Counter(self.layout[self.cubes[entry][0]] for entry in contents)
            recipe = RECIPES[station]
            if all(counts[kind] >= count for kind, count in recipe.items()):
                required = recipe.copy()
                for entry in contents.copy():
                    kind = self.layout[self.cubes[entry][0]]
                    if required.get(kind, 0):
                        required[kind] -= 1
                        self.cubes.pop(entry)[1].remove()
                        contents.remove(entry)
                self.buildings[team][station] += 1
                self.bonuses[team].add("construct")
                self.adjust(EFFECTS[station])
                self.event("construction", player=team, station=station)
        for index, deadline in list(self.respawn.items()):
            if self.now >= deadline and not any(index in team for team in self.entered):
                name = f"CUBE_{self.serial}"
                self.serial += 1
                self.supervisor.getRoot().getField("children").importMFNodeFromString(
                    -1, cube_node(name, self.layout[index], SOURCES[index]))
                self.cubes[name] = (index, self.supervisor.getFromDef(name))
                self.active[index] = name
                del self.respawn[index]
                self.event("resource_respawn", source=index + 1)

    def tick(self, time):
        if self.epoch is None:
            start = self.root / "match-start"
            if not start.exists() or not start.stat().st_size:
                return False
            self.epoch = float(start.read_text())
            for bonuses in self.bonuses:
                bonuses.add("launch")
        self.now = time - self.epoch
        if self.stop_at is None:
            parts = [robot_footprints(self.planar_pose(body), [self.planar_pose(node) for node in nodes])
                     for body, nodes in zip(self.robots, self.mechanisms)]
            self.check_footprints(parts)
            self.resources()
            if self.now >= self.duration or self.stability <= 0:
                self.stop_at = self.now
                for team in range(2):
                    self.stop(team, "Match time elapsed" if self.stability else "Territory collapsed")
        if self.stop_at is None or self.now < self.stop_at + .32:
            return False
        band = territory(self.stability)
        scores = []
        for team, (buildings, bonuses) in enumerate(zip(self.buildings, self.bonuses)):
            value = sum(count * prosperity(name, band) for name, count in buildings.items())
            candidates = sorted(bonuses - {"launch"})
            verified = BONUSES["launch"] if "launch" in bonuses else 0
            scores.append(dict(prosperity=value, launch_bonus=verified, subtotal=value + verified,
                               potential_notification_bonuses=sum(BONUSES[key] for key in candidates),
                               potential_bonuses=candidates, buildings=dict(buildings)))
        result = dict(case="match", seconds=round(self.stop_at, 3), end_reason="collapse" if not self.stability else "time",
                      layout=self.layout, final_stability=self.stability, scores=scores, trace=self.trace,
                      minimum_boundary_margin_m=self.margins, maximum_deposit_dwell_s=self.max_dwell,
                      boundary_touches=sorted(self.boundary_touched))
        (self.root / "match-result.json").write_text(json.dumps(result, indent=2))
        return True
