"""Arena geometry in metres, derived from the scale 1:1 printed layout."""
from math import cos, sin

FIELD_HALF = (.65, .55)
LINE_Y = .20
SOURCES = (-.35, 0.0, .35)
STATIONS = {"RECYCLING": -.45, "INDUSTRY": -.225, "FARM": 0.0,
            "HABITAT": .225, "OBSERVATION": .45}
STATION_Y = .375
LINE_SENSOR_X = .150
SONAR_X = .050
SONAR_Y = -.074
RESOURCE_HALF = .10
STATION_HALF = .075
CUBE_HALF = .015
RACK_TIP_X = .106
RACK_TIP_Y = -.114
TRACK_WIDTH_M = .154
HALF_TYRE_WIDTH_M = .008
WHEEL_CENTRE_Y = TRACK_WIDTH_M / 2
CHASSIS_FOOTPRINTS = [(-.025, .169, -.066, .066),
                      (-.032, .032, WHEEL_CENTRE_Y - HALF_TYRE_WIDTH_M, WHEEL_CENTRE_Y + HALF_TYRE_WIDTH_M),
                      (-.032, .032, -WHEEL_CENTRE_Y - HALF_TYRE_WIDTH_M, -WHEEL_CENTRE_Y + HALF_TYRE_WIDTH_M), (.131, .149, -.009, .009)]
MECHANISM_FOOTPRINTS = [(-.022, .022, -.103, .11), (-.009, .009, -.054, .003),
                        (-.009, .009, -.054, .003)]


def footprint(position, bounds, side=1):
    x, y, c, s = (side * value for value in position)
    lo_x, hi_x, lo_y, hi_y = bounds
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((lo_x, lo_y), (hi_x, lo_y), (hi_x, hi_y), (lo_x, hi_y))]


def overlaps(first, second):
    for polygon in (first, second):
        for a, b in zip(polygon, polygon[1:3]):
            mx, my = b[1] - a[1], a[0] - b[0]
            left = [mx * x + my * y for x, y in first]
            right = [mx * x + my * y for x, y in second]
            if max(left) < min(right) or max(right) < min(left):
                return False
    return True


def robot_footprints(chassis, mechanism, side=1):
    return ([footprint(chassis, bounds, side) for bounds in CHASSIS_FOOTPRINTS]
            + [footprint(part, bounds, side) for part, bounds in zip(mechanism, MECHANISM_FOOTPRINTS)])


def box_at(x, y):
    """Classify a location in a colony-relative frame, including painted lines."""
    if abs(y) <= RESOURCE_HALF:
        for number, centre in enumerate(SOURCES, start=1):
            if abs(x - centre) <= RESOURCE_HALF:
                return f"D{number}"
    if abs(y - STATION_Y) <= STATION_HALF:
        for name, centre in STATIONS.items():
            if abs(x - centre) <= STATION_HALF:
                return name
    return None


def facing_box(x, y, heading, extension):
    # Robot forward is local +x. Robot right is local -y.
    return box_at(*gripper_point(x, y, heading, extension))


def resource_at(x, uncertainty):
    """Return a deposit only when the full estimated x interval fits."""
    for number, centre in enumerate(SOURCES, start=1):
        if abs(x - centre) + uncertainty <= RESOURCE_HALF:
            return f"D{number}"
    return None


def nearest_station(x, side, uncertainty):
    """Describe the candidate and whether the x interval spans a midpoint."""
    positions = ({f"D{i}": x for i, x in enumerate(SOURCES, 1)} if side == "resources" else STATIONS)
    ranked = sorted((abs(x - centre), name) for name, centre in positions.items())
    return ranked[0][1], ranked[1][0] - ranked[0][0] <= 2 * uncertainty


def gripper_point(x, y, heading, extension):
    side = RACK_TIP_Y - extension
    return (x + cos(heading) * RACK_TIP_X - sin(heading) * side,
            y + sin(heading) * RACK_TIP_X + cos(heading) * side)
