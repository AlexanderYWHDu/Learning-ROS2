"""Forward-only Hybrid A* for the MentorPi room. Distances in m, angles in rad."""
import argparse
import csv
from dataclasses import dataclass
import heapq
from itertools import count, product
import math
from typing import NamedTuple

from astar import DATA, GOAL, RADIUS, START, Grid, astar, inflate
from pursuit import MAX_STEER, WHEELBASE, rear_axle

MIN_RADIUS = WHEELBASE / math.tan(MAX_STEER)
STEP = .12
STEER_CHANGE_COST = .03  # Metres of equivalent cost for a 0 to 25 degree change.
STEERS = (0., -MAX_STEER/2, MAX_STEER/2, -MAX_STEER, MAX_STEER)


class Pose(NamedTuple):
    x: float
    y: float
    yaw: float


class Sample(NamedTuple):
    rear: Pose
    steer: float  # Steering on the interval ending at this sample.
    ds: float     # Rear axle arc length since the last sample.


@dataclass
class Route:
    samples: list
    expanded: list

    @property
    def length(self):
        return sum(p.ds for p in self.samples)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rear(p):
    x, y = rear_axle(*p)
    return Pose(float(x), float(y), p.yaw)


def center(p):
    return Pose(p.x + WHEELBASE/2 * math.cos(p.yaw),
                p.y + WHEELBASE/2 * math.sin(p.yaw), p.yaw)


def advance(p, steer, ds):
    """Exact rear-axle bicycle motion at constant steering."""
    k = math.tan(steer) / WHEELBASE
    yaw = p.yaw + k * ds
    if abs(k) < 1e-10:
        return Pose(p.x + ds*math.cos(p.yaw), p.y + ds*math.sin(p.yaw), p.yaw)
    return Pose(p.x + (math.sin(yaw) - math.sin(p.yaw))/k,
                p.y + (math.cos(p.yaw) - math.cos(yaw))/k, wrap(yaw))


def key(p):
    # Only the visited-state index is quantized. Never snap the simulated car.
    return round(p.x/.04), round(p.y/.04), round(p.yaw/math.radians(10)) % 36


def connectors(a, b):
    """Four turn-straight-turn candidates tangent to the two turning circles."""
    r = MIN_RADIUS
    for left, right in product((-1, 1), repeat=2):
        dx = b.x - a.x - r*(right*math.sin(b.yaw) - left*math.sin(a.yaw))
        dy = b.y - a.y + r*(right*math.cos(b.yaw) - left*math.cos(a.yaw))
        offset = r*(right-left)
        d = math.hypot(dx, dy)
        if d < abs(offset) or d < 1e-10:
            continue
        heading = math.atan2(dy, dx) - math.asin(offset/d)
        first = (left*(heading-a.yaw)) % math.tau
        last = (right*(b.yaw-heading)) % math.tau
        if max(first, last) > math.pi:
            continue  # Avoid long looping approaches.
        yield ((left*MAX_STEER, first*r), (0., math.sqrt(d*d-offset*offset)),
               (right*MAX_STEER, last*r))


def trace(p, segments, valid, spacing):
    """Reject a whole maneuver if any intermediate base_link sample is blocked."""
    samples = []
    for steer, distance in segments:
        if distance < 1e-10:
            continue
        n = math.ceil(distance / spacing)
        ds = distance / n
        for _ in range(n):
            # Reject an unsafe edge during search, while other candidates remain.
            if not valid(center(advance(p, steer, ds/2))):
                return None
            p = advance(p, steer, ds)
            if not valid(center(p)):
                return None
            samples.append(Sample(p, steer, ds))
    return samples


def plan(grid, blocked, start, goal, limit=12000):
    """Input poses refer to base_link. The search propagates the rear axle."""
    height, width = blocked.shape

    def valid(p):
        x, y = grid.cell(p[:2])
        return 0 <= x < width and 0 <= y < height and not blocked[y, x]

    for name, pose in (('Start', start), ('Goal', goal)):
        if not all(map(math.isfinite, pose)) or not valid(pose):
            raise ValueError(name + ' outside free space or in clearance zone')

    a, b = rear(start), rear(goal)
    spacing = min(.01, grid.resolution/2)

    def estimate(p):
        return max(math.hypot(b.x-p.x, b.y-p.y), MIN_RADIUS*abs(wrap(b.yaw-p.yaw)))

    # Keep parent links by unique node ID, even if a cheaper pose replaces a bin.
    ids = count()
    root = next(ids)
    nodes = {root: (None, [Sample(a, 0., 0.)])}
    queue = [(estimate(a), root, 0., a, 0.)]
    best = {key(a): 0.}
    expanded = []
    while queue and len(expanded) < limit:
        _, index, cost, p, previous = heapq.heappop(queue)
        if cost > best[key(p)]:
            continue
        expanded.append(center(p))

        # A tangent approach reaches the exact requested pose between lattice steps.
        remaining = estimate(p)
        if remaining < 1.55:
            shots = sorted(connectors(p, b), key=lambda s: sum(d for _, d in s))
            if remaining < 1e-9:
                shots = [()]
            for moves in shots:
                if sum(d for _, d in moves) > remaining + .50:
                    break
                tail = trace(p, moves, valid, spacing)
                if tail is None:
                    continue
                pieces = [tail]
                while index is not None:
                    index, part = nodes[index]
                    pieces.append(part)
                return Route([s for part in reversed(pieces) for s in part], expanded)

        for steer in STEERS:
            end = advance(p, steer, STEP)
            cell = key(end)
            g = cost + STEP + STEER_CHANGE_COST*abs(steer-previous)/MAX_STEER
            if g >= best.get(cell, math.inf) - 1e-10:
                continue
            segment = trace(p, [(steer, STEP)], valid, spacing)
            if segment is None:
                continue
            best[cell] = g
            child = next(ids)
            nodes[child] = index, segment
            heapq.heappush(queue, (g + estimate(end), child, g, end, steer))
    raise ValueError(f'No forward route found in {len(expanded)} expansions. Try another heading.')


def save(route):
    folder = DATA / 'hybrid'
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / 'path.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['x_m', 'y_m', 'yaw_rad', 'rear_x_m', 'rear_y_m', 'steer_rad', 'ds_m'])
        for p, steer, ds in route.samples:
            writer.writerow([*center(p), p.x, p.y, steer, ds])


def checked_plan(grid, blocked, start, goal):
    route = plan(grid, blocked, start, goal)
    end = center(route.samples[-1].rear)
    if math.dist(end[:2], goal[:2]) > 1e-6 or abs(wrap(end.yaw-goal.yaw)) > 1e-6:
        raise RuntimeError('Terminal pose mismatch')
    # Verify kinematic continuity and recheck both midpoints and endpoints.
    previous = route.samples[0].rear
    for p, steer, ds in route.samples[1:]:
        if not (0 < ds <= .010001 and abs(steer) <= MAX_STEER):
            raise RuntimeError('Invalid forward motion')
        predicted = advance(previous, steer, ds)
        if math.dist(predicted[:2], p[:2]) > 1e-7 or abs(wrap(predicted.yaw-p.yaw)) > 1e-7:
            raise RuntimeError('Discontinuous motion')
        for sample in (advance(previous, steer, ds/2), p):
            x, y = grid.cell(center(sample)[:2])
            if not (0 <= x < blocked.shape[1] and 0 <= y < blocked.shape[0]) or blocked[y, x]:
                raise ValueError('Route touches a blocked cell between samples')
        previous = p
    return route


def solve(grid, blocked, start, goal):
    baseline = astar(blocked, grid.cell(start[:2]), grid.cell(goal[:2]))
    route = checked_plan(grid, blocked, start, goal)
    save(route)
    return route, baseline


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name, xy in [('start', START), ('goal', GOAL)]:
        parser.add_argument('--'+name, nargs=3, type=float, metavar=('X', 'Y', 'DEG'),
                            default=(*xy, 0.))
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()

    def pose(values):
        x, y, deg = values
        if not all(map(math.isfinite, values)):
            parser.error('Expected finite coordinates and headings')
        return Pose(x, y, wrap(math.radians(deg)))

    try:
        grid = Grid.load(DATA/'maps'/'room.yaml')
        blocked = inflate(grid.free, grid.resolution, RADIUS)
        start, goal = pose(args.start), pose(args.goal)
        if args.check:
            route, baseline = solve(grid, blocked, start, goal)
            print(f'A* grid: {baseline.cost*grid.resolution:.3f} m')
            print(f'Hybrid rear: {route.length:.3f} m, expanded={len(route.expanded)}, '
                  f'min radius limit={MIN_RADIUS:.3f} m')
            print('Final base_link:', center(route.samples[-1].rear))
            print('Saved local_data/hybrid/path.csv')
        else:
            from astar_view import run
            from hybrid_view import HybridPlanner
            run(grid, blocked, start, goal, planner=HybridPlanner)
    except FileNotFoundError as exc:
        parser.error(f'{exc}. First run: bash simulation/run.sh slam --check')
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
