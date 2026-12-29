"""A* on a trinary Nav2 map. Cells are (column, row), counted from bottom left."""
import argparse
import csv
from dataclasses import dataclass
import heapq
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

DATA = Path(__file__).resolve().parents[1] / 'local_data'
START = (-1.17, .64)
GOAL = (1.17, .64)
RADIUS = .14 + .04   # Circumscribed circle about base_link plus extra clearance.
STRAIGHT = ((1, 0), (0, 1), (-1, 0), (0, -1))
DIAGONAL = ((1, 1), (-1, 1), (-1, -1), (1, -1))
SQRT2 = math.sqrt(2)


@dataclass
class Grid:
    free: np.ndarray
    resolution: float
    origin: tuple
    unknown: np.ndarray

    @classmethod
    def load(cls, filename):
        meta = yaml.safe_load(filename.read_text(encoding='utf8'))
        if meta['mode'] != 'trinary' or meta['origin'][2] != 0 or meta['resolution'] <= 0:
            raise ValueError('This exercise needs an axis-aligned trinary map with positive resolution')
        with Image.open(filename.parent / meta['image']) as image:
            # PGM rows point downwards. ROS map rows point upwards.
            pixels = np.flipud(np.asarray(image.convert('L')))
        intensity = pixels / 255.
        occupancy = intensity if meta['negate'] else 1. - intensity
        # Our map_saver_cli encodes unknown as 205. The saved free threshold
        # (0.25) alone would incorrectly accept 1 - 205/255 as free.
        free = (occupancy < meta['free_thresh']) & (pixels != 205)
        occupied = occupancy > meta['occupied_thresh']
        return cls(free, meta['resolution'], tuple(meta['origin'][:2]), ~(free | occupied))

    def cell(self, xy):
        return tuple(math.floor((v-o)/self.resolution) for v, o in zip(xy, self.origin))

    def world(self, cell):
        return tuple(o+(v+.5)*self.resolution for v, o in zip(cell, self.origin))


def inflate(free, resolution, radius):
    """Block every cell whose square is within radius of a nonfree square."""
    if not math.isfinite(radius) or radius < 0:
        raise ValueError('Radius must be finite and nonnegative')
    if radius == 0:
        return ~free
    h, w = free.shape
    if 2*radius >= min(h, w)*resolution:
        return np.ones_like(free)
    k = math.ceil(radius/resolution) + 1
    padded = np.pad(~free, k, constant_values=True)
    blocked = np.zeros_like(free)
    for dy in range(-k, k+1):
        for dx in range(-k, k+1):
            gap = math.hypot(max(0, abs(dx)-1), max(0, abs(dy)-1))
            if gap * resolution <= radius + 1e-12:
                blocked |= padded[k+dy:k+dy+h, k+dx:k+dx+w]
    return blocked


def octile(a, b):
    """Shortest distance in an empty eight-connected grid, in cells."""
    dx, dy = abs(a[0]-b[0]), abs(a[1]-b[1])
    return max(dx, dy) + (SQRT2-1) * min(dx, dy)


def neighbors(blocked, cell):
    x, y = cell
    height, width = blocked.shape
    for dx, dy in STRAIGHT + DIAGONAL:
        nx, ny = x+dx, y+dy
        if not (0 <= nx < width and 0 <= ny < height) or blocked[ny, nx]:
            continue
        if dx and dy and (blocked[y, nx] or blocked[ny, x]):
            continue  # Do not cut across an obstacle corner.
        yield (nx, ny), SQRT2 if dx and dy else 1.


@dataclass
class Search:
    path: list
    expanded: list
    cost: float


def astar(blocked, start, goal, heuristic=octile):
    height, width = blocked.shape
    for label, (x, y) in [('Start', start), ('Goal', goal)]:
        if not (0 <= x < width and 0 <= y < height):
            raise ValueError(label + ' outside map')
        if blocked[y, x]:
            raise ValueError(label + ' in obstacle, unknown space or clearance zone')

    g = {start: 0.}
    parent = {}
    expanded = []
    h = heuristic(start, goal)
    queue = [(h, h, 0., start)]
    while queue:
        _, _, cost, current = heapq.heappop(queue)
        if cost > g[current]:
            continue
        expanded.append(current)
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return Search(path[::-1], expanded, cost)

        for nxt, step in neighbors(blocked, current):
            new_g = cost + step
            if new_g + 1e-10 >= g.get(nxt, math.inf):
                continue
            g[nxt] = new_g
            parent[nxt] = current
            h = heuristic(nxt, goal)
            heapq.heappush(queue, (new_g + h, h, new_g, nxt))
    raise ValueError('No route between start and goal')


def save_path(grid, route):
    folder = DATA / 'astar'
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / 'path.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['x_m', 'y_m'])
        writer.writerows(grid.world(c) for c in route.path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start', nargs=2, type=float, default=START)
    parser.add_argument('--goal', nargs=2, type=float, default=GOAL)
    parser.add_argument('--radius', type=float, default=RADIUS)
    parser.add_argument('--check', action='store_true', help='Verify using Dijkstra, without RViz')
    args = parser.parse_args()
    try:
        grid = Grid.load(DATA / 'maps' / 'room.yaml')
        start, goal = grid.cell(args.start), grid.cell(args.goal)
        blocked = inflate(grid.free, grid.resolution, args.radius)
        if args.check:
            route = astar(blocked, start, goal)
            point = astar(~grid.free, start, goal)
            baseline = astar(blocked, start, goal, heuristic=lambda a, b: 0.)
            for name, result in [('Point', point), ('A*', route), ('Dijkstra', baseline)]:
                print(f'{name}: length={result.cost*grid.resolution:.3f} m, '
                      f'expanded={len(result.expanded)}, path cells={len(result.path)}')
            if not math.isclose(route.cost, baseline.cost) or any(blocked[y,x] for x,y in route.path):
                raise RuntimeError('Incorrect path cost or collision')
            save_path(grid, route)
            print('PASS astar: saved local_data/astar/path.csv')
        else:
            from astar_view import run
            run(grid, blocked, start, goal)
    except FileNotFoundError as exc:
        parser.error(f'{exc}. First run: bash simulation/run.sh slam --check')
    except (ValueError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
