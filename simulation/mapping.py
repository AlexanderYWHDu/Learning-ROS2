"""Observe SLAM Toolbox grids and save the completed lap as a Nav2 map."""
from pathlib import Path
import subprocess

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile


def check_room(grid):
    """Check the visible portions of four walls and the island in this test scene."""
    info = grid.info
    cells = np.asarray(grid.data).reshape(info.height, info.width)
    x = info.origin.position.x + (np.arange(info.width) + .5) * info.resolution
    y = info.origin.position.y + (np.arange(info.height) + .5) * info.resolution
    occupied = cells == 100
    # Allow a few cells for the scan matcher and rasterization.
    def coverage(along, normal, mask, start, end, offset):
        strip = mask[np.abs(normal - offset) < .10]
        samples = strip.any(axis=0)[(along > start) & (along < end)]
        return samples.mean() if len(samples) else 0.

    scores = {
        'north': coverage(x, y, occupied, -.8, 1.6, 2.04),
        'south': coverage(x, y, occupied, -1.6, 1.3, -.64),
        'east': coverage(y, x, occupied.T, -.2, 1.9, 1.74),
        'west': coverage(y, x, occupied.T, -.5, 1.6, -1.74),
        'island_front': coverage(x, y, occupied, -.47, .47, .5),
        'island_back': coverage(x, y, occupied, -.47, .47, .9),
    }
    if min(scores.values()) < .80:
        raise RuntimeError(f'Missing room edges: {scores}')
    return min(scores.values())


class MapRecorder:
    def __init__(self, node):
        self.log = node.get_logger()
        self.path = node.path
        self.snapshots = {}
        self.updates = 0
        self.first = None
        self.last = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self.receive, qos)

    def receive(self, grid):
        self.updates += 1
        self.last = grid
        for percent in (5, 50):
            if percent not in self.snapshots and self.path.progress >= self.path.total * percent / 100:
                self.snapshots[percent] = grid
        if self.first is None and np.count_nonzero(np.asarray(grid.data) == 0) > 500:
            self.first = grid
            self.log.info('First usable /map received')

    def save(self):
        if self.first is None or self.updates < 3:
            raise RuntimeError('Missing /map updates. Check /sim/scan and map → odom → base_link → lidar_frame.')
        for name, grid in [('start', self.first), ('finish', self.last)]:
            data = np.asarray(grid.data)
            free = np.count_nonzero(data == 0) * grid.info.resolution**2
            walls = np.count_nonzero(data == 100)
            self.log.info(f'{name}: {grid.info.width}x{grid.info.height}, free={free:.2f} m², occupied={walls}')
        if free < 7.0 or walls < 450:
            raise RuntimeError('Incomplete room map')
        score = check_room(self.last)
        self.log.info(f'Lowest visible edge coverage: {score:.0%}')
        folder = Path(__file__).resolve().parents[1] / 'local_data' / 'maps'
        folder.mkdir(parents=True, exist_ok=True)
        self.snapshots[100] = self.last
        frames = {}
        for percent, grid in self.snapshots.items():
            pos = grid.info.origin.position
            frames[f'grid{percent}'] = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
            frames[f'origin{percent}'] = [pos.x, pos.y, grid.info.resolution]
        np.savez_compressed(folder / 'lap.npz', **frames)
        subprocess.run(['/opt/ros/humble/lib/nav2_map_server/map_saver_cli',
                        '-t', '/map', '-f', 'room', '--fmt', 'pgm', '--free', '0.25', '--occ', '0.65',
                        '--ros-args', '-p', 'save_map_timeout:=5.0'],
                       cwd=folder, check=True, timeout=12)
        self.log.info(f'PASS saved {folder}/room.yaml and room.pgm')
