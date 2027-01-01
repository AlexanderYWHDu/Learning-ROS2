"""Run the installed RF2O on three synthetic corridors, without reading the robot."""
import os
from pathlib import Path
import random

from corridor import SCENES, scan
from probe import DOMAIN, centered, run_case, synthetic


def frames_for(scene):
    frames = synthetic()
    rng = random.Random(19)
    for i, msg in enumerate(frames):
        x = max(0, min(i - 5, 20)) * .01
        distances, _, _ = scan(scene, (x, 0., 0.))
        msg.range_max = 4.
        # Use the same sequence of tiny errors per beam across all scenes.
        msg.ranges = [float(d + rng.uniform(-.0005, .0005)) for d in distances]
    return [centered(m) for m in frames]


def main():
    if int(os.environ.get('ROS_DOMAIN_ID', '0')) == DOMAIN:
        raise RuntimeError('Choose an unused test domain distinct from the robot')
    os.environ.update(ROS_DOMAIN_ID=str(DOMAIN), ROS_LOCALHOST_ONLY='1')
    from ament_index_python.packages import get_package_prefix
    import rclpy
    package = 'rf2o_laser_odometry'
    binary = Path(get_package_prefix(package)) / 'lib' / package / (package + '_node')
    rclpy.init(args=[], domain_id=DOMAIN)
    node = rclpy.create_node('lesson19_corridor', enable_rosout=False,
                             start_parameter_services=False)
    try:
        for scene in SCENES:
            print('synthetic', scene, flush=True)
            try:
                x = run_case(node, binary, scene, frames_for(scene))
                print(f'error vs +20 cm = {x*100-20:+.2f} cm', flush=True)
            except (RuntimeError, ValueError) as error:
                print(f'No valid result: {error}', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
