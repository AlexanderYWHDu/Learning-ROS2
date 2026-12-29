"""旧练习和 Gazebo 脚本可在未运行 colcon 时直接复用新包的算法。"""
from pathlib import Path
import sys

package = Path(__file__).resolve().parents[2] / 'ros2_ws' / 'src' / 'mentorpi_preview'
sys.path.insert(0, str(package))
try:
    from mentorpi_preview.stop_logic import (
        CLEAR_FRAMES, RESUME, STOP, TIMEOUT, StopLogic, front_distance,
    )
finally:
    sys.path.pop(0)

__all__ = ['CLEAR_FRAMES', 'RESUME', 'STOP', 'TIMEOUT', 'StopLogic', 'front_distance']
