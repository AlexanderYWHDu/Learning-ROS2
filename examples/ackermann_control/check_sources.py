"""Run the same check from an unbuilt project checkout."""
from pathlib import Path
import sys

package = Path(__file__).resolve().parents[2] / 'ros2_ws' / 'src' / 'mentorpi_bringup'
sys.path.insert(0, str(package))
try:
    from mentorpi_bringup.check_sources import BASELINE, BOARD, DRIVER, endpoints, main
finally:
    sys.path.pop(0)

__all__ = ['BASELINE', 'BOARD', 'DRIVER', 'endpoints', 'main']

if __name__ == '__main__':
    sys.exit(main())
