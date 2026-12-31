"""Print a graph snapshot. Never start a driver or issue a motion command."""
from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from mentorpi_bringup.check_sources import main as check_sources


def report(context):
    # The launch entry point only displays the result. For exit codes use ros2 run.
    result = check_sources()
    message = {
        0: 'MATCH: five topic endpoints match the proposed idle graph.',
        1: 'DIFF: other endpoints are present or expected endpoints are missing.',
        2: 'UNKNOWN: could not inspect all five topics.',
    }[result]
    return [LogInfo(msg=message + ' Hardware safety unverified. No drivers started.')]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=report)])
