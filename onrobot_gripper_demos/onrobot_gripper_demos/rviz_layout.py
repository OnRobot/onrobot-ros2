"""Apply a robot_state_publisher frame prefix to the OnRobot RViz views."""

from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown


ROBOT_MODEL = 'rviz_default_plugins/RobotModel'
SYNCHRONIZED_ROBOT_MODEL = 'onrobot_gripper_rviz_plugins/SynchronizedRobotModel'


def prefix_robot_model(display, frame_prefix):
    """Keep the RViz slash convention for prefixes that end with a slash."""
    if not frame_prefix or frame_prefix.endswith('/'):
        display['TF Prefix'] = frame_prefix.removesuffix('/')
    else:
        display.update({'Class': SYNCHRONIZED_ROBOT_MODEL, 'TF Prefix': '',
                        'Literal Frame Prefix': frame_prefix})


def showcase_rviz_config(preset, frame_prefix, start_rviz):
    """Prepare a private copy of the preset for a prefixed RViz instance."""
    if not start_rviz or not frame_prefix:
        return preset, []

    preset = Path(preset)
    layout = yaml.safe_load(preset.read_text(encoding='utf-8'))
    manager = layout['Visualization Manager']
    for display in manager['Displays']:
        if display.get('Class') in (ROBOT_MODEL, SYNCHRONIZED_ROBOT_MODEL):
            prefix_robot_model(display, frame_prefix)
    options = manager['Global Options']
    view = manager['Views']['Current']
    if options.get('Fixed Frame') == 'base_link':
        options['Fixed Frame'] = frame_prefix + 'base_link'
    if view.get('Target Frame') == 'base_link':
        view['Target Frame'] = frame_prefix + 'base_link'

    directory = TemporaryDirectory(prefix='onrobot-rviz-')
    config = Path(directory.name) / preset.name
    config.write_text(yaml.safe_dump(layout, sort_keys=False), encoding='utf-8')
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda _: directory.cleanup())]))
    return str(config), [cleanup]
