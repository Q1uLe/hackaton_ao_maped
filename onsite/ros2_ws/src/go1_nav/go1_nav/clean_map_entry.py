"""`ros2 run go1_nav clean_map ...` -> runs the standalone tools/clean_map.py."""

import os
import runpy
import sys

from ament_index_python.packages import get_package_share_directory


def main():
    path = os.path.join(get_package_share_directory('go1_nav'), 'tools', 'clean_map.py')
    sys.argv[0] = path
    runpy.run_path(path, run_name='__main__')
