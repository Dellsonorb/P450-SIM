#!/usr/bin/env python
from __future__ import print_function

import subprocess
import sys
import xml.etree.ElementTree as ET

from brick_initial_discovery.stationary_urdf import normalize_ground_odom


def main():
    if len(sys.argv) < 2:
        raise SystemExit(
            'usage: build_stationary_search_urdf.py robot.xacro [args]')
    source = subprocess.check_output([
        'rosrun', 'bunker_aubo_description', 'sanitize_urdf_names.py'] +
        sys.argv[1:])
    root = normalize_ground_odom(ET.fromstring(source))
    encoded = ET.tostring(root, encoding='utf-8')
    if not isinstance(encoded, str):
        encoded = encoded.decode('utf-8')
    sys.stdout.write(encoded)


if __name__ == '__main__':
    main()
