#!/usr/bin/env python3
"""SH5 maintenance bringup with both hands excluded from hardware and controllers.

Head RGB and PERFORMANCE depth are enabled together by default.
Use head_depth_mode:=NONE to disable depth.
All normal SH5 launch arguments remain available. Initial positioning has the
same behavior as the standard launch; use init_position:=false to skip it.
"""

import importlib.util
from pathlib import Path


def generate_launch_description():
    path = Path(__file__).with_name('ffw_sh5_follower_ai.launch.py')
    spec = importlib.util.spec_from_file_location('ffw_sh5_follower_ai', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description(enable_hands=False, head_depth_mode='PERFORMANCE')
