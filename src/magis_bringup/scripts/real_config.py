#!/usr/bin/env python3
"""Read one value of config/real.yaml for the Makefile.

  real_config.py mocap.receiver.body_names [FILE]     -> camera,drone1,drone2,drone3,drone4,aruco_marker1
  real_config.py mocap.receiver.world_offset [FILE]   -> 0.0,0.0,0.0   (lists are comma separated)

Prints nothing and exits 1 when the key is missing, so a Makefile can fall back to its own default.
"""
import os
import sys

import yaml

DEFAULT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "real.yaml")


def main(argv):
    if not argv:
        sys.exit(__doc__)
    node = yaml.safe_load(open(argv[1] if len(argv) > 1 else DEFAULT_FILE)) or {}
    for part in argv[0].split("."):
        if not isinstance(node, dict) or part not in node:
            return 1
        node = node[part]
    print(",".join(str(v).lower() if isinstance(v, bool) else str(v) for v in node) if isinstance(node, list)
          else str(node).lower() if isinstance(node, bool) else node)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
