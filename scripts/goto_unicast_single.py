#!/usr/bin/env python
# Same as crazyflie_examples/goto_unicast.py, but flies only ONE drone.
# The other drones stay connected and stay on the ground.
#
# Usage (Crazyswarm2 server already running):
#   python3 goto_unicast_single.py            -> flies cf_1
#   python3 goto_unicast_single.py cf_3       -> flies cf_3

import sys

from crazyflie_py import Crazyswarm
import numpy as np


def main():
    Z = 0.5
    name = sys.argv[1] if len(sys.argv) > 1 else 'cf_1'

    swarm = Crazyswarm()
    timeHelper = swarm.timeHelper
    cf = swarm.allcfs.crazyflies[0]
    cf.takeoff(targetHeight=Z, duration=1.0+Z)
    timeHelper.sleep(1.5+Z)

    relative_positions = [
        [0, 0, Z],
        [0.5, 0, Z],
        [0.5, 0.5, Z],
        [0.0, 0.5, Z],
        [0.0, 0.0, Z],
    ]

    for relative_position in relative_positions:
        pos = np.array(cf.initialPosition) + np.array(relative_position)
        cf.goTo(pos, 0, 3.0)
        timeHelper.sleep(3.5)

    cf.land(targetHeight=0.02, duration=1.0+Z)
    timeHelper.sleep(1.0+Z)


if __name__ == '__main__':
    main()
