#!/usr/bin/env python3
from controller import Supervisor
import random, math

TIME_STEP   = 32
SPEED       = 0.01
AVOID_DIST  = 1.0

sup       = Supervisor()
obs       = sup.getFromDef("DYNAMIC_OBSTACLE")
tfield    = obs.getField("translation")
rfield    = obs.getField("rotation")       # ← grab the rotation field

robot_defs = ["ROBOT1", "ROBOT2"]
robots      = [sup.getFromDef(d) for d in robot_defs if sup.getFromDef(d)]
robot_pos   = [r.getField("translation") for r in robots]

theta = random.random() * 2*math.pi

while sup.step(TIME_STEP) != -1:
    # compute candidate move
    x, y, z = tfield.getSFVec3f()
    dx, dz  = math.cos(theta)*SPEED, math.sin(theta)*SPEED
    nx, nz  = x+dx, z+dz

    # test collision
    collision = any(
        math.hypot(nx - rp.getSFVec3f()[0], nz - rp.getSFVec3f()[2]) < AVOID_DIST
        for rp in robot_pos
    )

    if collision:
        theta = random.random() * 2*math.pi
    else:
        tfield.setSFVec3f([nx, y, nz])
        # immediately snap orientation back to upright
        rfield.setSFRotation([0, 1, 0, 0])  

        if random.random() < 0.05:
            theta += (random.random()-0.5) * math.pi/2

