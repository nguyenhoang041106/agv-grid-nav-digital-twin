# sim_core.py -- headless simulator for the AGV (no pygame, plain Python 3).
# It uses grid_nav.py UNCHANGED: grid_nav.navigate() does all the thinking,
# this file only plays the role of the "real world" (motors + sonar + hidden map).
#
# Later the pygame UI can either wrap World.do() to animate each command,
# or simply replay World.events after a run.

import os
import random
import sys

try:
    import grid_nav
except ImportError:                         # grid_nav.py sits one folder up
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    import grid_nav


class Result:
    """What one run() produced. Plain attributes so the group can print them."""

    def __init__(self, status, log, sonar_checks, moves, turns, learned, node, heading):
        self.status = status                # grid_nav.ARRIVED or grid_nav.NO_PATH
        self.log = log                      # every command sent, in order
        self.sonar_checks = sonar_checks    # how often the sonar was read
        self.moves = moves                  # number of 'F' commands
        self.turns = turns                  # number of 'L'/'R'/'U' commands
        self.learned = learned              # obstacles the robot discovered (belief map)
        self.node = node                    # final (row, col)
        self.heading = heading              # final heading 0..3 (N E S W)

    def __repr__(self):                     # nice one-line summary for printing
        return ("Result(%s, node=%s, heading=%s, moves=%d, turns=%d, "
                "sonar=%d, learned=%s)" % (
                    self.status, self.node, grid_nav.HEADING_NAMES[self.heading],
                    self.moves, self.turns, self.sonar_checks,
                    sorted(self.learned)))


class World:
    """The simulated world: hidden true obstacles + the robot's pose.

    The robot (grid_nav.navigate) never sees self.obstacles directly;
    it only learns about them one node at a time through blocked_ahead().
    """

    def __init__(self, obstacles, start=(0, 0), heading=grid_nav.N, goal=None):
        # goal=None means "the far corner". It is worked out HERE, at call time,
        # so it follows grid_nav.ROWS / COLS even if they were changed after import.
        if goal is None:
            goal = (grid_nav.ROWS - 1, grid_nav.COLS - 1)
        if not grid_nav.in_grid(start) or not grid_nav.in_grid(goal):
            raise ValueError("start and goal must be on the grid")
        if start in obstacles:
            raise ValueError("start node may not be an obstacle")
        # note: the GOAL may be an obstacle -- the robot should then end NO_PATH
        self.obstacles = set(obstacles)     # hidden true map
        self.node = start
        self.heading = heading
        self.goal = goal
        self.belief = set()                 # robot's belief map, starts empty
        self.log = []                       # commands executed, in order
        self.events = []                    # (what, ...) tuples a UI can replay
        self.sonar_checks = 0
        self.moves = 0
        self.turns = 0
        self.events.append(('start', start, heading, goal))

    # ---- the two callbacks grid_nav.navigate() needs --------------------

    def do(self, cmd):
        """Execute one command, like the real motors would."""
        new_node, new_heading = grid_nav.apply_cmd(self.node, self.heading, cmd)
        if cmd == 'F':
            # navigate() always checks the sonar first, so these are real BUGS
            # if they ever happen -- that is why we raise instead of ignoring.
            if not grid_nav.in_grid(new_node):
                raise RuntimeError("drove off the grid at %s" % (self.node,))
            if new_node in self.obstacles:
                raise RuntimeError("crashed into obstacle at %s" % (new_node,))
            self.moves += 1
        else:
            self.turns += 1
        self.node, self.heading = new_node, new_heading
        self.log.append(cmd)
        self.events.append(('cmd', cmd, self.node, self.heading))

    def blocked_ahead(self):
        """One sonar ping: is the node directly ahead blocked?
        Only looks at that single node -- just like the real HC-SR04."""
        self.sonar_checks += 1
        ahead = grid_nav.step(self.node, self.heading)
        hit = ahead in self.obstacles       # off-grid ahead -> nothing there -> False
        self.events.append(('sonar', ahead, hit))
        return hit

    # ---- running a whole mission ----------------------------------------

    def run(self):
        """Let grid_nav.navigate() drive the robot; return a Result."""
        status, node, heading = grid_nav.navigate(
            self.node, self.heading, self.goal,
            self.do, self.blocked_ahead, self.belief)
        self.events.append(('done', status, node, heading))
        return Result(status, list(self.log), self.sonar_checks,
                      self.moves, self.turns, set(self.belief), node, heading)


def random_obstacles(count, start, seed=None):
    """`count` random obstacle nodes, never on `start` (the goal MAY be hit).
    Same seed -> same layout, so test runs are repeatable."""
    nodes = [(r, c) for r in range(grid_nav.ROWS) for c in range(grid_nav.COLS)
             if (r, c) != start]
    rng = random.Random(seed)
    rng.shuffle(nodes)
    return set(nodes[:count])


if __name__ == "__main__":
    # tiny demo: one obstacle in the middle, drive corner to corner
    w = World(obstacles={(1, 1)}, start=(0, 0), heading=grid_nav.S, goal=(2, 2))
    print(w.run())
    for ev in w.events:
        print(" ", ev)
