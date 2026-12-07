# grid_nav.py -- shared navigation core for the AGV final project.
# The SAME file runs in the pygame simulator (CPython) and on the ESP32 (MicroPython).
# It has no imports, no typing and no deque, so it is safe on the ESP32.
#
# Conventions
#   node    = (row, col); row 0 is the NORTH edge, col 0 is the WEST edge
#   heading = N, E, S, W = 0, 1, 2, 3        (turning right = +1)
#   command = 'F'  follow the line to the next node
#             'L'  turn 90 deg left in place   'R'  turn 90 deg right in place
#             'U'  turn 180 deg in place (U-turn)

ROWS = 3
COLS = 3
NODE_SPACING_CM = 30            # informational only (simulator scale)

N, E, S, W = 0, 1, 2, 3
HEADING_NAMES = "NESW"
_STEP = ((-1, 0), (0, 1), (1, 0), (0, -1))      # (d_row, d_col) for N, E, S, W
_TURN = (None, 'R', 'U', 'L')                   # indexed by (wanted - current) % 4

ARRIVED = "ARRIVED"
NO_PATH = "NO_PATH"


# ---------------------------------------------------------------- grid helpers
def in_grid(node):
    return 0 <= node[0] < ROWS and 0 <= node[1] < COLS


def step(node, heading):
    """The node one cell ahead of `node` when facing `heading` (may be off-grid)."""
    d = _STEP[heading]
    return (node[0] + d[0], node[1] + d[1])


def heading_of(a, b):
    """Heading you must face to go from node a to the ADJACENT node b."""
    for h in range(4):
        if step(a, h) == b:
            return h
    raise ValueError("nodes are not adjacent")


def turn_cmd(have, want):
    """'L', 'R', 'U', or None when already facing the wanted heading."""
    return _TURN[(want - have) % 4]


def apply_cmd(node, heading, cmd):
    """What one command does to the pose -> (node, heading). Simulator uses this."""
    if cmd == 'F':
        return step(node, heading), heading
    if cmd == 'R':
        return node, (heading + 1) % 4
    if cmd == 'L':
        return node, (heading + 3) % 4
    if cmd == 'U':
        return node, (heading + 2) % 4
    raise ValueError("unknown command")


# -------------------------------------------------------------------- planning
def bfs(start, goal, blocked=(), heading=N):
    """Shortest node path start..goal (both included) that avoids `blocked`.
    Returns None if there is no path. `heading` only breaks ties between equally
    short routes: straight ahead is tried first, then right, left, back."""
    if not in_grid(start) or not in_grid(goal) or goal in blocked:
        return None
    parent = {start: None}
    queue = [start]
    i = 0                                   # read index (cheaper than pop(0))
    while i < len(queue):
        node = queue[i]
        i += 1
        if node == goal:
            break
        for k in (0, 1, 3, 2):              # straight, right, left, back
            nxt = step(node, (heading + k) % 4)
            if in_grid(nxt) and nxt not in parent and nxt not in blocked:
                parent[nxt] = node
                queue.append(nxt)
    if goal not in parent:
        return None
    path = [goal]
    while path[-1] != start:
        path.append(parent[path[-1]])
    path.reverse()
    return path


def path_to_commands(path, heading):
    """Node path + current heading -> (list of commands, final heading).
    Each hop is [optional L/R/U turn] + 'F'."""
    cmds = []
    for a, b in zip(path, path[1:]):
        want = heading_of(a, b)
        t = turn_cmd(heading, want)
        if t:
            cmds.append(t)
        cmds.append('F')
        heading = want
    return cmds, heading


# ----------------------------------------------- mission loop (sonar + replan)
def navigate(node, heading, goal, do, blocked_ahead, blocked):
    """Drive from `node` (facing `heading`) to `goal`, one node at a time.

    do(cmd)          run 'F'/'L'/'R'/'U' (real motors, or the simulator animation)
    blocked_ahead()  True if the sonar sees an obstacle on the node directly ahead
    blocked          set of nodes believed blocked (pass set() or prior knowledge);
                     it is filled in as obstacles are discovered

    At every node: plan -> turn toward the next node -> ONE sonar check ->
    drive on, or mark that node blocked and replan. Ends when it arrives or when
    no path is left. Returns (ARRIVED | NO_PATH, node, heading)."""
    while node != goal:
        path = bfs(node, goal, blocked, heading)
        if path is None:
            return NO_PATH, node, heading
        nxt = path[1]
        want = heading_of(node, nxt)
        t = turn_cmd(heading, want)
        if t:
            do(t)
            heading = want
        if blocked_ahead():
            blocked.add(nxt)                # belief map learns; replan next loop
        else:
            do('F')
            node = nxt
    return ARRIVED, node, heading
