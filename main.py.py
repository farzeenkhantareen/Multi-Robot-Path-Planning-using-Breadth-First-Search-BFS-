"""
Assignment 1:

STATE REPRESENTATION:
    Each state is a tuple: (x, y, checkpoint_index, time)
    - (x, y): current position of the robot
    - checkpoint_index: index of the next checkpoint to visit (0..K),
      where K means all checkpoints have been visited (ready to go to goal).
    - time: discrete time step (used for collision checking against reservations)

SEARCH ALGORITHM:
    Breadth-First Search (BFS) over the 4D state space (x, y, checkpoint_index, time).
    BFS is appropriate because all moves (including wait) cost exactly 1 unit of energy,
    making the cost uniform. BFS guarantees the shortest (minimum-energy) path.

HEURISTIC:
    None. Pure BFS. No heuristic is used.

COLLISION AVOIDANCE:
    Priority-based planning: robots are sorted by descending priority.
    Each robot's path is planned after recording all (x, y, t) reservations of
    higher-priority robots. A cell (x, y) at time t is treated as blocked if any
    higher-priority robot occupies it at that time.
"""

from collections import deque


def parse_input(filename="input.txt"):
    with open(filename, "r") as f:
        lines = [line.rstrip('\n') for line in f.readlines()]

    idx = 0
    N, M = map(int, lines[idx].split())
    idx += 1

    grid = []
    for i in range(N):
        grid.append(lines[idx])
        idx += 1

    R = int(lines[idx])
    idx += 1

    robots = []
    for _ in range(R):
        robot_id, priority, energy = map(int, lines[idx].split())
        idx += 1
        sx, sy = map(int, lines[idx].split())
        idx += 1
        gx, gy = map(int, lines[idx].split())
        idx += 1
        K = int(lines[idx])
        idx += 1
        checkpoints = []
        for _ in range(K):
            cx, cy = map(int, lines[idx].split())
            idx += 1
            checkpoints.append((cx, cy))
        robots.append({
            "id": robot_id,
            "priority": priority,
            "energy": energy,
            "start": (sx, sy),
            "goal": (gx, gy),
            "checkpoints": checkpoints
        })

    return N, M, grid, robots


def get_cell(grid, N, x, y):
    #Return the cell character at (x, y). y=0 is bottom row.
    row = N - 1 - y
    return grid[row][x]


def get_neighbors(grid, N, M, x, y):
    """
    Returns list of (nx, ny) that the robot can move to from (x, y),
    respecting one-way constraints and grid bounds/obstacles.
    Also returns (x, y) itself for the 'wait' action.
    """
    cell = get_cell(grid, N, x, y)
    candidates = []

    if cell == '^':
        candidates = [(x, y + 1)]
    elif cell == 'v':
        candidates = [(x, y - 1)]
    elif cell == '<':
        candidates = [(x - 1, y)]
    elif cell == '>':
        candidates = [(x + 1, y)]
    else:
        # Free cell: all 4 neighbors + wait
        candidates = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]

    valid = []
    for (nx, ny) in candidates:
        if 0 <= nx < M and 0 <= ny < N:
            nc = get_cell(grid, N, nx, ny)
            if nc != 'X':
                valid.append((nx, ny))

    # Add wait action (only if current cell is not one-way, since one-way forces movement)
    # Actually: on a one-way cell, waiting is NOT allowed because the robot MUST move in the forced direction.
    # But if the forced direction is blocked/out of bounds, the robot is stuck (no valid action = no path).
    if cell not in ('^', 'v', '<', '>'):
        valid.append((x, y))  # wait

    return valid


def bfs_single_robot(grid, N, M, start, goal, checkpoints, energy_limit, reservations):
    """
    BFS over state (x, y, cp_idx, time).
    reservations: set of (x, y, t) that are blocked by higher-priority robots.
    Returns list of (x, y) positions from start to goal, or None if no path found.
    """
    K = len(checkpoints)
    sx, sy = start
    gx, gy = goal

    # State: (x, y, cp_idx, time)
    # cp_idx == K means all checkpoints visited, heading to goal
    start_state = (sx, sy, 0, 0)

    # visited: set of (x, y, cp_idx, time)
    visited = set()
    visited.add(start_state)

    # Queue stores (state, path)
    queue = deque()
    queue.append((start_state, [(sx, sy)]))

    while queue:
        (x, y, cp_idx, t), path = queue.popleft()

        # Check if we've reached goal with all checkpoints visited
        if cp_idx == K and x == gx and y == gy:
            return path

        if t >= energy_limit:
            continue

        neighbors = get_neighbors(grid, N, M, x, y)

        for (nx, ny) in neighbors:
            nt = t + 1

            # Check reservation
            if (nx, ny, nt) in reservations:
                continue

            # Update checkpoint index
            new_cp_idx = cp_idx
            if cp_idx < K and (nx, ny) == checkpoints[cp_idx]:
                new_cp_idx = cp_idx + 1

            new_state = (nx, ny, new_cp_idx, nt)
            if new_state not in visited:
                visited.add(new_state)
                queue.append((new_state, path + [(nx, ny)]))

    return None


def build_reservations(paths):
    #Build set of (x, y, t) from all paths of higher-priority robots.
    reservations = set()
    for path in paths:
        for t, (x, y) in enumerate(path):
            reservations.add((x, y, t))
    return reservations


def format_path(path):
    return " -> ".join(f"({x},{y})" for x, y in path)


def main():
    N, M, grid, robots = parse_input("input.txt")

    # Sort by descending priority
    sorted_robots = sorted(robots, key=lambda r: -r["priority"])

    planned_paths = {}  # robot_id -> path (list of (x,y))
    errors = {}         # robot_id -> error message
    all_higher_paths = []

    for robot in sorted_robots:
        rid = robot["id"]
        reservations = build_reservations(all_higher_paths)

        path = bfs_single_robot(
            grid, N, M,
            robot["start"],
            robot["goal"],
            robot["checkpoints"],
            robot["energy"],
            reservations
        )

        if path is None:
            errors[rid] = f"Error: No valid path found for Robot {rid}"
        else:
            planned_paths[rid] = path
            all_higher_paths.append(path)

    # Output in order of increasing Robot ID
    all_ids = sorted(r["id"] for r in robots)

    output_lines = []
    for i, rid in enumerate(all_ids):
        if rid in errors:
            output_lines.append(errors[rid])
        else:
            path = planned_paths[rid]
            T = len(path) - 1
            E = T
            output_lines.append(f"Robot {rid}:")
            output_lines.append(f"Path: {format_path(path)}")
            output_lines.append(f"Total Time: {T}")
            output_lines.append(f"Total Energy: {E}")

        if i < len(all_ids) - 1:
            output_lines.append("")

    with open("output.txt", "w") as f:
        f.write("\n".join(output_lines) + "\n")

    print("Done. Results written to output.txt")


if __name__ == "__main__":
    main()
