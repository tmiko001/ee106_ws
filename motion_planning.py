from heapq import heappop, heappush
from itertools import count


def neighbors(current):
    return [
        (current[0] + 1, current[1]),
        (current[0] - 1, current[1]),
        (current[0], current[1] + 1),
        (current[0], current[1] - 1),
    ]

def heuristic_distance(candidate, goal):
    return abs(candidate[0] - goal[0]) + abs(candidate[1] - goal[1])

def get_path_from_A_star(start, goal, obstacles):
    # input  start: integer 2-tuple of the current grid, e.g., (0, 0)
    #        goal: integer 2-tuple  of the goal grid, e.g., (5, 1)
    #        obstacles: a list of grids marked as obstacles, e.g., [(2, -1), (2, 0), ...]
    # output path: a list of grids connecting start to goal, e.g., [(1, 0), (1, 1), ...]
    #   note that the path should contain the goal but not the start
    #   e.g., the path from (0, 0) to (2, 2) should be [(1, 0), (1, 1), (2, 1), (2, 2)]
    obstacles = set(obstacles)
    if goal in obstacles:
        return []

    order = count()
    open_list = [(heuristic_distance(start, goal), next(order), start)]
    past_cost = {start: 0}
    parent = {}
    closed = set()

    while open_list:
        _, _, current = heappop(open_list)
        if current in closed:
            continue
        if current == goal:
            path = []
            while current != start:
                path.append(current)
                current = parent[current]
            path.reverse()
            return path

        closed.add(current)
        for neighbor in neighbors(current):
            if neighbor in obstacles or neighbor in closed:
                continue
            tentative_cost = past_cost[current] + 1
            if tentative_cost < past_cost.get(neighbor, float('inf')):
                past_cost[neighbor] = tentative_cost
                parent[neighbor] = current
                estimate = tentative_cost + heuristic_distance(neighbor, goal)
                heappush(open_list, (estimate, next(order), neighbor))

    return []


from motion_planning import get_path_from_A_star

if __name__ == '__main__':
    start = (0, 0) # this is a tuple data structure in Python initialized with 2 integers
    goal = (-5, -2)
    obstacles = [(-2, 1), (-2, 0), (-2, -1), (-2, -2), (-4, -2), (-4, -3)]
    path = get_path_from_A_star(start, goal, obstacles)
    print(path)
