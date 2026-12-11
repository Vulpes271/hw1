#!/usr/bin/env python3
"""A* for the shortest directed route on a tiled map."""

from heapq import heappop, heappush
from itertools import count
from math import hypot, inf
from pathlib import Path

from tiled_map import TiledMap


class Planning:
    def __init__(self, tm):
        self.tm = tm

    def find_path(self, start_id, goal_id):
        """Return the optimal node sequence, or [] if there is no route."""
        path, _ = self.plan(start_id, goal_id)
        return path

    def plan(self, start_id, goal_id):
        """Return the node sequence and its cost in meters (seconds in 2 and 3)."""
        vertices = self.tm.map['vertices']
        if start_id not in vertices or goal_id not in vertices:
            return [], inf
        if start_id == goal_id:
            return [start_id], 0.0
        return self._astar(self._start_state(start_id), goal_id)

    def heuristic(self, node1_id, node2_id):
        """The straight-line distance is a lower bound on road length."""
        return hypot(*self._displacement(node1_id, node2_id))

    def _displacement(self, source, target):
        vertices = self.tm.map['vertices']
        x1, y1 = vertices[source]
        x2, y2 = vertices[target]
        return x2 - x1, y2 - y1

    def _outgoing(self, node_id):
        # TiledMap stores a flat list of (neighbor, length) pairs per node.
        entries = iter(self.tm.map['edges'].get(node_id, ()))
        return zip(entries, entries)

    def _start_state(self, node_id):
        return node_id

    def _node_id(self, state):
        return state

    def _successors(self, state):
        return self._outgoing(state)

    def _astar(self, start, goal_id):
        # Smaller h breaks equal-f ties toward the goal. The serial number
        # keeps the heap from having to compare the search states themselves.
        serial = count()
        h = self.heuristic(self._node_id(start), goal_id)
        queue = [(h, h, next(serial), 0.0, start)]
        best_cost = {start: 0.0}
        parent = {start: None}

        while queue:
            _, _, _, cost, state = heappop(queue)
            if cost != best_cost[state]:
                continue  # An improved entry has replaced this heap entry.

            if self._node_id(state) == goal_id:
                path = []
                while state is not None:
                    path.append(self._node_id(state))
                    state = parent[state]
                path.reverse()
                return path, cost

            for neighbor, transition_cost in self._successors(state):
                new_cost = cost + transition_cost
                if new_cost >= best_cost.get(neighbor, inf):
                    continue
                best_cost[neighbor] = new_cost
                parent[neighbor] = state
                h = self.heuristic(self._node_id(neighbor), goal_id)
                heappush(queue, (new_cost + h, h, next(serial), new_cost, neighbor))

        return [], inf


def run_examples(planner, cases, unit):
    """Load the supplied maps and print reproducible evaluation results."""
    for filename, start_id, goal_id in cases:
        tm = TiledMap()
        tm.load(str(Path(__file__).with_name(filename)))
        path, cost = planner(tm).plan(start_id, goal_id)
        result = f'{cost:.6f} {unit}' if path else 'no route'
        print(f'{filename}  {start_id} -> {goal_id}: {path}  ({result})')


if __name__ == '__main__':
    run_examples(Planning, [
        ('map_ams1.csv', 14, 43),
        ('map_ams1.csv', 53, 126),
    ], 'm')
