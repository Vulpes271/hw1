#!/usr/bin/env python3
"""A* for the quickest route with right-angle corners and rotation time."""

from math import pi

from planning import Planning, run_examples


def _heading(dx, dy):
    """Cardinal directions as consecutive quarter-turns from east."""
    if dx:
        return 0 if dx > 0 else 2
    return 1 if dy > 0 else 3


class Planning3(Planning):
    LINEAR_SPEED = 1.0         # m/s
    ANGULAR_SPEED = 0.5        # rad/s

    def heuristic(self, node1_id, node2_id):
        """Translation time in the grid, with all rotations relaxed."""
        dx, dy = self._displacement(node1_id, node2_id)
        return (abs(dx) + abs(dy)) / self.LINEAR_SPEED

    def _start_state(self, node_id):
        # The task prescribes only a start node, so the first heading is free.
        return node_id, None

    def _node_id(self, state):
        return state[0]

    def _successors(self, state):
        node_id, arrival_heading = state
        vertices = self.tm.map['vertices']
        for neighbor, _ in self._outgoing(node_id):
            dx, dy = self._displacement(node_id, neighbor)
            travel_time = (abs(dx) + abs(dy)) / self.LINEAR_SPEED

            if dx and dy:
                # The robot enters the tile perpendicular to its side, moves
                # to its center, rotates 90 degrees, then leaves from the center.
                # A vertical tile side lies at a multiple of STEP in x.
                if vertices[node_id][0] % self.tm.STEP == 0:
                    departure, arrival = _heading(dx, 0), _heading(0, dy)
                else:
                    departure, arrival = _heading(0, dy), _heading(dx, 0)
                travel_time += (pi / 2) / self.ANGULAR_SPEED
            else:
                departure = arrival = _heading(dx, dy)

            if arrival_heading is not None:
                # If two allowed roads meet with different headings, turn at
                # their common node using the smaller angular displacement.
                turns = abs(departure - arrival_heading)
                travel_time += min(turns, 4 - turns) * (pi / 2) / self.ANGULAR_SPEED

            yield (neighbor, arrival), travel_time


if __name__ == '__main__':
    run_examples(Planning3, [
        ('map_ams1.csv', 296, 358),
        ('map_ex3_tile.csv', 1, 2),  # Left to top on the third tile of Fig. 4.
        ('map_ex3_tile.csv', 1, 5),  # The geometric crossing has no such turn.
        ('map_ams5.csv', 26, 628),
    ], 's')
