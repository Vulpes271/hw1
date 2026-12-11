#!/usr/bin/env python3
"""A* for the quickest route on straight roads and circular arcs."""

from planning import Planning, run_examples


class Planning2(Planning):
    STRAIGHT_SPEED = 1.0       # m/s
    ARC_SPEED = 0.5            # m/s

    def heuristic(self, node1_id, node2_id):
        """Lower bound that uses the grid displacement and straight-line speed."""
        dx, dy = self._displacement(node1_id, node2_id)
        # A quarter-circle costs more time than its displacement in both axes
        # at the straight-line speed (pi seconds for 1 m + 1 m).
        return (abs(dx) + abs(dy)) / self.STRAIGHT_SPEED

    def _successors(self, state):
        for neighbor, length in self._outgoing(state):
            dx, dy = self._displacement(state, neighbor)
            # Adjacent tile-side midpoints form an arc. Opposite sides form
            # a straight road. The supplied weight is the actual road length.
            speed = self.ARC_SPEED if dx and dy else self.STRAIGHT_SPEED
            yield neighbor, length / speed


if __name__ == '__main__':
    run_examples(Planning2, [
        ('map_ams1.csv', 53, 126),
        ('map_ams1.csv', 296, 358),
    ], 's')
