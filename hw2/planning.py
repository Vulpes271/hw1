#!/usr/bin/python3
from tiled_map import TiledMap
from math import *

class Planning(object):
  def __init__(self, tm):
    '''Planning

    Inputs:
      tm - map as TiledMap object
    '''
    self.tm = tm # Map

  def find_path(self, start_id, goal_id):
    '''Find the shortest path

    Inputs:
      start_id - Id of the start node.
      goal_id  - Id of the goal node.

    Outputs:
      path - A list of ordered nodes that lead from the start node to the goal node
             (including start and goal node) or an empty list if path is not found.
    '''
    path = []

    #tag_map = self.tm.map['edges']
    #tag_dets = self.tm.map['vertices']

    #TODO Implement path planning algorithm here ...

    return path

  def heuristic(self, node1_id, node2_id):
    '''Heuristic

    Inputs:
      node1_id - Id of the node 1.
      node2_id - Id of the node 2.

    Outputs:
      h - Heuristic value
    '''
    h = 0.0

    #TODO Calculate value of the heuristic here ...

    return h



if __name__ == '__main__':
  tm = TiledMap()
  tm.load('map_ams1.tmx')

  pp = Planning(tm)
  path = pp.find_path(14, 43)
  print(path)

  tm.plot(labels=True, path=path, store='_map_ams1_plan.png')
