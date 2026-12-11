#!/usr/bin/python3
from math import pi

class TiledMap(object):
  STEP = 2.0
  TILES = {
    0: {'v': [0, 1],
        'e': [
              [1, 0, STEP*pi/4.0]
             ]
       },
    1: {'v': [1, 2, 3],
        'e': [
              [1, 3, STEP],
              [1, 2, STEP*pi/4.0]
             ]
       },
    2: {'v': [0, 1, 2, 3],
        'e': [
              [0, 3, STEP*pi/4.0],
              [1, 2, STEP*pi/4.0]
             ]
       },
    3: {'v': [0, 1, 2, 3],
        'e': [
              [0, 3, STEP*pi/4.0],
              [1, 3, STEP],
              [2, 3, STEP*pi/4.0]
             ]
       },
    4: {'v': [1, 3],
        'e': [
              [1, 3, STEP]
             ]
       },
    5: {'v': [1, 2, 3],
        'e': [
              [1, 3, STEP],
              [2, 3, STEP*pi/4.0]
             ]
       },
    6: {'v': [0, 1, 2, 3],
        'e': [
              [1, 2, STEP*pi/4.0],
              [3, 0, STEP*pi/4.0]
             ]
       },
    7: {'v': [0, 1, 2, 3],
        'e': [
              [1, 0, STEP*pi/4.0],
              [1, 3, STEP],
              [1, 2, STEP*pi/4.0]
             ]
       },
    8: {'v': [1, 2, 3],
        'e': [
              [2, 1, STEP*pi/4.0],
              [2, 3, STEP*pi/4.0]
             ]
       },
    9: {'v': [0, 1, 2, 3],
        'e': [
              [1, 3, STEP],
              [0, 2, STEP]
             ]
       },
   10: {'v': [0, 1, 2, 3],
        'e': [
              [1, 0, STEP*pi/4.0],
              [1, 3, STEP],
              [2, 3, STEP*pi/4.0]
             ]
       },
   11: {'v': [0, 1, 3],
        'e': [
              [1, 0, STEP*pi/4.0],
              [3, 0, STEP*pi/4.0]
             ]
       }
  }
  VERTICES = {
    0: (0.0, STEP/2),
    1: (STEP/2, 0.0),
    2: (STEP, STEP/2),
    3: (STEP/2, STEP)
  }
  
  def __init__(self):
    '''Tiled map'''
    self.map = {'vertices': {}, 'edges': {}}
    self.width = 0
    self.height = 0
    self._w = 0
    self._h = 0
    self._img = None
    self._fig = None

  def load(self, filename, img=None):
    '''Load map

    Inputs:
      filename - Map filename (*.tmx or *.csv).
      img - Image filename (*.png).
    '''
    MASKED = 0xFFFFFFFF
    VALUED = 0x0FFFFFFF
    FLIP_H = 0x80000000
    FLIP_V = 0x40000000
    FLIP_D = 0x20000000
    
    self._img = img
  
    data = []
    
    if filename.endswith('.csv'):
      import csv
      
      with open(filename, newline='') as f:
        reader = csv.reader(f)
        data = [[int(x) & MASKED for x in row] for row in reader]
    elif filename.endswith('.tmx'):
      import xml.etree.ElementTree as et
      
      if self._img is None:
        try:
          import os
          
          self._img = f'{filename[:-4]}.png'
          if not os.path.exists(self._img) or os.path.getmtime(filename) > os.path.getmtime(self._img):
            import subprocess
          
            print(f'Converting {filename} to {self._img} ...')
            cmd = ['tmxrasterizer', filename, self._img]
            subprocess.run(cmd, check=True)
        except (subprocess.CalledProcessError, ImportError):
          self._img = None

      tree = et.parse(filename)
      
      root = tree.getroot()
      w = int(root.attrib.get('width'))
      
      try:
        gid0 = int(root.find('tileset').attrib.get('firstgid'))
      except:
        gid0 = 0
      
      for i, x in enumerate(root.find('layer/data').text.strip().split(',')):
        if (i % w) == 0:
          data.append([])
        data[-1] += [(int(x) - gid0) & MASKED,]

    self.map = {'vertices': {}, 'edges': {}}
    
    self._w, self._h = 0, len(data)
    for i, row in enumerate(data):
      self._w = len(row)
      for j, col in enumerate(row):
        gid = col & VALUED
        if gid == VALUED: # None
          continue
        
        flip_h = (col & FLIP_H) != 0
        flip_v = (col & FLIP_V) != 0
        flip_d = (col & FLIP_D) != 0
        
        order = [0, 1, 2, 3]
        if flip_h:
          order = [order[2], order[1], order[0], order[3]]
        if flip_v:
          order = [order[0], order[3], order[2], order[1]]
        if flip_d:
          order = [order[3], order[2], order[1], order[0]]
        
        tile = self.TILES[gid]
        
        def getPid(u):
          if u < 3:
            pid = j*2*(self._h+1) + u*(self._h+1) + i + 1
          else:
            pid = j*2*(self._h+1) + (self._h+1) + i
          return pid
        
        for v in tile['v']:
          u = order[v]
          
          pid = getPid(u)
          
          p = self.VERTICES[u]
          pos = (p[0] + j*self.STEP, p[1] + (self._h-1-i)*self.STEP)
          
          self.map['vertices'][pid] = pos
          
        for e in tile['e']:
          pidA = getPid(order[e[0]])
          pidB = getPid(order[e[1]])
          if pidA not in self.map['edges']:
            self.map['edges'][pidA] = []
          self.map['edges'][pidA] += [pidB, e[2],]
    
    self.width = self._w*self.STEP
    self.height = self._h*self.STEP
    
  def print(self):
    '''Print map data'''
    from pprint import pprint
    pprint(self.map)
    
  def plot(self, vertices=False, edges=False, labels=False, image=True, path=None, store=None):
    '''Plot map

    Inputs:
      vertices - Plot vertices.
      edges - Plot edges.
      labels - Plot labels of vertices.
      image - Plot image.
      path - Path as a list of vertices from start to goal.
      store - Store filename (*.png or *.pdf). If None, figure is shown.
    '''
    import matplotlib.pyplot as plt
    
    if self._fig is not None:
      plt.close(self._fig)
    
    self._fig = plt.figure(figsize=(self._w+2, self._h+2))
    self._fig.add_axes([1/(self._w+2), 1/(self._h+2), self._w/(self._w+2), self._h/(self._h+2)])
    
    if image and self._img is not None:
      import matplotlib.image as mpi
      
      img = mpi.imread(self._img)
      plt.imshow(img, extent=[0, self.width, 0, self.height])

    if vertices:
      for pid, pos in self.map['vertices'].items():
        plt.plot(pos[0], pos[1], 'co')
        plt.text(pos[0], pos[1], f'{pid}', fontsize=8, color='black', ha='left', va='bottom', bbox=dict(facecolor='yellow', edgecolor='black', boxstyle='round,pad=0.15'))
      
    if edges:
      for pid, edge in self.map['edges'].items():
        pA = self.map['vertices'][pid]
        for i in range(len(edge)//2):
          if edge[2*i] != 0:
            pB = self.map['vertices'][edge[2*i]]
            plt.plot([pA[0], pB[0]], [pA[1], pB[1]], 'm-')
            plt.arrow(pA[0], pA[1], (pB[0]-pA[0])*0.3, (pB[1]-pA[1])*0.3, width=0.05, color='m')
    
    if labels:
      for pid, pos in self.map['vertices'].items():
        plt.text(pos[0], pos[1], f'{pid}', fontsize=10, color='k', ha='left', va='bottom', bbox=dict(facecolor='lightcyan', edgecolor='k', boxstyle='round,pad=0.15'))
        
    if path is not None:
      x, y = [], []
      for pid in path:
        p = self.map['vertices'].get(pid)
        if p is None:
          raise ValueError(f'Invalid vertex ({pid}) in path.')
        x.append(p[0])
        y.append(p[1])
      if len(path):
        plt.plot(x[0], y[0], 's', c='orange', ms=16)
        plt.plot(x[-1], y[-1], '*', c='orange', ms=28)
        plt.plot(x, y, 'o-', c='orange', lw=3, ms=12)
        
    plt.axis('image')
    plt.xlim(0, self.width)
    plt.ylim(0, self.height)
    plt.xlabel('$x$ [m]')
    plt.ylabel('$y$ [m]')
    
    if store is None:
      plt.show()
    else:
      plt.savefig(store, dpi=150)



if __name__ == '__main__':
  tm = TiledMap()

  ## Load map
  tm.load('map_ams1.tmx')
  #tm.load('map_ams1.tmx', 'map_ams1.png') # Alternative 1, use File/Export As Image... in Tiled
  #tm.load('map_ams1.csv', 'map_ams1.png') # Alternative 2, use File/Export and File/Export As Image... in Tiled

  ## Plot map
  tm.plot(labels=True, store='_map_ams1.png')

  ## Map data
  tm.print()
  tm.map['edges']
  tm.map['vertices']
  tm.width # Map width (in meters)
  tm.height # Map height (in meters)
  
  ## Plot path on map
  tm.plot(labels=True, path=[14, 15, 16, 30, 43], store='_map_ams1_path.png')
