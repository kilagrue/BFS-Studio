"""Pipe stdout into bfs-cli from an empty output directory."""
import math
import json

for i in range(36):
    a = (1 - math.cos(i * math.pi / 18)) / 2
    print(json.dumps(dict(apiVersion=1, requestId=f'frame{i}', op='anatomy.render',
                          file=f'f{i:02}.png', width=464, height=832, yaw=-32,
                          rotations={'forearm_L': [-110*a, 0, 0]}, highlight='FJ3262')))
