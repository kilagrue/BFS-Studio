"""Pipe stdout into bfs-cli in an empty directory for 36 fixed-camera PNGs.
Play stride00.png through stride35.png at 30 fps for one in-place walk cycle.
Atlas credit and redistribution terms are in anatomy/README.md.
"""
import json
import math

# Every third frame: hip X, knee X and absolute foot pitch in degrees.
# Heel strike, loading, mid-stance, toe-off, swing and heel preparation.
KEYS = [
    (-19, 6, -10), (-17, 14, -2), (-9, 9, 0), (1, 3, 0),
    (9, 5, 4), (12, 11, 12), (6, 28, 20), (-7, 46, 24),
    (-19, 51, 18), (-24, 36, 9), (-24, 20, 1), (-21, 11, -6),
]


def leg(frame):
    # Periodic Catmull-Rom interpolation including the loop boundary.
    index, subframe = divmod(frame, 3)
    t = subframe / 3
    poses = [KEYS[(index + j) % len(KEYS)] for j in (-1, 0, 1, 2)]
    return [b + 0.5 * t * (c - a + t * (2*a - 5*b + 4*c - d
                                        + t * (3*(b - c) + d - a)))
            for a, b, c, d in zip(*poses)]


def stride(frame):
    phase = math.tau * frame / 36
    twist = 4 * math.cos(phase)
    rotations = {'pelvis': [0, -twist, 0], 'L5': [3, twist, 0],
                 'L2': [0, twist, 0], 'head': [-3, -twist, 0]}
    for side, offset in [('L', 0), ('R', 18)]:
        hip, knee, pitch = leg(frame + offset)
        rotations['thigh_' + side] = [hip, 0, 0]
        rotations['shin_' + side] = [knee, 0, 0]
        rotations['foot_' + side] = [pitch - hip - knee, 0, 0]
        swing = math.cos(phase + math.tau * offset / 36 + 0.13)
        rotations['upperArm_' + side] = [4 + 21 * swing, 0, 0]
        rotations['forearm_' + side] = [-15 + 9 * swing, 0, 0]
        for finger, bend in zip(('index', 'middle', 'ring', 'little'), (12, 16, 20, 24)):
            for segment, factor in [('proximal', 1), ('middle', 1.3), ('distal', .6)]:
                rotations[f'{finger}_finger_{segment}_{side}'] = [-bend*factor, 0, 0]
    return rotations


if __name__ == '__main__':
    for i in range(36):
        name = f'stride{i:02}'
        print(json.dumps(dict(apiVersion=1, requestId=name, op='anatomy.render',
                              file=name + '.png', width=480, height=800, yaw=-64,
                              pitch=2, fixedFrame=True, ground=True, limits='clamp',
                              pronation={'L': 78, 'R': 78}, rotations=stride(i))))
