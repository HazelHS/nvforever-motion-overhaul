"""Finish the paired slide and roll recoveries and separate the right vault legs.

Run once on the fresh single-file NVMB v4 import. Only the selected
air clips' quaternion and pelvis tracks change. Root trajectories, contact
samples, the matching database and all other clips remain untouched.
"""
import argparse
import struct
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("source", type=Path)
parser.add_argument("output", type=Path)
args = parser.parse_args()
if args.source.resolve() == args.output.resolve():
    parser.error("Keep the unmodified import as a separate file")
b = bytearray(args.source.read_bytes())
if b[:8] != struct.pack("<4sI", b"NVMB", 4):
    parser.error("Expected a single NVMB v4 file")
i = 8

def read(fmt):
    global i
    x = struct.unpack_from('<' + fmt, b, i)
    i += struct.calcsize('<' + fmt)
    return x[0] if len(x) == 1 else x

def string():
    return read(str(read('H')) + 's').decode()

def array(n, dtype):
    global i
    a = np.frombuffer(b, dtype, n, offset=i)
    i += a.nbytes
    return a


# NVMB v4 header, skeleton mapping and per-clip tracks.
tracks = []
for _ in range(read('I')):
    tracks.append(string().removeprefix('Bip01 '))
    string()
    string()
    if read('B'):
        read('3f')
    read('B')
pel, leg = read('If')
for _ in range(8):
    string()
expected = {
    "phase4_slide_L": 48, "phase4_slide_R": 48,
    "phase4_roll_L": 44, "phase4_roll_R": 44,
    "phase4_vault_R": 49,
}
for _ in range(read('I')):
    name = string()
    _, _, _, _, hz, n = read('BBfBfI')
    read('3f')
    array(read('I'), 'f')
    q = array(n * len(tracks) * 4, 'h').reshape(n, -1, 4)
    p = array(n * 3, 'f').reshape(n, 3)
    root = array(read('I') * 3, 'f')
    rise = array(read('I'), 'f')
    feet = array(read('I') * 6, 'f')

    # Apply model-space rotation deltas, or hinge-local changes for the knees.
    def bend(k, axis, degrees, local=False):
        j = tracks.index(k)
        delta = R.from_euler(axis, degrees[:, None], degrees=True)
        base = R.from_quat(q[:, j])
        r = base * delta if local else delta * base
        q[:, j] = np.rint(32767 * r.as_quat(canonical=True)).astype(np.int16)
    if name not in expected:
        continue
    if hz != 30 or n != expected.pop(name):
        parser.error(f"Unexpected sample rate or duration for {name}")
    f = np.arange(n)

    def ease(a, b):
        u = np.clip((f - a) / (b - a), 0, 1)
        return u * u * (3 - 2 * u)
    if name in ('phase4_slide_L', 'phase4_slide_R'):
        lead = name[-1]
        rear = 'R' if lead == 'L' else 'L'
        w = ease(6, 10) * ease(27, 20)
        for k, d in [('Pelvis', 17), ('Spine', 39), ('Spine1', 48), ('Spine2', 40), ('Neck', 27), ('Neck1', 22), ('Head', 14)]:
            bend(k, 'x', d * w)
        for k, d in [('Thigh', -11), ('Calf', 12), ('Foot', 10), ('Toe0', 10)]:
            bend(lead + ' ' + k, 'x', d * w, True)
        for k, d in [('Thigh', 6), ('Calf', -15), ('Foot', -10), ('Toe0', -10)]:
            bend(rear + ' ' + k, 'x', d * w)
        for k in ['UpperArm', 'Forearm', 'Hand']:
            bend(lead + ' ' + k, 'x', 21 * w)
        p[:, 2] -= 0.044 * w
    if name in ('phase4_roll_L', 'phase4_roll_R'):
        p[:, 2] -= np.interp(f, [0, 8, 11, 13, 15, 17, 19, 21, 24], [0, 0, 0.15, 0.33, 0.39, 0.28, 0.14, 0.045, 0])
        # Lower through the hip roll, then transfer support for the drive step.
        support = name[-1]
        drive = 'R' if support == 'L' else 'L'
        plant = ease(10, 14) * ease(20, 15)
        bend(support + ' Thigh', 'x', -18 * plant, True)
        bend(drive + ' Thigh', 'x', 11 * plant, True)
        for k in ['Spine', 'Spine1', 'Spine2', 'Neck', 'Neck1', 'Head']:
            bend(k, 'x', -16 * ease(11, 16) * ease(22, 16))
    if name == 'phase4_vault_R':
        for side, angle in [('L', 9), ('R', -14)]:
            for k in ['Thigh', 'Calf', 'Foot', 'Toe0']:
                bend(side + ' ' + k, 'y', angle * ease(0, 3) * ease(12, 5))
        continue

    lead = name[-1]
    rear = 'R' if lead == 'L' else 'L'

    def height(start, values):
        p[start:start+len(values), 2] = np.array(values) / 100 - .95

    def support(side, start, targets):
        # Match ankle height by rotating about the thigh flexion axis.
        # Preserve the lateral trajectory, ankle pitch and all bone lengths.
        thigh = tracks.index(side + ' Thigh')
        calf = tracks.index(side + ' Calf')
        for j, z in enumerate(targets, start):
            upper = R.from_quat(q[j, thigh])
            lower = R.from_quat(q[j, calf])
            shin = lower.apply([0., 0., -.409])
            target = z / 100 - (.95 + p[j, 2]) - shin[2]
            angle = 0.
            for _ in range(5):
                rot = upper * R.from_euler('x', angle)
                joint = rot.apply([0., 0., -.455])
                slope = np.cross(rot.apply([1., 0., 0.]), joint)[2]
                if abs(slope) < .04:
                    break
                angle += np.clip((target - joint[2]) / slope, -.18, .18)
            q[j, thigh] = np.rint(32767 * rot.as_quat(canonical=True)).astype(np.int16)

    if 'slide' in name:
        # The slide exits at source frame 20.1. Gather the trailing boot
        # first, then uncoil the torso while rising over nine source frames.
        src = [20, 21.24, 21.93, 22.52, 23.1, 23.75, 24.5, 25.6, 27, 28.6]
        for k in range(len(tracks)):
            r = Slerp(f, R.from_quat(q[:, k]))(src)
            q[20:30, k] = np.rint(32767*r.as_quat(canonical=True)).astype(np.int16)
        settle = ease(10, 18) * ease(27, 20)
        for k in ['Spine', 'Spine1', 'Spine2', 'Neck', 'Neck1', 'Head']:
            bend(k, 'x', -5 * settle)
        for k in ['UpperArm', 'Forearm', 'Hand']:
            bend(lead+' '+k, 'x', -6 * settle)
        bend(rear+' Calf', 'x', -11 * settle, True)
        p[:, 1] += .022 * settle
        height(20, [13, 16, 21, 27, 33, 39, 45, 51, 56, 60])
        support(rear, 17, [9]*11 + [10, 11])
        support(lead, 21, [7, 7, 8, 8, 9, 10, 12, 15, 17])
    else:
        # Leave inversion intact. Draw the lead heel under the centre
        # of mass and load it before the other leg drives through.
        height(11, [34, 32, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80])
        gather = ease(10, 13) * ease(18, 13)
        bend(lead+' Calf', 'x', -21*gather, True)
        for k in ['Foot', 'Toe0']:
            bend(lead+' '+k, 'x', -42*gather, True)
        for k in ['Spine', 'Spine1', 'Spine2', 'Neck', 'Neck1', 'Head']:
            bend(k, 'x', -18*ease(10, 14)*ease(19, 14))
        support(lead, 12, [16, 10, 10, 10, 10, 10, 10, 10, 10, 10])
        support(rear, 13, [24, 17, 14, 13, 12, 12, 13, 17])
if expected or i + 4 + struct.unpack_from("<I", b, i)[0] != len(b):
    parser.error("Incomplete Phase 4 bank")
args.output.write_bytes(b)
