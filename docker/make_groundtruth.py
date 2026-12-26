#!/usr/bin/env python3
"""Rebuild labelled ground truth clouds from the Semantic-NeRF renderings.

STAND-IN for the authors' ground truth archive (fetch_groundtruth.py), for the
days when Google Drive refuses the download. ConceptGraphs made that archive
from the same public renderings (concept-graphs issue 18): 2D class images of
Sequence_1 were fused into a point cloud with GradSLAM. Here the pixels are
fused by majority vote in small voxels instead. The files have the same format,
so eval/findanything/replica_eval_sem.py reads both.

Usage: make_groundtruth.py SEMANTIC_NERF_ZIP OUT_DIR [SCENE ...]
SEMANTIC_NERF_ZIP is the public Dropbox archive linked in the README of
https://github.com/Harry-Zhi/semantic_nerf (6.8 GB).
"""
import os
import shutil
import sys
import tempfile
import zipfile

import cv2
import h5py
import numpy as np

SCENES = ['office_0', 'office_1', 'office_2', 'office_3', 'office_4',
          'room_0', 'room_1', 'room_2']
CLASSES = 102          # length of REPLICA_CLASSES in ConceptGraphs
STEP = 5               # every fifth of the 900 frames
VOXEL = 0.02           # metres
FOCAL, CX, CY = 320.0, 319.5, 239.5     # 640 x 480 pixels, 90 degrees


def read_image(archive, name):
    return cv2.imdecode(np.frombuffer(archive.read(name), np.uint8), cv2.IMREAD_UNCHANGED)


def fuse(archive, prefix):
    """Return points in the first camera frame, colours, labels and poses."""
    with archive.open(prefix + 'traj_w_c.txt') as f:
        text = f.read()
    poses = np.array(text.split(), dtype=float).reshape(-1, 4, 4)
    u, v = np.meshgrid(np.arange(640), np.arange(480))
    rays = np.stack([(u - CX) / FOCAL, (v - CY) / FOCAL, np.ones(u.shape)], -1)
    to_first = np.linalg.inv(poses[0])
    keys, counts = np.zeros(0, np.int64), np.zeros(0, np.int64)
    for i in range(0, len(poses), STEP):
        depth = read_image(archive, '{}depth/depth_{}.png'.format(prefix, i)) / 1000.0
        label = read_image(archive, '{}semantic_class/semantic_class_{}.png'.format(prefix, i))
        valid = depth > 0
        points = rays[valid] * depth[valid][:, None]
        pose = to_first @ poses[i]
        points = points @ pose[:3, :3].T + pose[:3, 3]
        cell = np.floor(points / VOXEL).astype(np.int64) + 2048
        if cell.min() < 0 or cell.max() > 4095:
            sys.exit('point outside the voxel grid in frame {}'.format(i))
        key = (((cell[:, 0] << 12 | cell[:, 1]) << 12 | cell[:, 2]) << 8
               | label[valid].astype(np.int64))
        new, number = np.unique(key, return_counts=True)
        merged, where = np.unique(np.concatenate([keys, new]), return_inverse=True)
        counts = np.bincount(where, np.concatenate([counts, number])).astype(np.int64)
        keys = merged
    order = np.lexsort((counts, keys >> 8))
    keys = keys[order]
    last = np.append(np.diff(keys >> 8) != 0, True)      # the most voted label
    keys = keys[last]
    cell = np.stack([keys >> 32 & 4095, keys >> 20 & 4095, keys >> 8 & 4095], -1) - 2048
    return (cell + 0.5) * VOXEL, keys & 255, poses


def save(folder, name, data):
    with h5py.File(os.path.join(folder, name + '.h5'), 'w') as f:
        f.create_dataset(name, data=data)


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    outer = zipfile.ZipFile(sys.argv[1])
    names = {os.path.basename(n): n for n in outer.namelist()}
    for scene in sys.argv[3:] or SCENES:
        with tempfile.TemporaryFile() as copy:
            with outer.open(names[scene + '.zip']) as nested:
                shutil.copyfileobj(nested, copy, 1 << 20)
            with zipfile.ZipFile(copy) as archive:
                points, labels, poses = fuse(archive, scene + '/Sequence_1/')
        sequence = os.path.join(sys.argv[2], scene.replace('_', ''), 'Sequence_1')
        clouds = os.path.join(sequence, 'saved-maps-gt', 'pointclouds')
        os.makedirs(clouds, exist_ok=True)
        np.savetxt(os.path.join(sequence, 'traj_w_c.txt'), poses.reshape(len(poses), 16))
        save(clouds, 'pc_points', points.astype(np.float32))
        save(clouds, 'pc_colors', np.zeros(points.shape, np.float32))
        save(clouds, 'pc_embeddings', np.eye(CLASSES, dtype=np.float32)[labels])
        print('{}: {} points, {} classes'.format(scene, len(points), len(np.unique(labels))),
              flush=True)


if __name__ == '__main__':
    main()
