#!/usr/bin/env python3
"""Accuracy of finished maps for each class (CPU only).

Same steps as eval/findanything/replica_eval_sem.py (n_exclude=6), with a KD-tree
as the nearest-neighbour search. For each scene it also prints an upper limit:
the accuracy if every mapped object had the class that most of its points have in
the ground truth. The gap between the two values comes from the choice of the class
(image feature against text query), not from the segments or the geometry.

Usage: per_class.py [SCENE ...]          (scenes: office0 ... room2)
Environment as in run_demo.py: DATA_DIR, OUT_DIR, GT_DIR; and ALIGN_FRAME, the
frame of the first state of the trajectory. The authors' script uses 2, which is
the default here. If the first state belongs to frame 0, use ALIGN_FRAME=0 (see
"Test of this branch" in REPLICATION_LOG.md).
"""
import csv
import os
import sys

import h5py
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

import run_demo
from conceptgraphs.conceptgraph.dataset.replica_constants import (
    REPLICA_CLASSES, REPLICA_EXISTING_CLASSES)

NAMES = [REPLICA_CLASSES[i] for i in REPLICA_EXISTING_CLASSES]
EXCLUDED = [NAMES.index(n) for n in ('other', 'floor', 'wall', 'ceiling', 'door', 'window')]
QUERIES = '/opt/eval/text_queries'
ALIGN_FRAME = int(os.environ.get('ALIGN_FRAME', '2'))


def load_queries():
    queries = np.full((len(NAMES), 768), 1e-9)      # "other" has no query
    for i, name in enumerate(NAMES):
        path = os.path.join(QUERIES, name + '.txt')
        if os.path.exists(path):
            queries[i] = np.genfromtxt(path, delimiter=',')
    return queries / np.linalg.norm(queries, axis=1, keepdims=True)


def load_ground_truth(scene):
    """Points in the camera frame of image ALIGN_FRAME, and their labels."""
    folder = os.path.join(run_demo.ground_truth_dir(), scene, 'Sequence_1')

    def read(name):
        path = os.path.join(folder, 'saved-maps-gt', 'pointclouds', name + '.h5')
        with h5py.File(path, 'r') as f:
            return f[name][:]

    first = np.loadtxt(os.path.join(folder, 'traj_w_c.txt')).reshape(-1, 4, 4)[0]
    points = read('pc_points').reshape(-1, 3) @ first[:3, :3].T + first[:3, 3]
    to_existing = np.full(len(REPLICA_CLASSES), -1)
    to_existing[REPLICA_EXISTING_CLASSES] = np.arange(len(NAMES))
    labels = to_existing[read('pc_embeddings').reshape(len(points), -1).argmax(1)]
    poses = np.loadtxt(os.path.join(run_demo.sequence_dir(scene), 'traj.txt'))
    align = np.linalg.inv(poses.reshape(-1, 4, 4)[ALIGN_FRAME])
    return points @ align[:3, :3].T + align[:3, 3], labels


def load_map(scene):
    """Points, object number of each point, and one feature for each object."""
    folder = os.path.join(run_demo.OUT, scene)
    points, objects, features = [], [], []
    for name in sorted(os.listdir(folder)):
        if not (name.startswith('objectMap') and name.endswith('.csv')):
            continue
        with open(os.path.join(folder, name), newline='') as f:
            rows = list(csv.reader(f))[1:]
        mesh = os.path.join(folder, 'mesh_kf{:06d}.ply'.format(int(name[9:-4])))
        with open(mesh) as f:
            count = 0
            for line in f:
                if line.startswith('element vertex'):
                    count = int(line.split()[2])
                if line.startswith('end_header'):
                    break
            vertices = np.array([next(f).split() for _ in range(count)], dtype=float)
        for row in rows:
            own = vertices[:, 6] == int(row[0])
            if own.any():
                points.append(vertices[own, :3])
                objects.append(np.full(own.sum(), len(features)))
                feature = np.array(row[-768:], dtype=float)
                features.append(feature / np.linalg.norm(feature))
    pose = np.genfromtxt(os.path.join(folder, 'okvis2-slam-final_trajectory.csv'),
                         delimiter=',', skip_header=1)[0]
    points = np.concatenate(points) @ Rotation.from_quat(pose[4:8]).as_matrix().T + pose[1:4]
    return points * [1, -1, -1], np.concatenate(objects), np.array(features)


def scores(matrix, keep):
    """Points, recall and IoU of the classes in keep; then mAcc and f-mIoU."""
    matrix = matrix[np.ix_(keep, keep)]
    hits, number = np.diag(matrix), matrix.sum(1)
    recall = hits / np.maximum(1, number)
    iou = hits / np.maximum(1, number + matrix.sum(0) - hits)
    return number, recall, iou, 100 * recall.mean(), 100 * (iou * number).sum() / number.sum()


def confusion(truth, predicted):
    matrix = np.zeros((len(NAMES), len(NAMES)))
    np.add.at(matrix, (truth, predicted), 1)
    return matrix


def main():
    queries = load_queries()
    total, limit = 0, 0
    for scene in sys.argv[1:] or run_demo.ALL_SCENES:
        truth_points, truth_labels = load_ground_truth(scene)
        points, objects, features = load_map(scene)
        used = np.setdiff1d(np.unique(truth_labels), EXCLUDED)
        similarity = features @ queries.T
        similarity[:, np.setdiff1d(np.arange(len(NAMES)), used)] = -1e10
        distance, index = cKDTree(truth_points).query(points)
        nearest = truth_labels[index]
        valid = np.isin(nearest, used)
        truth, objects = nearest[valid], objects[valid]
        matrix = confusion(truth, similarity.argmax(1)[objects])
        votes = np.zeros((len(features), len(NAMES)))
        np.add.at(votes, (objects, truth), 1)
        best = confusion(truth, votes.argmax(1)[objects])
        total, limit = total + matrix, limit + best
        number, recall, iou, macc, fmiou = scores(matrix, used)
        print('{}: {} points, mAcc {:.2f}, f-mIoU {:.2f}; upper limit f-mIoU {:.2f}; '
              'median distance to the ground truth {:.1f} cm'.format(
                  scene, len(truth), macc, fmiou, scores(best, used)[-1],
                  100 * np.median(distance)))
        for i in np.argsort(-number)[:np.count_nonzero(number)]:
            row = matrix[used[i]]
            top = [j for j in np.argsort(-row)[:3] if row[j]]
            print('  {:15s}{:7.0f} points ({:4.1f} %)  recall {:5.1f}  IoU {:5.1f}  taken as {}'.format(
                NAMES[used[i]], number[i], 100 * number[i] / number.sum(), 100 * recall[i],
                100 * iou[i], ', '.join('{} {:.0f} %'.format(NAMES[j], 100 * row[j] / number[i])
                                        for j in top)), flush=True)
    present = np.nonzero(total.sum(1))[0]
    print('together: mAcc {:.2f}, f-mIoU {:.2f}; upper limit f-mIoU {:.2f}'.format(
        *scores(total, present)[-2:], scores(limit, present)[-1]))


if __name__ == '__main__':
    main()
