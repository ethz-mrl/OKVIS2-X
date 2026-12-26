#!/usr/bin/env python3
"""Run FindAnything on the Replica sequences and evaluate it like the paper.

For every scene the authors' okvis2x_app_language_synchronous runs with the
unchanged configuration config/replica (SLAM poses, submaps, 5 cm voxels).
Then eval/findanything/replica_eval_sem.py, also unchanged, computes the
semantic accuracy, which is compared with Table I of the paper
(row "FindAnything", SLAM poses): mAcc 48.80, f-mIoU 62.91.

Environment: DATA_DIR (/data), OUT_DIR (DATA_DIR/results), SCENES (all eight),
STAGES (run,eval), GT_DIR (DATA_DIR/gt, else DATA_DIR/gt_rebuilt), TOLERANCE
(5 points). PASS needs all eight scenes. The right images (make_stereo.py) and
the clouds in gt_rebuilt (make_groundtruth.py) are stand-ins for the paper's.
"""
import argparse
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ALL_SCENES = ['office0', 'office1', 'office2', 'office3', 'office4',
              'room0', 'room1', 'room2']
PAPER = {'mAcc': 48.80, 'f-mIoU': 62.91}
DATA = os.environ.get('DATA_DIR', '/data')
OUT = os.environ.get('OUT_DIR', os.path.join(DATA, 'results'))
TOLERANCE = float(os.environ.get('TOLERANCE', '5'))


def sequence_dir(scene):
    """Folder written by make_stereo.py: office0 -> office_0/mav0."""
    return os.path.join(DATA, 'replica', scene[:-1] + '_' + scene[-1], 'mav0')


def run_scene(scene):
    out = os.path.join(OUT, scene)
    os.makedirs(out, exist_ok=True)
    marker = os.path.join(out, 'complete')
    if os.path.exists(marker):
        print('[demo] {}: finished before, not run again'.format(scene), flush=True)
        return
    for name in os.listdir(out):
        if name.startswith(('objectMap', 'mesh_kf', 'activationMesh', 'okvis2-')):
            os.remove(os.path.join(out, name))
    command = ['xvfb-run', '-a', '-s', '-screen 0 1920x1080x24',
               os.path.join(ROOT, 'build', 'okvis2x_app_language_synchronous'),
               os.path.join(ROOT, 'config', 'replica', 'okvis2.yaml'),
               os.path.join(ROOT, 'config', 'replica', 'se2.yaml'),
               sequence_dir(scene), out]
    start = time.time()
    log_name = os.path.join(out, 'app.log')
    with open(log_name, 'w') as log:
        code = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT,
                              check=False).returncode
    seconds = time.time() - start
    maps = [n for n in os.listdir(out) if n.startswith('objectMap')]
    print('[demo] {}: exit code {}, {} submaps, {:.0f} s'.format(
        scene, code, len(maps), seconds), flush=True)
    if code != 0 or not maps:
        sys.exit('[demo] RESULT: FAIL (the app failed on {}, see {})'.format(
            scene, log_name))
    with open(marker, 'w') as f:
        json.dump({'seconds': seconds, 'submaps': len(maps)}, f)


def trajectory_error(scene):
    """RMSE of the positions after a rigid alignment (no scale), in metres."""
    est = np.genfromtxt(os.path.join(OUT, scene, 'okvis2-slam-final_trajectory.csv'),
                        delimiter=',', skip_header=1)
    truth = np.loadtxt(os.path.join(sequence_dir(scene), 'traj.txt')).reshape(-1, 4, 4)
    index = np.rint(est[:, 0] / 1e8).astype(int)   # 10 Hz time stamps in ns
    p, q = est[:, 1:4], truth[index, :3, 3]
    pc, qc = p - p.mean(0), q - q.mean(0)
    u, _, vt = np.linalg.svd(qc.T @ pc)
    r = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    return np.sqrt(((qc - pc @ r.T) ** 2).sum(1).mean()), len(index), index[0]


def ground_truth_dir():
    """The authors' archive when it is there, else the rebuilt clouds."""
    candidates = [os.environ.get('GT_DIR', ''),
                  os.path.join(DATA, 'gt', 'replica-semantic-saved-maps-gt'),
                  os.path.join(DATA, 'gt'), os.path.join(DATA, 'gt_rebuilt')]
    for path in candidates:
        if path and os.path.isdir(os.path.join(path, 'office0', 'Sequence_1')):
            return path
    sys.exit('no ground truth: run fetch_groundtruth.py or make_groundtruth.py')


def evaluate(scenes):
    """Run the authors' evaluation script and return its result list."""
    links = os.path.join(OUT, 'sequences')
    os.makedirs(links, exist_ok=True)
    for scene in scenes:
        link = os.path.join(links, scene)
        if not os.path.lexists(link):
            os.symlink(os.path.dirname(sequence_dir(scene)), link)
    gt = ground_truth_dir()
    note = ' (rebuilt stand-in, not the archive of the authors)'
    print('[demo] ground truth: ' + gt + (note if 'rebuilt' in gt else ''), flush=True)
    sys.path.insert(0, os.path.join(ROOT, 'eval', 'findanything'))
    import replica_eval_sem
    replica_eval_sem.list_of_sequences = scenes
    captured = {}
    original = replica_eval_sem.compute_metrics
    scene_names = iter(scenes + ['all'])

    def keep_metrics(matrix, names):
        metrics = original(matrix, names)
        captured[next(scene_names)] = {
            'mAcc': 100 * float(np.mean(metrics['recall'])),
            'f-mIoU': 100 * float(metrics['fmiou'])}
        return metrics

    replica_eval_sem.compute_metrics = keep_metrics
    text = io.StringIO()
    with contextlib.redirect_stdout(text):
        replica_eval_sem.main(argparse.Namespace(
            replica_seq_path=links, n_exclude=6, device='cuda:0',
            results_path=OUT, gt_path=gt,
            query_path=os.path.join('/opt/eval', 'text_queries'), debug=False))
    with open(os.path.join(OUT, 'evaluation.log'), 'w') as f:
        f.write(text.getvalue())
    missing = re.findall(r'^ERROR! No Embedding available for class: (\S+)',
                         text.getvalue(), re.M)
    if set(missing) - {'other'}:    # "other" has no query and is never evaluated
        sys.exit('[demo] RESULT: FAIL (a text query is missing)')
    return captured


def main():
    scenes = os.environ.get('SCENES', ' '.join(ALL_SCENES)).split()
    stages = os.environ.get('STAGES', 'run,eval').split(',')
    unknown = set(scenes) - set(ALL_SCENES)
    if unknown:
        sys.exit('unknown scenes: {}'.format(sorted(unknown)))
    if 'run' in stages:
        for scene in scenes:
            run_scene(scene)
    if 'eval' not in stages:
        return
    results = evaluate(scenes)
    print('[demo] scene     mAcc  f-mIoU  trajectory RMSE')
    for scene in scenes:
        rmse, states, first = trajectory_error(scene)
        print('[demo] {}  {:5.2f}  {:5.2f}   {:.4f} m ({} states, first frame {})'.format(
            scene, results[scene]['mAcc'], results[scene]['f-mIoU'], rmse, states, first))
    total = results['all']
    print('[demo] all      {mAcc:5.2f}  {f-mIoU:5.2f}'.format(**total))
    print('[demo] paper    {mAcc:5.2f}  {f-mIoU:5.2f}   (Table I, FindAnything, SLAM '
          'poses, 8 scenes)'.format(**PAPER))
    with open(os.path.join(OUT, 'results.json'), 'w') as f:
        json.dump(results, f, indent=1)
    passed = (scenes == ALL_SCENES
              and all(total[k] >= PAPER[k] - TOLERANCE for k in PAPER))
    print('[demo] RESULT: {} (needs all 8 scenes, mAcc >= {:.2f} and f-mIoU >= {:.2f})'
          .format('PASS' if passed else 'FAIL', PAPER['mAcc'] - TOLERANCE,
                  PAPER['f-mIoU'] - TOLERANCE))
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
