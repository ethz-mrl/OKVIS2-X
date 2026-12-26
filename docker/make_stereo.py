#!/usr/bin/env python3
"""Make the stereo Replica sequences in the layout of the authors' script.

The paper uses the pre-rendered iMAP sequences and renders "a synthetic color
image 6 cm to the right of the original one" with Habitat-Sim. The authors'
tools/replica-imap-stereo.py needs the textures of the Replica release
(31.6 GB in one split archive). This script is a STAND-IN for it that needs
only the iMAP/NICE-SLAM archive (see fetch_replica.py). The authors'
script renders the left image too; here it is the iMAP image, as in the text of
the paper:

* left image and depth: the original iMAP files, unchanged pixels;
* right image: Habitat-Sim renders the depth of the right camera from the real
  scene mesh, and the colours come from the original left image through that
  geometry. Where the left camera cannot see the surface, the vertex colours of
  the mesh are used, adjusted to the brightness of the left image.

The file layout, time stamps and calibration files are written by the class
Scene of the authors' script. It runs on the CPU (software OpenGL).

Usage: make_stereo.py DATA_DIR [SCENE ...]        (scenes: office_0 ... room_2)
Reads DATA_DIR/replica_src/Replica and writes DATA_DIR/replica/<scene>/mav0.
"""
import json
import os
import runpy
import sys
import tempfile
import time

import cv2
import habitat_sim as hs
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AUTHORS = runpy.run_path(os.path.join(ROOT, 'tools', 'replica-imap-stereo.py'),
                         run_name='replica_imap_stereo')
SCENES = AUTHORS['Scene'].SCENES
BASELINE = 0.06
T_CCH = np.diag([1.0, -1.0, -1.0, 1.0])   # Habitat camera in the iMAP camera frame


class RightCamera:
    """Depth and vertex colour of the scene mesh seen from any camera pose."""

    def __init__(self, mesh, intrinsics, work_dir):
        # Habitat takes a file called *mesh.ply for a textured (PTex) mesh.
        link = os.path.join(work_dir, 'coloured.ply')
        os.symlink(os.path.abspath(mesh), link)
        stage = os.path.join(work_dir, 'scene.stage_config.json')
        with open(stage, 'w') as f:
            json.dump({'render_asset': 'coloured.ply'}, f)
        sensors = []
        for name, kind in (('colour', hs.SensorType.COLOR), ('depth', hs.SensorType.DEPTH)):
            sensor = hs.CameraSensorSpec()
            sensor.uuid = name
            sensor.sensor_type = kind
            sensor.sensor_subtype = hs.SensorSubType.PINHOLE
            sensor.resolution = [intrinsics['h'], intrinsics['w']]
            sensor.near = 0.01
            sensor.far = 1000
            sensor.hfov = AUTHORS['f_to_hfov'](intrinsics['fx'], intrinsics['w'])
            sensor.position = [0.0, 0.0, 0.0]
            sensors.append(sensor)
        config = hs.SimulatorConfiguration()
        config.scene_id = stage
        config.gpu_device_id = -1
        agent = hs.AgentConfiguration(height=0, sensor_specifications=sensors)
        self.sim = hs.Simulator(hs.Configuration(config, [agent]))

    def render(self, pose):
        t, q = AUTHORS['split_pose'](pose @ T_CCH)
        self.sim.get_agent(0).set_state(hs.agent.AgentState(t, q))
        views = self.sim.get_sensor_observations()
        return views['colour'][..., 2::-1], views['depth'].astype(np.float32)

    def close(self):
        self.sim.close()


class Warper:
    """Transfers the colours of a source view to a target view."""

    def __init__(self, k):
        self.k = k
        u, v = np.meshgrid(np.arange(k['w'], dtype=np.float32),
                           np.arange(k['h'], dtype=np.float32))
        self.rays = np.stack([(u - k['cx']) / k['fx'], (v - k['cy']) / k['fy'],
                              np.ones_like(u)], axis=-1)

    def __call__(self, image, depth, t_source_target, target_depth, target_colour):
        k = self.k
        points = (self.rays * target_depth[..., None]) @ t_source_target[:3, :3].T.astype(
            np.float32) + t_source_target[:3, 3].astype(np.float32)
        z = np.maximum(points[..., 2], 1e-3)
        u = (k['fx'] * points[..., 0] / z + k['cx']).astype(np.float32)
        v = (k['fy'] * points[..., 1] / z + k['cy']).astype(np.float32)
        warped = cv2.remap(image, u, v, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
        seen = cv2.remap(depth, u, v, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
                         borderValue=0)
        visible = (target_depth > 0) & (np.abs(seen - z) < 0.02 + 0.02 * z)
        # The vertex colours are linear; fit a gain and offset after a gamma.
        fill = (target_colour / 255.0) ** (1 / 2.2) * 255.0
        if visible.sum() > 1000:
            for c in range(3):
                x, y = fill[..., c][visible][::50], warped[..., c][visible][::50]
                gain, offset = np.polyfit(x, y.astype(np.float64), 1)
                fill[..., c] = gain * fill[..., c] + offset
        fill = np.clip(fill, 0, 255).astype(np.uint8)
        return np.where(visible[..., None], warped, fill), visible


def make_scene(name, imap_dir, out_dir):
    scene = AUTHORS['Scene']('', imap_dir, out_dir, name, BASELINE)
    scene.write_cam_data_csv('depth0')
    scene.write_cam_sensor_yaml('depth0', '(left)')
    k = scene.intrinsics
    results = os.path.join(imap_dir, name.replace('_', ''), 'results')
    mav = os.path.join(out_dir, name, 'mav0')
    for camera in ('cam0', 'cam1'):
        os.makedirs(os.path.join(mav, camera, 'data'), exist_ok=True)
    warp = Warper(k)
    offset = np.eye(4)
    offset[0, 3] = BASELINE
    png = [cv2.IMWRITE_PNG_COMPRESSION, 1]
    visible_share, check = [], []
    previous = None
    with tempfile.TemporaryDirectory() as work_dir:
        camera = RightCamera(os.path.join(imap_dir, name.replace('_', '') + '_mesh.ply'),
                             k, work_dir)
        for i in range(scene.num_poses()):
            image = cv2.imread(os.path.join(results, 'frame{:06d}.jpg'.format(i)))
            depth = cv2.imread(os.path.join(results, 'depth{:06d}.png'.format(i)),
                               cv2.IMREAD_UNCHANGED)
            if image is None or depth is None:
                sys.exit('{}: input image {} is missing'.format(name, i))
            depth = depth.astype(np.float32) / k['scale']
            colour, right_depth = camera.render(scene.T_WC(i) @ offset)
            right, visible = warp(image, depth, offset, right_depth, colour)
            visible_share.append(visible.mean())
            file_name = '{:012d}.png'.format(AUTHORS['Scene']._stamp_ns(i))
            cv2.imwrite(os.path.join(mav, 'cam0', 'data', file_name), image, png)
            cv2.imwrite(os.path.join(mav, 'cam1', 'data', file_name), right, png)
            scene.copy_depth(i)
            if i % 100 == 5:
                # Same method with a known answer: predict this original image
                # from the original image five frames before.
                pose, old_image, old_depth = previous
                colour, own_depth = camera.render(scene.T_WC(i))
                predicted, visible = warp(old_image, old_depth,
                                          np.linalg.inv(pose) @ scene.T_WC(i),
                                          own_depth, colour)
                a = cv2.cvtColor(predicted, cv2.COLOR_BGR2GRAY).astype(float)
                b = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(float)
                error = np.abs(own_depth - depth)[depth > 0]
                check.append((np.abs(a - b)[visible].mean(),
                              np.corrcoef(a[visible], b[visible])[0, 1],
                              np.median(error)))
            if i % 100 == 0:
                previous = (scene.T_WC(i), image, depth)
        camera.close()
    mean = np.mean(check, axis=0)
    print('{}: {} frames; {:.1f} % of the right pixels come from the left image; check on '
          'original images 5 frames apart: mean difference {:.2f} grey levels, correlation '
          '{:.4f}; mesh depth against iMAP depth: median {:.4f} m'.format(
              name, len(visible_share), 100 * np.mean(visible_share), *mean), flush=True)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    data_dir = sys.argv[1]
    imap_dir = os.path.join(data_dir, 'replica_src', 'Replica')
    out_dir = os.path.join(data_dir, 'replica')
    for name in sys.argv[2:] or SCENES:
        if name not in SCENES:
            sys.exit('unknown scene: ' + name)
        done = os.path.join(out_dir, name, 'complete')
        if os.path.exists(done):
            print(name, 'was made before', flush=True)
            continue
        start = time.time()
        make_scene(name, imap_dir, out_dir)
        with open(done, 'w') as f:
            f.write('{:.0f} s\n'.format(time.time() - start))


if __name__ == '__main__':
    main()
