# Motion Viewer

English, browser-based replay of recorded joint angles and root-link poses. Supports orbit/zoom/pan, playback speed, frame stepping, timeline seeking, camera following and terminal/reset events. No policy inference, training or physics runs in the browser.

## Play the included example

From the Control repository root:

```bash
python3 MotionViewer/examples/ben-20261121/serve.py --port 8768
```

Open http://127.0.0.1:8768. Viewing requires Python 3 and a WebGL browser; no npm install or Isaac runtime is required. All browser dependencies are bundled.

The example is Ben's November 21, 2026 export from model_111998.pt: 20 seconds, 1000 control steps, 1002 frames, 21 recorded joints and one timeout/reset boundary. It is recorded evidence, not a stability certification. Source paths in its manifest describe the original machine.

## Build another replay

Use Python with NumPy and Pixar USD (`pxr`) available, such as an existing Isaac environment:

```bash
python Locomotion/scripts/skrl/export_motion.py \
  --motion /absolute/path/to/motion \
  --usd /absolute/path/to/matching/robot.usda \
  --output /absolute/path/to/new-replay
python /absolute/path/to/new-replay/serve.py --port 8768
```

The input directory must contain completed `manifest.json`, `frames.jsonl`, and `result.json` in ava-motion-v1 format. See the example's source-motion directory. The builder checks units, quaternion convention, joint/body names, asset fingerprint, episode boundaries and zero-pose forward kinematics. It preserves terminal and reset frames without interpolation across episodes.

**Backend boundary:** despite its requested location under scripts/skrl, export_motion.py converts already recorded motion into a viewer bundle. It does not run SKRL checkpoints. The existing Ben capture workflow used RSL-RL; direct SKRL inference/capture needs a separate adapter and has not been validated on this branch. Existing train.py and play.py are unchanged.

## Layout

- src/: builder, strict trajectory validator, local server and English web source
- assets/: asset requirements
- examples/: self-contained recorded example

The server binds only to localhost. Close it with Ctrl+C. Do not open index.html directly via file:// because the viewer fetches local binary assets.
