# Torus stereo: one lens up, one lens down

Two lenses wider than 180 degrees, back to back on one vertical axis. With 220 degree lenses the
views overlap in a ring around the rig: 360 degrees of azimuth and about 40 degrees of elevation
(20 above and 20 below the horizon). (220 + 220) - 360 = 80 counts both sides of the cross-section.

`cam1` / Pi A is the **upper lens looking up**. `cam2` / Pi B is the **lower lens looking down**.
The servers, trigger protocol and capture commands are unchanged. Network and Pi setup are in the
[earlier hardware guide](https://github.com/Burak-0/FisheyeProject/blob/ec457349b071b578956465b1f364108e8061bcb7/Docs/raspberry-pi.md), sections 1 to 4. `model: torus` in
`calibration.yml` switches the worker to this mode. Pinhole and fisheye calibrations work as before.

| Part | What changes in torus mode |
| --- | --- |
| Rectification | Both images are unrolled onto a cylinder around the baseline. Forward is the centre column |
| Depth | `f*B/d` as before, but it is the **horizontal distance from the rig axis**, not optical Z |
| `--width` | Panorama width. Height follows from the lens angle |
| ROS 2 | `/fisheye/points` (PointCloud2 in `fisheye_link`) replaces both CameraInfo topics |

Building the real rig? Follow the step-by-step [test guide](torus-test-guide.md).

## Mounting

- Put both lenses on the same vertical axis, about 12 cm apart. Small tilts are calibrated out.
- Nothing may stick out into the ring. A box edge 5 cm from the axis must be at least 1.8 cm behind the lens.
- An object must be at least 17 cm away to be seen by both lenses at B = 12 cm.
- On an OV5647 the short side of the sensor probably cuts the 220 degree image circle to about 208
  degrees (computed from a 0.76 mm focal length). The ring is then about 28 degrees tall in two directions.

## Calibration

`cv2.fisheye` cannot use corners at or beyond 90 degrees from the axis. Use `experiments/calibrate_torus.py`.

1. Start both servers in collect mode with `--collect --width 1296 --height 972` and save pairs with
   `pi/client.py --collect hardware/pairs` as before.
2. At least 12 pairs with the A4 board **level with the rig, 50-60 cm away**, one every 30 degrees around it.
   Both cameras must see the whole board.
3. At least 8 more pairs per lens with the board above the upper lens and below the lower one.
4. Run the fit inside the container, then copy the file to both Pis.

```bash
cd ~/project/experiments
python3 calibrate_torus.py ../hardware/pairs --square 0.025 --fov 220 --out ../hardware/calibration
```

Aim for a stereo RMS below 0.5 px. Above 1 px the file is not written (`--max-rms`). A lens that moved by 1
degree can stay near 0.5 px, so also compare the baseline with a ruler. In simulation an uncorrected 0.5 degree error in the direction of the
lower camera gave a mean error of 8 cm and a maximum of 28.8 cm, so redo the calibration after any knock to the rig.

## Run

```bash
python3 rig.py top    --bind $TOP_IP    --calibration calibration.yml --width 832 --min-area 150
python3 rig.py bottom --bind $BOTTOM_IP --top $TOP_IP --calibration calibration.yml --width 832 --min-area 150
```

Start the publisher with `./ros.sh "$BOTTOM_IP"` as before, then check it with
`python3 ~/project/tests/check_ros.py --torus` inside the container. In RViz2 add a PointCloud2 display for
`/fisheye/points` with fixed frame `fisheye_link`, or run `./rviz.sh`. `./rviz.sh --map` works too.

## Try it without hardware

Build `pi/build` first as in the README. The pictures are synthetic and take about a minute.

```bash
python3 tests/torus_scene.py hardware/torus_demo
python3 experiments/calibrate_torus.py hardware/torus_demo/pairs --square 0.025 --out hardware/torus_demo
python3 pi/rig.py top    --replay hardware/torus_demo/scene_cam1.png --calibration hardware/torus_demo/calibration.yml --width 832 --min-area 150 &
python3 pi/rig.py bottom --replay hardware/torus_demo/scene_cam2.png --calibration hardware/torus_demo/calibration.yml --width 832 --min-area 150 &
python3 pi/client.py
```

## Gazebo with a real fisheye sensor

`worlds/fisheye_torus.sdf` has two 220 degree fisheye cameras and eight boards at 0.5 to 2.25 m all around.
It needs **Gazebo Harmonic**. Fortress has no fisheye sensor. The sensor also ignores `cutoff_angle` and stops
at 90 degrees from the axis (seen in gz-sensors 8, 9 and 10), so change one line in the installed
`ogre2/.../GLSL/wide_lens_map_fp.glsl`:

```glsl
float param2 = cutOffAngle*(110.0/90.0)/c2+c3;
```

Then build `pi/build`, run `gz sim -r worlds/fisheye_torus.sdf` and in a second terminal
`python3 experiments/gazebo_torus.py`. It feeds the pictures to the Pi worker and prints the error of each board.
Add `--live` for a window that follows boards moved in Gazebo. The lens in Gazebo is ideal, a real one is worse.

## Known limits

- The search range sets the nearest measurable distance: `f*B/(disparities - 1)` with `f = width/(2*pi)`.
  With `--width 832`, the default 48 disparities and B = 12 cm this is 0.34 m. `--disparities 96` reaches the
  17 cm from the mounting section, but takes longer on the Pi. A nearer object
  is not measured and can leave wrong points in the depth image.
- An object straight behind the rig is split between the left and right image edges and counted twice.
- Walls inside `--max-depth` are reported as regions too.
