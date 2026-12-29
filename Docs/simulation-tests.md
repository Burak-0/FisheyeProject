# Simulation tests of the forward-facing pair

Done on 29 December 2026 without hardware. Depth comes from `pi/stereo.cpp`, the program that runs on the boards, but on a laptop. **None of these numbers was measured with the real cameras.** Label them as simulation in the report. Every SLAM row is a single run.

## Depth in SLAM

RTAB-Map gets the colour and depth images of 37 stops on a closed 3.2 m tour, 8 to 9 cm apart. The cameras are the ideal 120° pair of the depth test in Gazebo, with a 640×480 depth image and 48 disparities. ATE RMSE is the typical distance between the estimated and the true position.

![The three simulated rooms](images/slam-rooms.jpg)

*Left: texture everywhere. Middle: plain walls with textured sheets and four boxes. Right: plain walls and only the boxes.*

| Room | Picture noise | Valid depth | Stops found | ATE RMSE | Largest error |
| --- | --- | --- | --- | --- | --- |
| Texture everywhere | none | 66% | 37/37 | 0.49 cm | 0.94 cm |
| Texture everywhere | 8 | 50% | 37/37 | 0.55 cm | 0.99 cm |
| Texture everywhere | 15 | 25% | 37/37 | 1.36 cm | 2.46 cm |
| Sheets and boxes | none | 24% | 37/37 | 0.49 cm | 1.26 cm |
| Sheets and boxes | 8 | 19% | 37/37 | 0.87 cm | 2.15 cm |
| Sheets and boxes | 15 | 12% | 37/37 | 2.86 cm | 7.55 cm |
| Only boxes | none | 19% | 37/37 | 0.88 cm | 1.45 cm |
| Only boxes | 8 | 16% | 37/37 | 1.87 cm | 4.21 cm |
| Only boxes | 15 | 11% | 37/37 | 3.58 cm | 11.93 cm |

The real rig had valid depth in 19.1% of the pixels in the frame checked for the report. Noise is given in grey levels. The noisy pictures are also blurred, and one camera is darker.

Other settings in the first room, without noise:

| Change | ATE RMSE | Largest error |
| --- | --- | --- |
| 17 cm steps, 19 stops | 0.49 cm | 0.75 cm |
| 27 cm steps, 13 stops | 0.38 cm | 0.71 cm |
| 320×240 depth, 32 disparities | 1.43 cm | 2.91 cm |
| All depths 7% too large | 3.37 cm | 4.38 cm |

What this means for the recording with the real rig:

- Stop-and-go works. The low frame rate is not a problem as long as the rig stands still for each picture.
- Choose a place with posters, books and boxes in view at 0.5 to 2.5 m. Plain walls are fine if there is enough texture in front of them or on them.
- A depth scale error goes directly into the map, so calibrate first and check the distances with `pi/measure.py`.

Repeat a test in the ros2 container, after building `pi/build` there:

```bash
python3 experiments/slam_room.py --room posters --noise 8 --out hardware/slam/posters8
```

Then run `./slam.sh hardware/slam/posters8` on the laptop.

## Calibration of a distorted lens

The 20 Gazebo calibration pairs in `experiments/calib_B` were bent by a known lens distortion and given to `calibrate.py`, which does not know the values. The distortion is applied afterwards because Gazebo Fortress ignores its own `<distortion>` setting with the ogre2 renderer. True focal length 369.50 px, true distance between the cameras 100 mm.

![Straight Gazebo picture and the same picture with strong distortion](images/lens-distortion.jpg)

| Lens model | Distortion | k1 given | k1 found | Focal length | Camera distance | Stereo RMS | Largest lens error |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Standard | none | 0 | 0.0000 | 369.56 px | 100.05 mm | 0.039 px | 0.12 px |
| Standard | low | -0.020 | -0.0199 | 369.43 px | 100.05 mm | 0.051 px | 0.07 px |
| Standard | medium | -0.050 | -0.0498 | 369.31 px | 100.10 mm | 0.053 px | 0.20 px |
| Standard | high | -0.100 | -0.0999 | 369.42 px | 100.03 mm | 0.056 px | 0.07 px |
| Fisheye | none | 0 | -0.0013 | 369.50 px | 100.02 mm | 0.072 px | 0.04 px |
| Fisheye | low | -0.020 | -0.0204 | 369.68 px | 100.02 mm | 0.073 px | 0.23 px |
| Fisheye | medium | -0.050 | -0.0492 | 369.39 px | 100.02 mm | 0.074 px | 0.10 px |
| Fisheye | high | -0.100 | -0.1002 | 369.42 px | 100.00 mm | 0.078 px | 0.07 px |

The last column compares the complete lens curve up to 55° from the axis, because the coefficients can compensate each other.

The medium fisheye case also reproduced the collapsed focal length of 0.0013 px from the real rig. The lens calibration was fine. OpenCV takes the output scale from the image edges, no board had been near them, and the lens model was undefined there. `calibrate.py` now uses the focal length of the lens in that case. Repeat with `python3 experiments/distortion_test.py`.

## Wider depth image

Synthetic pictures of an ideal 160° (diagonal) fisheye lens, 11.7 cm apart, 640×480, 112 disparities. The front wall is 2 m away. Errors are medians.

| View, horizontal × vertical | Nearest distance | Valid pixels | Error in the centre | Error beyond 45° |
| --- | --- | --- | --- | --- |
| 97° × 80° (default) | 0.30 m | 74% | 0.7 cm | 0.8 cm |
| 110° × 94° | 0.24 m | 74% | 0.5 cm | 1.3 cm |
| 120° × 105° | 0.20 m | 71% | 0.7 cm | 0.8 cm |
| 130° × 116° | 0.16 m | 67% | 1.1 cm | 1.0 cm |
| 140° × 128° | 0.12 m | 53% | 1.0 cm | 0.9 cm |

The calibration is perfect here. On the real rig calibration errors weigh more in a wider view, about 1.7 times at 120°. Repeat with `python3 experiments/fov_error.py --wall 2`.

## Speed and accuracy of the depth settings

The saved Gazebo pair `experiments/disparity_B`, six boards at 0.5 to 3 m, median of each board centre.

| Setting | Mean error | Largest error | Regions found for 6 boards |
| --- | --- | --- | --- |
| 1280×960, 96 disparities, block 15 | 0.20 cm | 0.48 cm | 6 |
| 640×480, 48 or 112 disparities, block 9 | 0.30 cm | 0.50 cm | 6 |
| 320×240, 32 or 64 disparities, block 9 | 1.14 cm | 2.53 cm | 8 or 10 |

`--split` gives exactly the same depth as one board. Its speed and the speed of all settings still have to be measured on the Pi 1.
