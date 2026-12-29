# Fisheye RGBD

Two vertically stacked cameras, one Raspberry Pi 1 per camera and a ROS 2 Humble laptop.
Start with replay. It uses the saved 120° Gazebo pair and the same native workers as the boards.

## Try it without the Pis

Run each block in its own laptop terminal, from the project root. The host needs CMake, a C++17 compiler, OpenCV development files, Python 3, Pillow and NumPy. The ROS side uses Docker Compose.

1. Start the two local camera servers and wait for both to print `ready`.

   ```bash
   ./pi/replay.sh
   ```

2. Check one frame, then start the ROS publisher. The first Docker build can take a while.

   ```bash
   python3 pi/client.py
   ./ros.sh
   ```

3. Check the live topics and transforms after the publisher starts.

   ```bash
   docker compose exec ros2 bash -ic 'python3 ~/project/tests/check_ros.py --replay'
   ```

Expect six regions at approximately 0.5, 0.75, 1, 1.5, 2 and 3 m. Replay assigns synthetic timestamps and zero skew. It cannot measure camera synchronization. Stop the servers and publisher with Ctrl+C before using real cameras. Use `sudo docker` for direct Docker commands if your account requires it.

**Connecting the hardware?** Follow [Pi setup, calibration and live testing](Docs/raspberry-pi.md). Physical cameras need their own calibration after mounting.

With the ROS publisher running, use `./rviz.sh` for the current point cloud or `./rviz.sh --map` for a [3D map from still images](Docs/raspberry-pi.md#build-a-3d-map-from-still-images). The mapper uses measured camera positions and saves a coloured PLY file on the laptop.

After Pi setup, run `./preview.sh` on the laptop to align both cameras. Press Q before starting the collection servers. For a live view during calibration, use `pi/client.py` with `--preview --collect` as shown in the guide.

## Measure depth accuracy and speed

Start both depth servers on the Pis. Put a flat textured target in the image centre, parallel to the cameras. Measure its distance from the lower lens along the viewing direction with a tape.

```bash
python3 pi/measure.py --host PI_B --distance 1.00 --shots 5 --label 640-112
```

Start both servers with `--disparities 112`. With the real calibration (f 318 px, baseline 11.7 cm) the default 48 cannot measure anything closer than 0.79 m, 112 reaches 0.34 m. Repeat at 0.5, 0.75, 1, 1.5, 2 and 3 m. Use another `--label` when you change `--width` or `--disparities` on the Pis. Every shot is added to `hardware/measurements/depth.csv`. `--summary` prints the tables again without a capture:

- **Accuracy** per distance: mean, bias, mean absolute error (MAE) and standard deviation of the centre median, and the share of valid centre pixels.
- **Speed** per label: frames per second with one request after another, including the 0.3 s trigger lead, and the processing time of the lower Pi. Failed requests count as lost time. Results from `replay.sh` are marked, they show the speed of the laptop.

The speed table also shows where the time goes: waiting for the upper board, matching and object detection. Matching takes most of it. To measure the faster setting, restart **both** servers with `--width 320 --disparities 64 --min-area 125` and use `--label 320-64`. It reaches about the same nearest distance as 640 with 112 disparities, but is less accurate. In the saved Gazebo pair the mean error of the six boards grows from 0.30 to 1.14 cm, and is up to 2.5 cm at 3 m. Boards also break into several regions (10 instead of 6), so use 640 for object detection. `check_ros.py --replay` expects 640 and fails at 320.

`--split` on both boards shares the matching between them. The result is identical, the gain on a Pi 1 is not measured yet.

After changing the files in `pi/`, copy them to both boards and run `setup.sh` there again. `experiments/calibrate.py` prints the depth field of view and the nearest distance. It refuses to write a calibration with a stereo RMS above 1 px or a collapsed projection. `--fov 120` widens the depth image.

## Test the depth with SLAM

RTAB-Map finds the camera path from the colour and depth images. The boards need several seconds per frame, so record still pictures: stop, capture, move on. Mark 20 to 30 positions on the floor, 10 to 15 cm apart, ending at the start. Choose a corner with many textured objects, start both depth servers and run

```bash
python3 pi/record.py --host PI_B --out hardware/slam/run1
```

Type the tape position of each stop in cm as `RIGHT FORWARD`, measured from the start. Keep the height the same. Then run SLAM on the recording. It can be repeated without the cameras:

```bash
./slam.sh hardware/slam/run1
```

- **ATE RMSE, mean, max:** distance between the estimated and the tape positions, after fitting the start position and direction. The tape itself is only good to about a centimetre.
- **Start to end:** drift between the first and the last stop.
- **Scale:** estimated path length divided by the tape length. A value away from 1 points to a depth scale or calibration error.
- **Stops:** how many positions were found. Lost stops are not part of the errors, so always report this number too.

Results without hardware, including rooms with plain walls, are in [simulation tests](Docs/simulation-tests.md).

`trajectory.csv` in the recording folder has every position. Save the coloured map with

```bash
docker compose exec ros2 bash -ic 'cd ~/project/hardware/slam/run1 && rtabmap-export --cloud --output map rtabmap.db'
```

## Directory map

| Path | Contents |
| --- | --- |
| `pi/` | Board setup, native stereo worker, camera servers, laptop capture client and replay |
| `dev_ws/src/fisheye_relay/` | Laptop RGBD publisher, shared TCP protocol and existing Gazebo relay |
| `dev_ws/src/fisheye_msgs/` | Object message definitions |
| `experiments/` | Python calibration and simulation tools, original image pairs, maps and measurements |
| `worlds/` | Gazebo worlds and textures at the existing Docker paths |
| `docker/` | ROS image and local runtime files |
| `hardware/` | Created when collecting physical camera data, excluded from Git |
| `tests/` | Offline tests and a live ROS topic check |
| `Docs/` | Pi guide, simulation tests and printable checkerboards |
| `archive/` | Superseded ZMQ receiver prototype, backup and initial checklist |

## Existing Gazebo workflow

Run `bash dev.sh 2` on the host. In the first container terminal run
`ign gazebo -r ~/project/worlds/fisheye_depth_120.sdf`. For the plain boards, use
`fisheye_depth_120_plain.sdf`. The original `start.sh` launches the calibration world.

The existing Python commands now run **from ~/project/experiments**. Example using the saved images in a fresh output directory without replacing the original results:

```bash
cd ~/project/experiments
mkdir -p trial/disparity
cp disparity_B/cam{1,2}.png trial/disparity/
python3 disparity.py --offline --out trial/disparity
python3 depth.py --folder trial/disparity --out trial/depth
python3 detect.py --folder trial/depth --out trial/objects
```

For a new live pair omit `--offline` and the copy step. Add `--no-images` to each command for arrays and CSV only. Use a new trial folder for each run. Calibration A is 160°, B is 120°. Both simulation models have lens distortion disabled.

## Offline tests

```bash
cmake -S pi -B pi/build -DCMAKE_BUILD_TYPE=Release
cmake --build pi/build --parallel 2
python3 -m unittest discover -s tests -v
```

The tests exercise the native processes and the protocol through pipes. They include synthetic fisheye geometry and the saved pair. The message conversion test uses stand-ins when ROS is absent. The separate live check above exercises discovery, serialization, timestamps and TF.
