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

**Connecting the hardware?** Follow [Pi setup, calibration and live testing](https://github.com/Burak-0/FisheyeProject/blob/ec457349b071b578956465b1f364108e8061bcb7/Docs/raspberry-pi.md). Physical cameras need their own calibration after mounting.

With the ROS publisher running, use `./rviz.sh` for the current point cloud or `./rviz.sh --map` for a [3D map from still images](https://github.com/Burak-0/FisheyeProject/blob/ec457349b071b578956465b1f364108e8061bcb7/Docs/raspberry-pi.md#build-a-3d-map-from-still-images). The mapper uses measured camera positions and saves a coloured PLY file on the laptop.

**One lens up, one down (220°, 360° view)?** Follow [Torus stereo](Docs/torus.md). The calibration file selects this mode.

After Pi setup, run `./preview.sh` on the laptop to align both cameras. Press Q before starting the collection servers. For a live view during calibration, use `pi/client.py` with `--preview --collect` as shown in the guide.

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
| `Docs/` | Project PDFs and hardware guide |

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
