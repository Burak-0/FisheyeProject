# Fisheye RGBD

A 360° RGB-D sensor made from two fisheye cameras, two Raspberry Pi 1 boards and a ROS 2 Humble laptop.
One 220° lens looks up and the other looks down. Both see the same ring around the rig, and depth is computed in that ring. No depth sensor is needed.

![Side view: the areas seen by the upper and lower lens overlap in a ring around the rig](Docs/images/torus-view.jpg)

1. Each Pi unrolls its round image onto a cylinder around the common axis.
2. Pi B matches the two panoramas with block matching and gets the distance from `f*B/d`.
3. The laptop publishes the colour image, depth image, point cloud and object distances to ROS 2.

![Simulation: unrolled image on top, measured distances below](Docs/images/torus-panorama.jpg)

*Gazebo simulation. Top: unrolled image of the lower camera. Bottom: measured distances, red is near and blue is far.*

## Results so far

| Setup | Result |
| --- | --- |
| 360° design in Gazebo, ideal 220° lenses | 8 of 8 boards found at 0.5 to 2.25 m, 0.10 cm mean and 0.26 cm maximum error, depth in all 360° |
| 360° design with real 220° lenses | Not built and measured yet |
| First real rig, two 160° lenses facing forward | A book at 44.5 cm measured as 47.85 cm on average, 5 to 13 s per result |

Depth works on textured surfaces. A blank wall gives block matching nothing to compare. The boards are too slow for moving scenes.

## Where to start

| I want to | Go to |
| --- | --- |
| Try the 360° mode without hardware | [Torus stereo, try it without hardware](Docs/torus.md#try-it-without-hardware) |
| Build, calibrate and measure the real 220° rig | [Test guide](Docs/torus-test-guide.md) |
| Run the 360° scene in Gazebo | [Gazebo with a real fisheye sensor](Docs/torus.md#gazebo-with-a-real-fisheye-sensor) |
| Understand the 360° mode and its limits | [Torus stereo](Docs/torus.md) |
| Use the first rig, both cameras facing forward | The next section |

The code is shared. The calibration file selects the mode.

## First rig: both cameras facing forward

Start with replay. It uses the saved 120° Gazebo pair and the same native workers as the boards.

### Try it without the Pis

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
| `Docs/` | 360° design, test guide and printable checkerboards |

## Gazebo workflow of the first rig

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
