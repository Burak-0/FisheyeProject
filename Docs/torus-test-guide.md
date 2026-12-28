# Test guide: 220° up/down rig

Branch: `torus-220`. The design, limits and calibration details are in [torus.md](torus.md).
Run everything on the laptop unless it says otherwise. Do the steps in order, because each one needs the one before it.

If a step fails, stop there and keep the terminal text.

## 1. Get the branch

```bash
cd ~/Documents/FisheyeProject
git status                 # commit or stash your own changes first
git fetch
git switch torus-220
```

## 2. Test without hardware (about 10 minutes)

```bash
sudo pacman -S --needed cmake opencv python-opencv python-numpy python-pillow python-pyqt6
cmake -S pi -B pi/build -DCMAKE_BUILD_TYPE=Release
cmake --build pi/build --parallel 2
python3 -m unittest discover -s tests -v
```

**Good result:** `OK` at the end. A skipped test is fine.

## 3. Measure the real lens angle (most important, do this before building the box)

The 160° cameras cannot be used for this. Pointing up and down, they do not see a common area. We need two lenses clearly above 180°, ideally 220°.

Update both Pis. The C++ code changed, so setup has to build it again.

```bash
source hardware/rig.env
./pi/copy.sh "$TOP_USER@$TOP_IP" "$BOTTOM_USER@$BOTTOM_IP"
ssh -t "$TOP_USER@$TOP_IP" 'cd ~/fisheye && bash setup.sh'
ssh -t "$BOTTOM_USER@$BOTTOM_IP" 'cd ~/fisheye && bash setup.sh'
```

Start both cameras. Use two terminals and run `source hardware/rig.env` in each.

```bash
ssh -t "$TOP_USER@$TOP_IP" "cd ~/fisheye && python3 rig.py top --bind $TOP_IP --collect --width 1296 --height 972"
```

```bash
ssh -t "$BOTTOM_USER@$BOTTOM_IP" "cd ~/fisheye && python3 rig.py bottom --bind $BOTTOM_IP --top $TOP_IP --collect --width 1296 --height 972"
```

Then, for each camera:

1. Put it on the table **looking straight up at the ceiling**, front of the lens **10 cm above the table**.
2. Lay a ruler or tape on the table. 0 is directly under the lens and it goes outwards, at least 60 cm.
3. Take a photo (third terminal, press Enter):

   ```bash
   python3 pi/client.py --host "$BOTTOM_IP" --collect hardware/fov
   ```

4. Turn the ruler 90° and take another one. The image is wider than tall, so the two directions can differ.

Find the **closest** ruler mark you can see at the edge of the picture:

| Closest visible mark | Lens angle |
| --- | --- |
| 27.5 cm | 220° |
| 37 cm | 210° |
| 57 cm | 200° |
| 114 cm | 190° |
| table not visible at all | 180° or less, not usable |

**Keep:** the 4 photos and the camera model. Continue only if both cameras are above about 200°.

## 4. Build the rig

- Pi A / `cam1` = **upper** lens, looking **up**. Pi B / `cam2` = **lower** lens, looking **down**.
- Both lenses on the same vertical line, about **12 cm** apart. Measure and write down the real distance.
- Nothing may stick out next to the lenses. A box edge 5 cm from the center line must be at least 1.8 cm behind the lens.
- Fix everything firmly. In simulation, a 0.5° tilt after calibration already caused 8 cm mean error.
- Stand it on something thin, so the lower camera can see around it.

Take photos of the finished rig for the report, poster and video.

## 5. Calibrate

Print [checkerboard-A4-25mm.pdf](checkerboard-A4-25mm.pdf) at 100%, tape it to something flat, and check with a ruler that 4 squares are 100 mm.

Keep the two camera terminals from step 3 running (`--collect --width 1296 --height 972`).

```bash
python3 pi/client.py --host "$BOTTOM_IP" --preview --collect hardware/pairs
```

First cover the **upper** lens with your hand: the picture named "Upper camera" must go dark. If the other one does, the cameras are swapped. The calibration cannot notice this, and left and right would be swapped in every result.

Space saves a pair, Q quits. Hold the board still for each photo.

1. **At least 12 pairs around the rig:** board at the same height as the rig, 50 to 60 cm away, one every 30°. Both cameras must see the whole board.
2. **At least 8 pairs above** the upper lens.
3. **At least 8 pairs below** the lower lens.

Replace `220` with the angle you measured:

```bash
docker compose up -d --build ros2
docker compose exec -w /home/dockeruser/project/experiments ros2 \
    python3 calibrate_torus.py ../hardware/pairs --square 0.025 --fov 220 --out ../hardware/calibration
```

**Good result:** stereo RMS below 0.5 px, and a baseline close to the distance you measured with the ruler.

Copy the file to both Pis. The new name keeps your old calibration safe.

```bash
scp hardware/calibration/calibration.yml "$TOP_USER@$TOP_IP:fisheye/torus.yml"
scp hardware/calibration/calibration.yml "$BOTTOM_USER@$BOTTOM_IP:fisheye/torus.yml"
```

**Do not move the lenses after this.** If the rig is hit, calibrate again.

## 6. Measure real distances

Stop the two camera programs with Ctrl+C and start them in depth mode:

```bash
ssh -t "$TOP_USER@$TOP_IP" "cd ~/fisheye && python3 rig.py top --bind $TOP_IP --calibration torus.yml --width 832 --min-area 150"
```

```bash
ssh -t "$BOTTOM_USER@$BOTTOM_IP" "cd ~/fisheye && python3 rig.py bottom --bind $BOTTOM_IP --top $TOP_IP --calibration torus.yml --width 832 --min-area 150"
```

Put objects **with a pattern** (magazine, newspaper, printed page) at rig height, all around it. Plain white surfaces do not work. Measure from the **center line of the rig** to the front of the object with a tape.

```bash
python3 pi/client.py --host "$BOTTOM_IP"
```

Each line is one object: `#1  (x, y)  WxH  distance`. Its direction is `180 - 360*(x + W/2)/832` degrees (0 = front, positive = left). Walls can also appear in the list.

Repeat each setup 3 times and fill this in:

| Direction | Tape (m) | Shot 1 | Shot 2 | Shot 3 |
| --- | --- | --- | --- | --- |
| front | 0.50 | | | |
| left | 0.75 | | | |
| back | 1.00 | | | |
| right | 1.50 | | | |
| front-left | 2.00 | | | |

An object exactly behind the rig is split between the two image edges and counted twice. Turn the rig a little if that happens.

## 7. ROS 2

Leave the two programs from step 6 running.

```bash
./ros.sh "$BOTTOM_IP"
```

In other terminals:

```bash
docker compose exec ros2 bash -ic 'python3 ~/project/tests/check_ros.py --torus'
./rviz.sh
```

**Good result:** the check passes and RViz2 shows points on all sides of the rig. Take a screenshot.

## What to collect

- [ ] The 4 lens angle photos and the camera model
- [ ] Photos of the finished rig, and the measured lens distance
- [ ] The full output of the calibration command, and `hardware/calibration/calibration.yml`
- [ ] The distance table from step 6
- [ ] The full output of one `client.py` run (it also shows the processing time)
- [ ] An RViz2 screenshot
- [ ] Phone video of the real rig working, landscape 1080p, 20 to 30 seconds: the rig, the objects around it, then the result on the laptop screen. No faces, passwords or IP addresses in the picture. The demo video has to show the working system.
