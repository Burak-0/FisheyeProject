# Two Raspberry Pis, a TP-Link switch and EndeavourOS

Use the same laptop sharing setup that worked with one Pi. The [TP-Link TL-SF1005D](https://www.tp-link.com/nordic/business-networking/unmanaged-switch/tl-sf1005d/) is an unmanaged Ethernet switch. It connects all three devices. The laptop gives each Pi an address automatically using DHCP and shares its Wi-Fi internet connection.

```text
Internet via Wi-Fi
        |
EndeavourOS laptop
        | Ethernet
        |
  TP-Link TL-SF1005D
     |           |
  Pi A         Pi B
  upper        lower
  OV5647       OV5647
```

Run the commands on the **laptop** unless a step says otherwise. The SSH commands run the Pi parts for you. You can test the network and cameras before printing anything.

## 1. Prepare the Pis and connect the cables

1. Keep the working Pi's SD card. For a fresh card, use [Raspberry Pi Imager](https://www.raspberrypi.com/documentation/computers/getting-started.html) with Raspberry Pi OS Lite **32-bit** for Pi 1. Set a username, enable SSH and use different hostnames, e.g. `pi-top` and `pi-bottom`. Label the boards A and B.
2. With power disconnected, connect one OV5647 fisheye camera to each Pi's CSI camera connector. Seat each ribbon straight and close the latch. Give each Pi its own power supply.
3. Power the switch. Use three Ethernet cables, for example port 1 for the laptop, 2 for A and 3 for B. Any three ports work. Leave the remaining ports empty. Keep the laptop connected to Wi-Fi.
4. Leave both Pis on **Automatic (DHCP)** for Ethernet. If the first Pi already worked with sharing, try it unchanged. Set up sharing below before booting the Pis.

If you previously set a Pi to a fixed address following the old guide, use a keyboard and monitor on **that Pi** to switch back. Check `nmcli device status`, then run the following only if the active Ethernet profile is the old manual `pi-link`. Changing it can disconnect SSH.

```bash
sudo nmcli connection modify pi-link ipv4.method auto ipv4.addresses "" \
    ipv4.gateway "" ipv4.dns "" ipv4.never-default no
sudo nmcli connection up pi-link
```

## 2. Share the laptop connection

On EndeavourOS, check which wired profile you used last time.

```bash
nmcli device status
nmcli -f ipv4.method,ipv4.addresses connection show pi-link
```

- If `ipv4.method` says **shared**, use `nmcli connection up pi-link`. If another profile already provides sharing, activate that one instead. Skip creating a profile.
- If it says **manual** like the screenshot, the address `10.42.0.1/24` alone only sets the laptop's IP. Create a separate shared profile below to keep `pi-link` intact.

### Only if you need a shared profile

Open **Network Connections → + → Ethernet**. Select the wired device from `nmcli device status`. Name it `pi-share` and set **IPv4 Settings → Method → Shared to other computers**. Leave gateway and DNS blank. Save and select `pi-share` in the network menu. [NetworkManager](https://networkmanager.dev/docs/api/latest/nm-settings-nmcli.html) will normally choose a `10.42.x.1/24` address.

Alternatively, to keep exactly `10.42.0.1/24`, use these commands **instead of the GUI**. Replace `enp3s0` with your wired device. Only use that subnet if Wi-Fi and your VPN are on different networks.

```bash
nmcli connection add type ethernet ifname enp3s0 con-name pi-share \
    ipv4.method shared ipv4.addresses 10.42.0.1/24 connection.autoconnect no
nmcli connection up pi-share
```

Create it once. Next time just select it or run `nmcli connection up pi-share`. If sharing fails because `dnsmasq` is missing, install it with `sudo pacman -S --needed dnsmasq` and retry. NetworkManager starts its own copy.

## 3. Find and test both Pi addresses

Check the laptop's wired address. Boot **A first** and wait for its Ethernet light and DHCP lease. Run the last command again after booting B.

```bash
nmcli -f NAME,DEVICE connection show --active
ip -4 -br address
sudo sh -c 'cat /var/lib/NetworkManager/dnsmasq-*.leases'
```

Look for `pi-top` and `pi-bottom` or the names you gave them. Each lease line lists the expiry time, MAC address, **IP address** and hostname. Old leases can remain. Confirm each identity with SSH below. If the lease file is unavailable, run `hostname -I` locally on each Pi and use the address on the laptop's wired subnet.

On the laptop, save the actual addresses and SSH usernames in one local file.

```bash
cd ~/Documents/FisheyeProject
mkdir -p hardware
nano hardware/rig.env
```

Replace these examples with your values. Save with Ctrl+O, Enter, then Ctrl+X.

```bash
TOP_IP=10.42.0.21
BOTTOM_IP=10.42.0.36
TOP_USER=pi
BOTTOM_USER=pi
```

**Start each new laptop terminal with these two commands.** If a Pi's IP changes after a reboot, edit the file and source it again in each terminal.

```bash
cd ~/Documents/FisheyeProject
source hardware/rig.env
```

Test laptop → A, laptop → B, then B → A. The SSH commands also check that both Pis can look up an internet hostname for installation.

```bash
ping -c 3 "$TOP_IP"
ping -c 3 "$BOTTOM_IP"
ssh "$TOP_USER@$TOP_IP" 'hostname && getent hosts deb.debian.org'
ssh "$BOTTOM_USER@$BOTTOM_IP" 'hostname && getent hosts deb.debian.org'
ssh "$BOTTOM_USER@$BOTTOM_IP" "ping -c 3 $TOP_IP"
```

Expect replies on all three paths and the correct hostname for each camera. If local pings work but name lookups fail, check laptop Wi-Fi and the active shared profile. If a Pi has no address, check its port light, DHCP setting and the laptop profile before continuing.

## 4. Install the software and check the cameras

Keep Wi-Fi on for the first installation. Copy the code and run setup on each Pi. The build uses one job at a time and can take a while on a Pi 1.

```bash
./pi/copy.sh "$TOP_USER@$TOP_IP" "$BOTTOM_USER@$BOTTOM_IP"
ssh -t "$TOP_USER@$TOP_IP" 'cd ~/fisheye && bash setup.sh'
ssh -t "$BOTTOM_USER@$BOTTOM_IP" 'cd ~/fisheye && bash setup.sh'
```

To copy to just one Pi from the laptop project root, run `./pi/copy.sh top` for A or `./pi/copy.sh bottom` for B. These shortcuts read `hardware/rig.env` and copy the source files into `~/fisheye/` on the selected Pi. For first-time setup, run the corresponding SSH setup command above.

Look for `ov5647` in both [Picamera2](https://github.com/raspberrypi/picamera2#installation) camera lists and a completed build. If a list is empty, power down that Pi before checking the ribbon.

Check Pillow and start the project's Docker service on the laptop. If the import fails, install `python-pillow` with `sudo pacman -S --needed python-pillow`. Use `sudo docker` for Docker commands if your account needs it.

```bash
python3 -c 'from PIL import Image'
docker compose up -d --build ros2
```

Once installed, local capture works offline. Keep the shared Ethernet profile active. ROS 2 and calibration run on the laptop.

### Live view while mounting and focusing

After copying the Pi files and running setup, stop any running `rig.py` servers with Ctrl+C so the cameras are free. On the laptop run

```bash
cd ~/Documents/FisheyeProject
./preview.sh
```

The script reads `hardware/rig.env`. Enter SSH passwords in the **terminal** if prompted. If PyQt6 is missing, install it on the laptop with `sudo pacman -S --needed python-pyqt6`.

The left view shows A (upper) and the right shows B (lower). Cover one lens briefly to check the order. The views update independently so you can adjust either camera even if the other fails. Allow a little delay after moving the board. This mode saves nothing and needs no Docker or ROS. Press **Q** or **Esc** in the window to release the cameras before section 6.

## 5. Print one board and mount the cameras

**Print now, before taking the first practice pair.** Both cameras look at the **same sheet** at the same time.

| Print one PDF | Square side | Width of four squares | Calibration argument |
| --- | --- | --- | --- |
| [A4 landscape](checkerboard-A4-25mm.pdf) | 25 mm | 100 mm | `--square 0.025` |
| [A4 blue for streaky black prints](checkerboard-A4-blue-25mm.pdf) | 25 mm | 100 mm | `--square 0.025` |

If the black squares have pale stripes, try the blue PDF in **Colour** mode at high quality. Turn off greyscale and draft mode. The PDF specifies cyan and magenta with zero black, though the printer may remix the inks. Check the practice pair in section 6 before collecting the full set.

1. Print on matte white paper, landscape, **Actual size / 100%**. Turn off Fit to page. Keep the white border. There are 10×7 squares and 9×6 inner corners.
2. Measure four squares horizontally and vertically with a ruler. Reprint if the two measurements differ. For uniform scaling, divide the measured four-square length in mm by 4000 to get `--square` in metres.
3. Tape the sheet flat to a rigid board. Keep tape and fingers outside the pattern and white margin. Use even light without reflections.
4. Fix A directly above B, both upright and pointing straight ahead. Keep their lens fronts in the same plane. Around 10 cm between lens centres is a starting point. Measure and record your actual separation.

```text
Side view, cameras facing right

A lens   o  ───────────────→    | checkerboard
            midpoint height     | centre
B lens   o  ───────────────→    |
            ~30–40 cm
```

Start with the sheet upright in landscape orientation, facing the lenses, centred halfway between them in height. Try 30–40 cm in front. Adjust using both images below. The board should fill much of each view with all four edges and the white margin visible.

## 6. Take a practice pair

Open three laptop terminals. In **each** run the two startup commands from section 3. Leave terminals 1 and 2 running until collection is finished.

**Terminal 1** starts A. Wait for `top ready`.

```bash
ssh -t "$TOP_USER@$TOP_IP" "cd ~/fisheye && python3 rig.py top --bind $TOP_IP --collect"
```

**Updating an existing setup?** If you previously saw “Skipping pair”, close the preview with Q and stop B with Ctrl+C. Leave A running. From the laptop project root run `./pi/copy.sh bottom` once, then use the terminal 2 and 3 commands below. This Python update requires no C++ rebuild. Fresh installations can skip this step.

**Terminal 2** starts B. Wait for `bottom ready`. Both should show `replay=False`.

```bash
ssh -t "$BOTTOM_USER@$BOTTOM_IP" "cd ~/fisheye && python3 rig.py bottom --bind $BOTTOM_IP --top $TOP_IP --collect"
```

**Terminal 3** shows both views from B. Keep the rig and target still until both views update. With the preview window selected, press **Space** to save the displayed pair. Press **Q** to close the window. Leave both servers running.

```bash
python3 pi/client.py --host "$BOTTOM_IP" --preview --collect hardware/practice
```

For terminal-only capture omit `--preview`, press Enter per shot and type `q` then Enter to quit.

The preview shows **skew**, the estimated time between the two exposures. The terminal prints the pair number and skew when you save. A large time difference alone never blocks capture. If the board moved between photos, take another pair with the board still.

`cam1` is the upper camera and `cam2` is the lower one. Check that both images are upright and sharp. Adjust each lens's focus if needed, repeat and inspect the newest pair. Move the board back if cropped or closer if tiny. Keep the camera positions, focus and 640×480 capture mode fixed from now on.

Saving a pair does not check whether the checkerboard is visible. Run the same corner detector used by calibration to check the print in **both** views.

```bash
docker compose exec -T -w /home/dockeruser/project ros2 python3 -c '
from experiments.calibrate import load_pairs
print(len(load_pairs("hardware/practice", (9, 6))[1]), "usable pairs")'
```

With one good practice shot expect `1 usable pairs`. If a pair is skipped, check focus, glare, size and borders. Repeat until the latest pair passes.

## 7. Collect the calibration set

Leave the two servers running. In terminal 3 start a separate folder for the real set. Use a new empty folder for each new mounting or focus setting and use that same folder in section 8.

```bash
python3 pi/client.py --host "$BOTTOM_IP" --preview --collect hardware/pairs
```

**Move only the board.** For each pose, stop moving, wait for the new pose to appear in both views and press Space. Keep the full board in both views. Use the following 24 poses as a starting plan.

| Pairs | Where to place the board |
| --- | --- |
| 1–4 | Centre it at four different distances, from nearly filling both views to about half that size. |
| 5–8 | Move it left, right, up and down in the area both cameras see. |
| 9–12 | Move it towards each of the four corners, keeping the white margin visible. |
| 13–18 | Near the centre, bring the left or right edge towards the cameras. Try roughly 10°, 20° and 30° each way. |
| 19–24 | Bring the top or bottom edge towards the cameras. Vary the tilt and move off centre for a few shots. |

Press Q to close the preview. Keep the servers running until you have checked the results. If a capture fails, the preview retries automatically. Wait for a fresh pair before pressing Space.

## 8. Calibrate on the laptop

In terminal 3 use the measured square side. This command assumes a correctly printed sheet. The square size sets the scale of every distance.

```bash
docker compose exec -T -w /home/dockeruser/project ros2 \
    python3 experiments/calibrate.py hardware/pairs --model fisheye \
    --cols 9 --rows 6 --square 0.025 --out hardware/calibration
```

The depth image covers less than the lens. Add `--fov 120` for a horizontal view of 120°. In synthetic pictures of an ideal lens this cost no measurable accuracy at 1 and 2 m, but the resolution in the centre is lower, so matching and calibration errors weigh about 1.7 times as much. The nearest distance also gets smaller, so fewer `--disparities` are needed. The script prints both values. To compare, write each version to its own `--out` folder. The same pairs can be used again.

Check the output before copying anything.

- Aim for **20 or more usable pairs**. The script needs at least 8. If too many are skipped, repeat section 7 with the same folder to append more poses, but only if nothing on the rig moved. After a change use a new folder, otherwise old and new positions are mixed.
- Expect a vertical physical baseline. Compare `baseline |T| (m)` with your measured spacing, e.g. 10 cm is 0.10 m. If the scale is off, check the print measurement and `--square`.
- The script refuses to write a file if the stereo RMS is above 1 px or the rectified focal length collapsed. An older `calibration.yml` stays in the folder then, so do not copy it.
- Record both camera RMS errors, stereo RMS and the mean and maximum cross-axis errors in pixels for the report. Open the image below only after calibration succeeds.

```bash
xdg-open hardware/calibration/rectified_check.png
```

Matching corners should line up along the green guides. For horizontal lines compare the row, for vertical lines compare the column. The corners can shift along a line. If alignment is poor, check for blurred or mismatched pairs, improve pose coverage and recalibrate.

Stop both servers with Ctrl+C in terminals 1 and 2. In terminal 3 copy the **same verified calibration** to both Pis. Each builds its maps at startup. The Gazebo calibration is only for replay.

Files made before 29 December 2026 turn the picture on its side: 74° horizontal and 90° vertical. If the cameras have not moved since `pairs_3`, run the command above again on those pairs. The picture is then upright and its long side covers the horizontal view. Check that the rectified image clearly shows both boards before copying.

```bash
CALIB=hardware/calibration/calibration.yml
scp "$CALIB" "$TOP_USER@$TOP_IP:fisheye/calibration.yml"
scp "$CALIB" "$BOTTOM_USER@$BOTTOM_IP:fisheye/calibration.yml"
```

Restart both servers after copying. Remove the board. Repeat calibration if the cameras move relative to each other, the focus changes or you change capture mode.

## 9. Test depth and ROS 2

Start the servers again using the calibration file. Wait for each ready message.

**Terminal 1**

```bash
ssh -t "$TOP_USER@$TOP_IP" "cd ~/fisheye && python3 rig.py top --bind $TOP_IP --calibration calibration.yml"
```

**Terminal 2**

```bash
ssh -t "$BOTTOM_USER@$BOTTOM_IP" "cd ~/fisheye && python3 rig.py bottom --bind $BOTTOM_IP --top $TOP_IP --calibration calibration.yml"
```

**Terminal 3** checks one frame. Put a stationary object with visible detail, e.g. a cereal box, near the centre about 1 m straight ahead of the lenses. Measure to its front face.

```bash
python3 pi/client.py --host "$BOTTOM_IP"
```

Check `replay=False`, exposure skew, clock probe round-trip times (RTT), processing time and detected regions. The calibration ID should match the first 12 characters of `sha256sum "$CALIB"` from section 8. Check this after copying the file and restarting both servers.

If there are no numbered regions, check `Valid depth`. The centre median uses only finite positive pixels in the middle 40×40 area. Place a large detailed surface across that area at a measured 1 m and check how many pixels matched. A small sample or background pixels can make the median misleading. The default matcher with the checked calibration needs roughly 0.8 m or more at 640×480. Record missing or split regions when testing plain surfaces too.

For a measured 50 cm test, use `--disparities 112` on B at 640×480 as described in section 11. Keep the target still. In terminal 3 run

```bash
python3 pi/client.py --host "$BOTTOM_IP" --inspect 0.50 && xdg-open hardware/inspection.png
```

This replaces the previous inspection PNG. The left panel shows the lower rectified image. Yellow marks the centre sample and white boxes mark detected regions. On the right, green means within 10% of the distance you supplied, orange is closer, blue is farther and black is unmatched. The distance argument only sets the display colours. Check which part of the scene the yellow square covers before comparing its median with your ruler.

Start the publisher in terminal 3. Use one client at a time. Stop the publisher with Ctrl+C before requesting another manual frame.

```bash
./ros.sh "$BOTTOM_IP" -p period_ms:=10000
```

In **terminal 4**, from the laptop project root, open the ROS container.

```bash
docker compose exec ros2 bash
```

Inside the container run the checks below. Look for valid depth and a live topic rate. Stop the rate check with Ctrl+C.

```bash
python3 ~/project/tests/check_ros.py
ros2 topic echo /fisheye/objects --once
ros2 topic hz /fisheye/depth/image_rect
```

After `check_ros.py` passes, keep both Pi servers and the publisher running. In a new **laptop terminal outside Docker**, run this from the project root.

```bash
./rviz.sh
```

If the old RViz2 window is open, close it first. The first build may take a few minutes. RViz2 opens in a separate container on ROS domain 0 with `fisheye_link` as the fixed frame. Look for **Colour**, **Depth** and **Coloured cloud**.

Move the book once, then hold it still for 20 seconds. All three views should update about every 10 seconds. Drag with the left mouse button in the centre to rotate the cloud and scroll to zoom. Depth uses a fixed 0–2 m greyscale. Expect gaps where the cameras could not match pixels. Each new cloud replaces the previous one.

With RViz2 open, run this **inside the publisher container** in terminal 4 to check the 3D coordinates and colours against the same RGBD frame.

```bash
python3 ~/project/tests/check_ros.py --cloud
```

Look for a nonzero count and `projection, depth and colour OK`. This checks the conversion. Use a ruler to check physical accuracy separately. Closing RViz2 also stops the cloud node and leaves the publisher running.

For later runs with the same rig, activate sharing, confirm the addresses, source `hardware/rig.env` and start at section 9.

### Start the servers at boot

Instead of terminals 1 and 2 the boards can start their servers themselves. Use the same options as before.

```bash
ssh -t "$TOP_USER@$TOP_IP" "cd ~/fisheye && bash service.sh top --bind $TOP_IP --calibration calibration.yml"
ssh -t "$BOTTOM_USER@$BOTTOM_IP" "cd ~/fisheye && bash service.sh bottom --bind $BOTTOM_IP --top $TOP_IP --calibration calibration.yml --disparities 112"
```

Read the messages with `journalctl -u fisheye -f` on a Pi. Run `bash service.sh off` on both before a preview, a calibration or a manual start, because only one program can use the camera. Run the command again after an address, option or calibration change.

### Measurements for the report

The [README](../README.md#measure-depth-accuracy-and-speed) explains `pi/measure.py` for frame rate and accuracy, and `pi/record.py` with `./slam.sh` for SLAM.

### Build a 3D map from still images

Keep the two Pi servers and `./ros.sh` running. Close the old RViz2 window first so only one node produces `/fisheye/points`. In a laptop terminal outside Docker run

```bash
./rviz.sh --map
```

Use a stationary scene with visible detail at about 0.8–2 m. Mark the rig's starting position and a straight line pointing towards the scene. Keep the camera mount rigid. Slide the whole rig along the line without lifting, tilting or turning it. Both lenses must move together.

1. Wait for Colour and Depth to appear. The map is empty until you save the first view. In the terminal press **Enter** at the start mark. Hold still until `Saved view 1`.
2. Slide the rig 5 cm forward. Type `0 5` and press Enter. Wait for `Saved view 2`.
3. Move another 5 cm forward and enter `0 10`. Check the combined map in RViz2 before typing `q` to quit.

Positions are in centimetres **from the start**, right first and forward second. For example, `-5 0` means 5 cm left of the start. Measure the movement from the same point on the rig each time. Camera motion is entered by hand. There is no automatic tracking. The mapper waits up to 45 seconds for an exposure taken after each entry. Retry the same position if it times out.

The map updates only on accepted captures. The side images continue updating normally. A good first check is to take two shots at the start by pressing Enter twice, waiting for `Saved` each time. Expect a positive count of shared voxels. After moving, check that overlapping edges still line up. If objects appear doubled, check the direction, units and alignment. Starting the command again creates a fresh session.

The laptop converts each point from the rectified optical frame to `fisheye_link` using TF, then applies the measured position. It keeps depths of 0.35–3 m with at least three of eight neighbours within 5% of that depth. Each 2 cm cube stores the mean position and colour, giving each contributing view equal weight. These filters affect only the map. Empty areas have no measured surface and cannot be assumed clear.

After each accepted view the latest map is saved as `hardware/maps/<session>/map.ply` in metres. Open it in a PLY viewer such as MeshLab. The same folder contains `views.csv` with positions, exposure times, retained points and cumulative voxel counts. The files remain after quitting.

## 10. ROS 2 outputs

**Where distances are calculated.** Pi A sends a rectified greyscale image to Pi B. Pi B runs StereoBM, converts disparity to depth in metres and calculates each region's median depth in [pi/stereo.cpp](../pi/stereo.cpp). The [laptop publisher](../dev_ws/src/fisheye_relay/fisheye_relay/rgbd.py) forwards these values to ROS 2. The centre 40×40 median printed by `pi/client.py` is a separate laptop diagnostic.

The five publisher topics and the optional cloud share the lower exposure time and the frame `fisheye_bottom_rect_optical_frame`. Data is aligned to the lower rectified image. [CameraInfo](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/CameraInfo.msg) uses the scaled rectified intrinsics with zero distortion.

| Topic | Type and meaning |
| --- | --- |
| `/fisheye/color/image_rect` | `sensor_msgs/Image`, RGB8 |
| `/fisheye/depth/image_rect` | `sensor_msgs/Image`, 32FC1 metres along optical Z, NaN for unmatched pixels |
| `/fisheye/color/camera_info` | `sensor_msgs/CameraInfo` |
| `/fisheye/depth/camera_info` | Same geometry for registered depth |
| `/fisheye/objects` | `fisheye_msgs/ObjectArray`, frame number, skew, processing time, replay flag and regions |
| `/fisheye/points` | `sensor_msgs/PointCloud2`, coloured 3D points while `./rviz.sh` runs |
| `/fisheye/map` | `sensor_msgs/PointCloud2`, combined surface map in `fisheye_map` while `./rviz.sh --map` runs |

The map uses the latest accepted exposure timestamp. Its origin is the initial lower lens position. X points forward, Y left and Z up. The mapper broadcasts `fisheye_map` to `fisheye_link` at each accepted exposure.

On the laptop, [depth_image_proc](https://github.com/ros-perception/image_pipeline/blob/humble/depth_image_proc/src/point_cloud_xyzrgb.cpp) uses the colour image and camera parameters to project Pi B's depth values into 3D. It matches the three ROS messages by their common timestamp. This leaves the Pi capture timing unchanged.

Region IDs restart at 1 in each frame. Each region has a pixel rectangle and median depth. Detection uses depth only. The stereo matcher still needs matching image features. These regions do not identify object classes or track motion.

Static TF starts at `fisheye_link`, located at the lower lens with X forward, Y left and Z up. It includes the optical axis convention and calibrated rectification rotation. Add the measured robot-to-mount transform separately when the mount is known.

## 11. Tuning and troubleshooting

### Connections and updates

Keep the switch on a trusted network. SSH uses TCP 22. B connects to A on TCP 5601 and the laptop connects to B on TCP 5602. The capture servers send frames without authentication or encryption. Keep the laptop clock accurate for ROS timestamps.

To update code, stop the servers, repeat the copy command in section 4 and rebuild changed C++ sources on each Pi with `cd ~/fisheye && cmake --build build --parallel 1`. Restart both servers.

### Ethernet timing

Before each capture the laptop probes B and B probes A over the same TCP connections used for images. Each link uses three [four-timestamp exchanges](https://www.rfc-editor.org/rfc/rfc5905.html#section-8) and keeps the estimate with the shortest delay. This translates a single target time into each board's local boot clock without setting either system clock. It also works during calibration.

By default the laptop schedules capture 300 ms ahead. Each Pi chooses the first [sensor exposure](https://docs.libcamera.org/master/internal-api/namespacelibcamera_1_1controls.html) at or after its local target. B estimates the absolute time difference between exposures using its own clock. Calibration, depth processing and ROS 2 accept pairs regardless of this difference. Keep the cameras and subject still during capture. Motion between exposures can cause incorrect depth even if both images look sharp.

For your report, use the skew in milliseconds printed by the client or divide `/fisheye/objects` field `skew_ns` by 1,000,000. ROS timestamps use the lower exposure translated to laptop wall time. Replay uses synthetic timestamps. Use physical cameras for timing measurements.

A stopped stereo program is reported with the name of the board and restarted. An answer may take up to 60 s. Camera timeouts, stale frames and late triggers still produce errors. If a trigger arrives late, check the Ethernet connection and try `--lead-ms 500` on the client or `./ros.sh "$BOTTOM_IP" -p lead_ms:=500 -p period_ms:=2000` for ROS.

### Processing

- The default matcher searches 0–47 px at 640×480 with a 9×9 block. Near objects need enough search range. Estimate it with the absolute translation term in the scaled projection matrix divided by the nearest required depth, rounded up to a multiple of 16.
- For a 40 cm target with the checked calibration, the expected shift is about 93 px (37.31 / 0.40). Keep A running at 640×480 and restart B with `--disparities 112 --min-area 250` appended to the section 9 command. This searches 0–111 px and may take longer. A smaller minimum area alone cannot extend the distance range.
- If processing is slow, restart **both** workers with `--width 320 --disparities 32 --min-area 125`. The input stays at calibration resolution and the maps produce 320×240 directly for 4:3 input. Accuracy and coverage can change. No Pi frame rate is assumed.
- Region filtering starts at 500 pixels and ignores depths beyond 3.5 m. These defaults were chosen on the Gazebo replay. Change `--min-area` or `--max-depth` on B for your physical scene. The published depth map keeps all valid positive matches.
- Add `--split` on **both** boards to share the matching. A matches one half of the image while B matches the other. The depth is identical. The gain on a Pi 1 has not been measured yet, so compare both with `pi/measure.py`.
- `compute_ms` starts when B has the upper image and ends when the result is ready. B rectifies its own image earlier, while it waits for A. This time is `rectify` in the list of stages. `match` includes waiting for the half of A when `--split` is used. Values from before 29 December 2026 include the rectification of B.
- `compute_ms` excludes camera wait, upper processing, Ethernet and ROS publication. Use client round-trip time and ROS topic rate for end-to-end testing.
