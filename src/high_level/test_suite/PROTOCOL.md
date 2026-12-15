# Real2Sim measurement campaign: physical protocol

Goal: before the holidays, collect every real-car measurement the sim needs
(Phase 0 "gap budget" in the Autotech plan), so that training (e2e, then SLAM)
can continue without the car.

Everything runs from `src/high_level` on the Pi:

```bash
cd ~/CoVAPSy/src/high_level
uv run python -m test_suite <command> --help      # every option is documented
```

Runs are saved under `~/CoVAPSy/Logs/real2sim/<date>_<command>_<label>/`. Each
command analyses its own run at the end and prints a summary. If it prints
something absurd, redo the test **while you still have the car**.

---

## 0. The day before (laptop, 15 min)

1. Rehearse the whole campaign against the simulated car. It speaks the same
   lidar TCP protocol and the same I2C bytes as the real car:
   ```bash
   cd src/high_level
   uv run python -m test_suite speed-step --dry-run --yes --speeds 1000 --repeats 1
   uv run python -m test_suite circle --dry-run --yes --angles=-18,12 --speeds 800 --duration 4
   uv run --with pytest pytest test_suite/tests -q          # 12 tests, ~30 s
   ```
2. Copy the code to the car: `git push` this branch and `git pull` on the Pi, or `rsync -a src/high_level/test_suite intech@<pi>:~/CoVAPSy/src/high_level/`.
3. Charge **both** batteries (LiPo and NiMH). Bring a spare if you have one.

## 1. Equipment

| Item | Used for |
|---|---|
| Tape measure (5 m+) and a 30 cm ruler | truth distances, wheelbase, circle diameters |
| Masking tape + chalk | start lines, circle marks |
| Phone with 240 fps slow-mo + small tripod | steering servo video (stand test) |
| A box / stand so the wheels hang free | i2c, stand steering |
| PS4 pad (charged) | drive logs |
| Samples of the race materials if you have them: green wall, red wall, grey linoleum, a 150 x 110 mm rear panel | lidar noise per material |
| Laptop on the same network | ssh + `rsync` the data out after each block |

## 2. Before every session on the car

```bash
pgrep -af launch_serveur              # the production server must NOT run:
sudo systemctl stop <the autostart service>   # or kill the PID shown above
uv run python -m test_suite sysinfo   # temperature, throttling (check under_voltage!)
```
The server owns the lidar socket (the Hokuyo accepts one client) and the I2C
bus. The test suite refuses nothing, but two clients give garbage.

**Safety, always:** the suite sends (0, 0) on exit and on Ctrl+C. The Arduino
also stops the motor if it hears nothing for 150 ms, so killing the process
stops the car. Moving tests have a front lidar guard (`--guard-mm` base +
`--guard-s` × speed) that ends the step with a brake pulse. **The lidar is
blind behind the car.** For reverse tests, keep the space behind clear yourself.

## 3. Measurements to write down by hand (10 min, once)

Put these in a `car_geometry.md` next to the runs. The sim needs them and no
script can measure them:

| Quantity | How |
|---|---|
| Wheelbase L (mm) | centre of front axle to centre of rear axle. Pass it later as `--wheelbase` (m) |
| Track width front/rear (mm) | tyre centre to tyre centre |
| Wheel diameter (mm) | check the firmware's 79 mm/turn: π × d ≈ 79? |
| Lidar position (mm) | x ahead of the rear axle, y offset, height above the floor |
| Lidar yaw misalignment | car square to a wall at 1 m: compare beams ±20° (`lidar-static`, see 4.B) |
| Camera position + tilt | for the semantic-scan projection later |
| Mass (g), with battery | kitchen scale |
| Max steering mechanically: does ±18° saturate the servo? | stand test 4.E, look at the wheels |
| Battery voltages at start/end of each block | printed by the analysis (`v_lipo_mean`) |

## 4. The tests, in priority order

If time runs out, stop after B. A–D already give everything the e2e training
needs: latency, noise, speed loop and steering.

### A. Compute and loop timing (Pi on the bench, 15 min, car not moving)

```bash
uv run python -m test_suite inference --with-lidar --loop-s 60 --label idle
uv run python -m test_suite inference --with-lidar --loop-s 60 --stress 2 --label loaded
```
- Runs **every model in `MODEL_PATH`** through the production `Driver.step`
  code. It records inference time (ONNX alone vs. with preprocessing), the
  real 25 ms loop period and jitter, overruns, and how old the lidar scan is
  when the net sees it. It also counts how often the same scan is fed twice or
  a scan is skipped, because the 25 ms loop and the 40 Hz lidar are not synchronised.
- `--stress 2` emulates the camera and backend load. If the camera stream can
  run during the test, run it instead.
- Optional: run it again after 10 min of `--stress 4` to see thermal throttling (`sys.temp_c`).

→ sim: action delay distribution, observation age distribution, duplicate/skip rate.

### B. Lidar noise, dropouts and timing (stationary, 30–45 min)

Car on the floor, motor off. Each run lasts 60 s. Tape-measure from the
**lidar centre** to the target and pass it with `--truth-mm`.

```bash
# B1: hall/track as it is (general statistics, timing, Ethernet gaps). Do 3 min.
uv run python -m test_suite lidar-static --duration 180 --label room
# B2: per material and range, target in front (beam 0 deg), perpendicular
uv run python -m test_suite lidar-static --target "green wall" --material green --truth-mm 500  --incidence-deg 0 --label green_0p5m
uv run python -m test_suite lidar-static --target "green wall" --material green --truth-mm 1500 --incidence-deg 0 --label green_1p5m
uv run python -m test_suite lidar-static --target "green wall" --material green --truth-mm 3000 --incidence-deg 0 --label green_3m
#     repeat for red wall, the 150x110 rear panel (opponent), a black/dark object
# B3: grazing incidence (walls seen at a shallow angle along the track: dropouts!)
uv run python -m test_suite lidar-static --target "green wall" --material green --truth-mm 1000 --incidence-deg 60 --label green_1m_60deg
uv run python -m test_suite lidar-static --target "green wall" --material green --truth-mm 1000 --incidence-deg 75 --label green_1m_75deg
# B4: floor. Tilt the car nose-down ~5 deg (book under the rear wheels) to see floor hits
uv run python -m test_suite lidar-static --target "floor, nose down 5deg" --material linoleum --label floor_pitch
```
Intensity is recorded (ME mode) by default: it explains dropouts on dark or
shiny surfaces.

→ sim: σ(r) = a + b·r, dropout probability vs range/incidence/intensity,
error-code rate, mixed pixels at edges, scan period, host delay jitter, Ethernet gaps.

### C. I2C link and speed sensor staleness (car on a stand, 5 min)

```bash
uv run python -m test_suite i2c --speed 0    --label still
uv run python -m test_suite i2c --speed 1000 --label spinning   # wheels in the air!
```
Sweeps the reader's sleep (0, 5, 10, 20, 50, **100 ms = production**) and the
writer's sleep. Records every transaction: duration, real rate, errors, the
actual update interval of the fork speed (firmware: 50 Hz, mean of 3 samples,
~41 mm/s quantum) and the **age of the speed value seen by a 25 ms control
loop**. That age is the gap you described: speed and steering are not
refreshed at the lidar's rate.

→ sim: speed observation = true speed delayed by (fork lag from D) + U(0, read period), quantised.

### D. Speed loop: steps, coast, brake (floor, 30 min)

Needs a long straight corridor or the track's straight, **facing a wall**
(the lidar's front beams on that wall are the ground-truth speed). The script
prints the free distance each step needs. Mark a start line with tape.

```bash
uv run python -m test_suite speed-step --speeds 500,1000,1500,2000,2500 --repeats 2 --stop coast --label coast
uv run python -m test_suite speed-step --speeds 1000,2000 --repeats 2 --stop brake --label brake
```
Between steps the script waits for Enter: carry the car back to the line.

→ sim: dead time, time constant, steady-state gain per speed (does the PID
reach the setpoint?), fork lag and scale vs lidar (checks the 79 mm/32-edge
calibration), coast deceleration, brake deceleration.

### E. Steering (stand + floor, 30 min)

```bash
# E1: stand, wheels free. Phone at 240 fps above the front wheels, LED1 in frame.
uv run python -m test_suite steer-step --stand --angles 18,9 --beep --label stand
# E2: floor, constant 0.8 m/s, >= 3 m free all around, walls within ~8 m
uv run python -m test_suite steer-step --speed 800 --angles 12 --label floor
```
- E1: the run writes `analysis/video_sync.csv` (LED flashes and command
  changes relative to the first clap). In the video, find the 3 flashes, then
  read the wheel angle frame by frame. This gives the servo rate limit,
  deadband, backlash and left/right asymmetry. The chirp at the end shows the bandwidth.
- E2: yaw-rate response to steering steps (lidar ICP): servo plus tyre lag on the real floor.

### F. Circles: steering gain, trim, sign, understeer (floor, 30–40 min)

Needs a free disc of about 2.5 m radius, with walls or objects visible within
8 m. The ICP needs structure; an empty gym centre is bad.

```bash
uv run python -m test_suite circle --speeds 600,1200 --label floor --wheelbase <your L in m>
```
Optional cross-check: chalk the car's path and measure the circle diameter
with the tape. Note it in `car_geometry.md`.

→ sim: commanded deg → effective wheel angle (gain and trim, left/right). The
firmware maps ±30° to the servo range and the Pi clips at ±18°, so the
effective angle is unknown until this test. Also the steering sign convention
vs Webots, and understeer from 600 vs 1200 mm/s.

### G. Reverse and brake (floor, 10 min)

```bash
uv run python -m test_suite reverse --repeats 3
```
Facing a wall at least 4 m away, **at least 3 m free behind**. Measures brake
deceleration, the ESC reverse-arming delay from forward and from standstill,
reverse speed, floor hits during pitch, and confirms the fork reads positive in reverse.

### H. Driving logs for training / replay / SLAM (as much as possible, ≥ 20 min)

```bash
# teleop: R2 throttle, L2 reverse, left stick steer, X=mark, triangle=lap, circle/R1=estop
uv run python -m test_suite drive --label track_cw --camera
uv run python -m test_suite drive --label track_ccw --camera
# AI driving (lidar-only model), R2 = deadman (AI only drives while R2 is held)
uv run python -m test_suite drive --model <model>.onnx --label ai_run1
```
Drive laps in **both directions**: slow, race speed, slaloms, a few near-wall
recoveries. Press triangle at each lap. These logs are the real data for
log-replay (Tier C), for SLAM development (scans + fork + commands, all
timestamped) and for checking the sim later.

### I. Camera (10 min, needs the camera stream running)

```bash
uv run python -m test_suite camera latency       # camera facing LED1 at ~20 cm
uv run python -m test_suite camera snap          # labelled frames: green/red walls, floor, lights
```

## 5. After every block: get the data out

```bash
# from the laptop
rsync -av intech@<pi>:~/CoVAPSy/Logs/real2sim/ ~/Documents/Autotech/real2sim_runs/
```
Do this **after each block**: SD cards die.

## 6. On the laptop (no car needed)

```bash
cd src/high_level
uv run python -m test_suite analyze ~/Documents/Autotech/real2sim_runs/*  --plots --wheelbase <L>
uv run python -m test_suite report ~/Documents/Autotech/real2sim_runs     # -> real2sim_params.json
uv run python -m test_suite export ~/Documents/Autotech/real2sim_runs/*_drive_* --odometry
```
- `real2sim_params.json` lists every number the sim needs.
- `analysis/aligned.npz` has one row per lidar scan: ranges, intensity,
  command and fork speed **as of that scan, with their ages**, the fork speed
  as production would have seen it at 100 ms polling, AI outputs and ICP odometry.

## 7. What the code reading already showed (check these on the car)

1. **I2C error sleep (1 s) > Arduino watchdog (150 ms)**: in `drivers/master_i2c.py`,
   one I2C error stops the car for a second. Check whether `write_errors` > 0 in test C.
2. **Speed is read every 100 ms** but used at 40 Hz: the speed observation is on average ~50 ms old, plus ~30–40 ms of firmware averaging.
3. **Fork speed is unsigned**: in reverse, the network sees a positive speed.
4. **Lidar error codes (1–20) reach the network as ~0 m** (only 65533 is mapped to "far").
5. **Steering range**: Webots bins go to ±0.4 rad (±22.9°), the Pi clips at ±18°, and
   the firmware maps ±30° to the servo travel. The extreme bins never reach the car,
   and the real wheel angle is unknown until test F.
6. Production `lidar.py` drops the sensor timestamp, so scan age cannot be measured
   in production without this suite.
