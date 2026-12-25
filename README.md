# Active Object Tracking on a Duckie Drone

Goal: a Duckiedrone (PiDrone) that finds a blue Duckiebot with its downward camera and follows it.

Volunteer undergraduate work at the Hacettepe University AI & Robotics Lab (Dr. Özgür Erkent).

| Phase | Status |
|---|---|
| **1. Stable hover:** altitude PID tuning, optical flow | 🔄 In progress (this README) |
| 2. Object detection: blue Duckiebot from the camera | ⏳ Planned |
| 3. Tracking: follow the target | ⏳ Planned |

Phase 1 so far: step-by-step tuning of the altitude (throttle) PID controller, with flight logs, plots and the reasoning behind every change.

The drone software is [h2r/pidrone_pkg](https://github.com/h2r/pidrone_pkg) (branch `dd21`, GPLv3). This repo only contains **my changes and experiments**: patches to that code, flight data, analysis scripts and notes.

---

## System

```
Laptop (Ubuntu)                        Drone "amelia" (Raspberry Pi)
├─ web interface (index.html) ──WiFi── ├─ Docker container (ROS Kinetic, Python 2.7)
│   arm / takeoff / keys               │   └─ screen session, 12 windows:
├─ Tab A: ssh → container → screen     │      rcore · FC · PID · State Estimator · Vision
└─ Tab B: ssh → same container         │      Optical Flow · ToF · rosbridge · web video ...
                                       └─ Flight controller board (Betaflight 3.3.3) ── ESCs ── motors
```

**Cascade control**
- **Outer loop (Pi, `pid_controller.py`, 60 Hz):** height error → throttle; velocity error (optical flow) → roll / pitch.
- **Inner loop (flight controller, Betaflight, ~kHz):** keeps the commanded attitude.
- Commands are RC values 1000–2000 (1000 = motors off, 1500 = level).

**Sensors**
- **VL53L0X time-of-flight (ToF):** height, 30 Hz, minimum ~5 cm.
- **Downward Pi camera:** optical flow (velocity).
- **IMU** on the flight controller.

---

## How to start the drone

1. **Network:** phone hotspot `duckietown` (2.4 GHz, Duckietown default password, phone WiFi off). Connect the laptop to the same hotspot.
2. **Power:** plug in the battery and wait 2–3 min. Check with `ping -c2 amelia.local`.
3. **Tab A** (laptop terminal):
   ```bash
   ssh duckie@amelia.local
   cd ~/catkin_ws/src/pidrone_pkg
   rake start                 # enter the Docker container
   screen -c pi.screenrc      # start the 12 ROS windows
   ```
4. **Tab B** (second terminal, same container):
   ```bash
   ssh duckie@amelia.local
   docker exec -it pidrone_pkg bash
   screen -X select 10        # Tab B is the "remote control" for Tab A's screen
   ```
5. **Check the camera / optical flow** before every flight:
   ```bash
   rostopic hz /pidrone/picamera/twist   # should be ~26 Hz
   ```
6. **Web interface:** open `web/index.html` **as a local file** (`file://...`, not from an https site), enter the drone's IP, press **Connect**.
7. **Flight controller (FC):** `screen -X select 1` in Tab B → Enter in Tab A → wait 20 s → `screen -X select 10`.

**Flight keys** (web page focused): `;` arm · `t` takeoff · `S` lower target 5 cm · `W` raise target 5 cm · **space = disarm**.

**Recording a flight** (Tab B):
```bash
cd ~/catkin_ws/src/pidrone_pkg/logs
rosbag record -O hoverN.bag /pidrone/state /pidrone/fly_commands /pidrone/range /pidrone/battery /pidrone/picamera/twist
# after the flight: Ctrl+C, then export to CSV
for t in state fly_commands range battery picamera/twist; do rostopic echo -b hoverN.bag -p /pidrone/$t > hoverN_${t//\//_}.csv; done
```

### Safety rules in the flight controller node (kept on)
The FC node disarms the motors if:
- the ToF reads above 0.5 m,
- the web heartbeat is missing for more than 3 s,
- the PID, ToF or state estimator heartbeat is missing for more than 1 s.

---

## The throttle PID

```python
# scripts/pid_class.py (current values)
throttle = PIDaxis(kp=1, ki=1, kd=1,
                   i_range=(-50, 50), control_range=(1200, 1450),
                   d_range=(-40, 40), midpoint=1390)
```

`output = midpoint + Kp·e + I + D` (e = target − height, in cm), then clamped to `control_range`.

| Term | What it does | What I learned |
|---|---|---|
| **midpoint** (feedforward) | Fixed guess of the hover throttle | Measured ~1390 in flight. The right value changes with battery voltage. |
| **P** (Kp) | Pushes in proportion to the height error | With Ki = 0 it leaves a steady-state error: `(needed throttle − midpoint) / Kp` |
| **I** (Ki) | Accumulates while the error persists | Closes the gap left by the midpoint, e.g. a sagging battery. `i_range` limits windup. |
| **D** (Kd) | Brakes fast height changes | Noisy here: the PID runs at 60 Hz but the ToF updates at 30 Hz. |

---

## Phase 1 — Flight log

One change per flight, each one recorded with rosbag. Battery values are the web interface reading.

| Flight | Date | Change | Hypothesis | Result |
|---|---|---|---|---|
| **hover1** | 30 Nov | Original code: Kp 1, Ki 0, Kd 1, midpoint 1350, cap 1375, target 5 cm | Baseline | Bounces 4 → 17 cm. Throttle pinned at the 1375 cap while descending. |
| **hover2** | 30 Nov | Cap 1375 → 1450, takeoff target 5 → 20 cm | Cap was the limit | Only 4 → 8 cm. Throttle ~1365, cap never reached. **Steady-state error:** midpoint too low and Ki = 0. |
| **flow test** | 2 Dec | Camera fixed (see below) | Drift came from the Pi not seeing it | Optical flow ~26 Hz. Axes verified by hand: **x = right (+), y = forward (+)**; signs correct. |
| **hover3** | 2 Dec | Midpoint 1350 → 1400 | Drone leaves ground effect | **First real lift**, up to 40 cm, oscillating 14–40 cm. Measured hover throttle ~1390. Once overshot to 63 cm → 50 cm safety cut worked. |
| **hover4** | 2 Dec | Midpoint 1400 → 1390, low battery (11.3 → 10.8 V) | Less overshoot | Only 4 → 12 cm. Same setting, weaker battery → a fixed midpoint is not enough; an integral term is needed. |
| **hover5** | 23 Dec | Outdoors on artificial turf | Bigger space helps | Grass moving in the prop wash fooled the optical flow (false −0.7 m/s) → pitch saturated. ToF once read 8.19 m (invalid value) → FC cut. Outdoors adds too many variables at this stage. |
| **hover6** | 25 Dec | Ki 0 → 1, i_range ±400 → ±50 | I closes the steady-state error | **~6.5 s airborne, mean height 24.7 cm** (target 20), even with the battery dropping to 10.7 V. Oscillation decays (peaks 35 → 40 → 29 → 21 cm). New finding: pitch averages ~1439 (constant "lean back") yet the drone drifts ~64 cm forward → constant forward bias (center of gravity or FC mounting). |

![hover6](phase1-hover/plots/hover6_analysis.png)

Regenerate any plot (needs `numpy`, `matplotlib`):

```bash
cd phase1-hover
python3 analysis/plot_flight.py hover6 --title "Ki=1, i_range +-50, midpoint 1390"
```

---

## Problems I hit (and fixes)

- **Drift with no correction.** The camera printed "Video capture started" but sent no frames, so optical flow published nothing and the Pi could not see the drift. `raspistill` showed `No data received from sensor`: the small **Sunny connector** on the camera board was loose. Reseat it **with the power off**, then do a full power cycle (the camera is only detected at boot).
- **FC shuts down with "web interface heartbeat".** Firefox throttles timers in background tabs. Keep the web page visible, or set `dom.timeout.enable_budget_timer_throttling = false` in `about:config`.
- **"Mixed Content" / web interface won't connect.** The page was opened from an https site; open `index.html` as a local file.
- **"Too high: 8.19".** 8190 mm is the VL53L0X "no valid measurement" value: the sensor was pointing at nothing, or sunlight interfered.
- **Battery sag changes everything.** The same throttle command gives less thrust at lower voltage. Compare flights only at similar voltages. The next step is tethered power from a bench supply.
- **Restarting the PID node kills the FC** (heartbeat rule). Restart the FC after the PID.
- `screen -X select` gives "Broken pipe": run `screen -wipe` first.

---

## Next steps

- [ ] Verify the center-of-gravity fix (hover7): does the forward bias disappear?
- [ ] Reduce the oscillation: D term / filtering of the ToF signal
- [ ] Tethered power (12 AWG wire + ≥10 A bench supply) for repeatable tuning
- [ ] Goal: 20 ± 3 cm for 10 s, then position hold at 40 cm for 30 s
- [ ] Object detection (blue Duckiebot) and tracking

## Repository layout

```
patches/            my commits on top of h2r/pidrone_pkg (git format-patch), GPLv3
phase1-hover/
  data/             CSV logs per flight (hover1 ... hover6, flow_test, flow_test2)
  plots/            analysis figures
  analysis/         scripts that produce the figures
phase2-detection/   (later)
phase3-tracking/    (later)
```

## License

`patches/` modify [h2r/pidrone_pkg](https://github.com/h2r/pidrone_pkg) and are GPLv3, like the original. Data, plots and notes © Sudenaz Şahan.
