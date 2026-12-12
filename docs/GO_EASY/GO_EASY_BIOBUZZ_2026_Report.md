# GO EASY — BIOBUZZ 2026-27 competition report and robot handbook

**What this is:** everything we built, measured, broke, fixed and learned with the GO EASY robot from 10 to 12 December 2026, written so the team can pick the robot up in the off-season without losing anything. The code in `TeamCode/` on this branch is exactly what was on the robot after the last match (pulled from the competition laptop on 12 Dec 2026, 15:40).

**Where we ended:** we did not make playoffs. A team was willing to pick us if our autonomous was reliable; the autonomous missed balls in the last match. The shooter logs (section 7) show why: **the flywheel jammed at the start of some shots, and our own code then put the shooter in a "blind" mode for the rest of the match.** That bug is fixed in this code but the fix was never tested on a field. It is the first thing to verify (section 10).

---

## Contents
1. [Quick start for next season](#1-quick-start-for-next-season)
2. [The robot](#2-the-robot)
3. [Field model and coordinates](#3-field-model-and-coordinates)
4. [Programs on the Driver Hub](#4-programs-on-the-driver-hub)
5. [Code map](#5-code-map)
6. [Tuned values (the numbers that matter)](#6-tuned-values-the-numbers-that-matter)
7. [What went wrong and what we learned](#7-what-went-wrong-and-what-we-learned)
8. [Competition timeline](#8-competition-timeline)
9. [Diagnostics, logs and tools](#9-diagnostics-logs-and-tools)
10. [Off-season to-do list](#10-off-season-to-do-list)
11. [Habits to keep](#11-habits-to-keep)

---

## 1. Quick start for next season

1. **Get the code:** in Android Studio, *Clone Repository* → `https://github.com/Santelot/FtcRobotController.git`, branch `go-easy-biobuzz-2026` (or `master` once merged). Let the Gradle sync finish **on internet** (5–15 min the first time). **Do not accept** the "Android Gradle plugin upgrade" pop-up.
2. **Upload to the robot:** plug the Control Hub into the laptop with a **data** USB-C cable, power the robot, wait until the device selector shows **REV Robotics Control Hub v1.0** (it shows "Medium Phone API" when the hub is not detected), select **TeamCode**, press **▶ Run**, wait for *"Install successfully finished"*.
   Wi-Fi alternative: join the robot network (`25517-RC`) and in the Android Studio terminal:
   `$adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"; & $adb connect 192.168.43.1:5555; & $adb devices`
3. **Before a match:** power-cycle the robot after an upload. Pick the program **of your alliance colour** (the colour is chosen by the program name, see section 4). Check the INIT LED colour (blue/cyan = BLUE, red/coral = RED).
4. **After a match:** let the TeleOp **end normally** (or press Stop) before cutting power — the shooter log is written at that moment. Then pull logs with Android Studio → *View → Tool Windows → Device Explorer* → `/sdcard/FIRST/` (section 9).
5. **Everything adjustable is in `RobotConfig.java`** plus a few constants at the top of each OpMode (`SimpleTeleOp.java` spot values, autonomous distances).

---

## 2. The robot

| Part | Details |
|---|---|
| Drivetrain | goBILDA SWYFT Drive V2 mecanum, 110 mm wheels, 4 motors on the **Expansion Hub** (0 `back_right`, 1 `front_right`, 2 `front_left`, 3 `back_left`) |
| Size | 16.5 in wide × 14.5 in long |
| Shooter | 1 flywheel motor `shooter` (Control Hub motor 0, **encoder required**), velocity-controlled |
| Intake + indexer | motors `intake` and `indexer` (Control Hub). **Always the same power at the same moment, opposite directions** (handled by the motor directions in `RobotConfig`) |
| Turret | 2 goBILDA servos `turret_servo_1/2` on **one shared gear**: they must always get the same target |
| Hood | goBILDA 5-turn servo `hood_servo`, 0–90° away from the frame, never toward it |
| Ramp arm | 2 servos `arm_servo_1/2` (mirrored) |
| Odometry | goBILDA **Pinpoint** (I2C bus 1, `pinpoint`) with 2 four-bar pods. X pod +120 mm, Y pod −165 mm, **Y pod direction REVERSED** |
| LEDs | goBILDA **Prism** (I2C bus 2, `prism`), 36 LEDs (1–18 left, 19–36 right) |
| Camera | HuskyLens on the turret (13 in high, 4.75 in ahead of the turret axis). **Disabled** (`USE_HUSKYLENS = false`, see 7.3) |
| Hubs | REV Control Hub + Expansion Hub. Driver Station network: `25517-RC` |

**Mechanical rules the code relies on**
- Turret servos: same direction, same target, same speed, same limits. Cable limits: servo 0°–290°.
- Turret measured on 12 Dec: **at the clockwise limit (command −120°) the turret really points 90° right → 0.75 real degrees per commanded degree** (`TURRET_REAL_PER_CMD`). The fixed B spots and the fixed auto shot use real degrees; the shot-map auto-aim still uses commanded degrees + its tuned corrections (7.6).
- Hood: `HOOD_DIRECTION = −1`, 0–90°.
- Ramp positions (servo degrees): ZERO 125/295 = P1 (since 12 Dec, the lowered P1 hurt reach), P2 250/175.
- Logitech F310 gamepads: **the MODE light must be OFF** (with it on, the left stick and D-pad swap). Supported controllers: Logitech F310 (X mode), DualShock 4, DualSense, Etpark, Xbox 360 — not the Razer Wolverine.

---

## 3. Field model and coordinates

`FieldMap.java` holds the field. Everything uses **inches** and this frame:

- Origin at the field centre. **+X toward the BLUE alliance wall**, **+Y away from the audience**. Headings counter-clockwise from +X.
- Inside wall faces at ±70.674 in; one tile = 23.558 in.
- Tiles: columns **A–F** from the red wall to the blue wall, rows **1–6** from the audience to the rear wall.
- Our hive cells (aim points): **BLUE D3 / D4** at x = +12.75, y = ∓13.44; **RED C3 / C4** at x = −12.75.
- Red is blue **rotated 180°**. That is why every autonomous is written in the **robot's own frame** (`driveTo(forward, left)` from the start pose): the same numbers give the mirrored route for red automatically.

**Start spots (robot centre)**
| Program | BLUE | RED | Facing |
|---|---|---|---|
| Duo, Minimal, Corner | F3 (63.42, −11.78) | A4 (−63.42, 11.78) | into the field (blue 180°, red 0°), back against our alliance wall (centre 7.25 in from it) |
| Solo | E6 (35.33, 63.42) | B1 (−35.33, −63.42) | back to the end wall (blue faces the audience, red faces the rear) |
| F1 Wait, F1 Shoot | F1 (63.42, −58.90) | A6 (−63.42, 58.90) | into the field |

**Fixed shooting spots used by the TeleOp B button** (robot on the tile centre, front along our wall toward the middle: F6 faces F5, F1 faces F2):
| Spot (blue / red) | Turret (real deg, + = left) | Speed (ticks/s) | Hood |
|---|---|---|---|
| F6 / A1 | −45 (45° right, at the centre of D4) | 1127 | 9.9° |
| F1 / A6 | +45 (45° left) | 1300 | 11° |
| D6 / C1 | −6.7 (just right of straight: the ball's backspin sends straight shots out; a slight angle makes it hit the ceiling and stay in) | 1150 | 0° |

---

## 4. Programs on the Driver Hub

**The alliance is chosen by the program name**, because **FTC never tells the robot its alliance** (unlike FRC). Every match program exists as BLUE and RED.

### Competition (group "Final")
| Program | What it does |
|---|---|
| **Final Biobuzz Dec11 BLUE / RED** (`SimpleTeleOp`) | The streamlined competition TeleOp (controls below). |
| **Final Biobuzz Dec 11 Auto Solo** | E6/B1: fire the preloads, then park slowly (power 0.3): `fire(); driveTo(2,0); driveTo(2,17.6); driveTo(85.7,17.6);` — 17.6 in keeps clear of the flower on the wall; ends with the front ~6 in into F2 / A5. **Worked well in matches.** |
| **Final Biobuzz Dec 11 Auto Duo** | F3/A4: 1 in forward, 2 tiles left to F1/A6, fire, 7 in back toward F2/A5. |
| **Final Biobuzz Dec 11 Auto F1 Shoot** | F1/A6: wait until 12 s, fire with the fixed F1 shot (turret 41.9° right real, 1300, hood 11 — from this start, aimed at D3/C4), then 1 in forward and 38.1 in right to the edge of F3/A4. **Never tested.** |
| **Final Biobuzz Dec 11 Auto Minimal** | F3/A4: 1 in forward, 7 in left (park only). |
| **Final Biobuzz Dec 11 Auto Minimal Corner** | F3/A4: 3 in forward, 22 in left slowly: whole robot inside F2/A5. |
| **Final Biobuzz Dec 11 Auto Minimal F1 Wait** | F1/A6: wait 15 s, 1 in forward, 38.1 in right to the edge of F3/A4. |

Every autonomous: robot still during INIT, D-pad ↑/↓ = extra start delay (0–15 s), preselects the TeleOp of the same colour and hands it the start pose.

### TeleOp controls (`SimpleTeleOp`, two drivers)
| Driver 1 (gamepad1) | |
|---|---|
| Left stick / right stick | drive (field-oriented with the Pinpoint heading) / turn |
| L3 | slow mode |
| A | "forward" = the way the robot faces now (face it away from the drivers) |

| Driver 2 (gamepad2) | |
|---|---|
| **B** | next fixed spot: F6 → F1 → D6 (red A1 → A6 → C1); starts on D6 |
| **RT** (hold) | shoot with the spot's speed + hood |
| **RB / LB** (hold) | shoot at 1300 + hood 11 / 1175 + hood 0 |
| LT | intake (ignored while shooting) |
| X | release / unjam (reverse) |
| D-pad ← / → | turret ±1° per press (max ±20), R3 clears |
| D-pad ↑ / ↓ | ramp P1 / P2 |
| BACK | stop shooter + intake |

- Driver 2 assigns their controller with **START + B** on the Driver Hub.
- **START + BACK held 5 s** on one controller = all controls on that controller (testing); again = back to two drivers.
- **The feed rule (the only one):** pollen moves into the flywheel only while a shoot button is held **and** the wheel is within ±50 ticks/s of its target, steady for 0.1 s, **and** its raw speed has not dropped 40 ticks/s since the last pollen (it must recover to within 20 for 0.15 s). Intake and indexer **brake** the instant feeding stops.
- **Shot sequence:** the indexer first pulls the pollen back (`INDEXER_BACKOFF_TURNS` = 0.35), the flywheel starts only after that, and a **stalled wheel** (full power, no motion for 0.35 s) is stopped for 0.5 s while the pollen is pulled back, then restarted.
- LEDs: moving orange/pink/cyan stripes = **feeding**; single orange/yellow flow = **spinning up, not feeding**; cyan = ready; blue or red flow in INIT = alliance.
- Driver Hub lines: **PUNTO** (spot, turret, hood), **Shooter** (target / real / power / volts and "ALIMENTANDO" or "esperando velocidad"), **Registro** (min volts, slowest loop, **ATASCOS** = jams), **I2C lento** (slow sensor reads, harmless now).

### Diagnostics (group "Diagnostico")
| Program | Use |
|---|---|
| **Prueba de Shooter** (`ShooterTest`) | Calibration route D5→D6→C6→B6→A6, manual speed (Y/A ±25), hood and turret correction on the D-pad, B records. This is how the shot map was made. |
| **Diagnostico de Shooter** (`ShooterDiag`) | ~2.5 min automatic test, robot on blocks, no pollen: rest volts, spin-up ×3, hold, coast-down, drivetrain load, 12 match cycles, encoder dropouts. Writes `/sdcard/FIRST/shooter_diag.csv`. |
| **Prueba de Odometria** (`OdometryTest`) | Spin test (5 turns, X/Y must stay < 1 in), straight test (4 tiles = 94.2 in), raw pod counts. Reads the Pinpoint even when odometry is off elsewhere. |
| Calibracion de Servos, Prueba de LEDs, Prueba de Control, Sensores: Prueba, Revision de Cableado | servo zeros, LED states, gamepad check, sensors, wiring. |

### Hidden (`@Disabled`, kept for reference)
`AutoPark` (now the base of Auto Minimal), `NewRobotTeleOp` (the team's original robot-oriented TeleOp), the StarterBot programs, and the old map-based TeleOp `FieldTeleOp` (the "OLD" Blue/Red versions). To bring one back, delete its `@Disabled` line.

---

## 5. Code map

| File | Role |
|---|---|
| `RobotConfig.java` | **All** hardware names, directions, servo zeros/limits, shooter gains, feature switches (`USE_ODOMETRY`, `ODOMETRY_FOR_AIMING`, `USE_HUSKYLENS`, LED settings). |
| `SimpleTeleOp.java` (+Blue/Red) | Competition TeleOp. Fixed spots only; background I/O thread for Pinpoint + LEDs; shot recorder. |
| `AutoRoutine.java` | Base of every shooting/parking auto: hardware, INIT, `driveTo(fwd,left)` (Pinpoint, or wheel encoders if the Pinpoint is not ready), `fire()` (shot map) / `fireFixed(realDeg, tps, hood)`, `waitUntil(s)`, jam handling, shot recorder. |
| `FinalAutoSolo/Duo/F1Wait/F1Shoot/Corner.java` | The routes (each with Blue/Red subclasses that only set the alliance). |
| `AutoPark.java` + `AutoMinimalBlue/Red` | Older park-only auto (own drive code with encoder fallback). |
| `ShooterController.java` | Flywheel velocity control: power = KF·speed·(12/V) + KP·error + slow I; ready = within ±50 for 0.1 s; stall detection + unjam. |
| `IndexerBackoff.java` | The quarter-turn pull-back before each burst. |
| `Odometry.java` | Pinpoint wrapper: health, bad-read tolerance, fault counters, raw pod counts. |
| `FieldMap.java`, `FieldLocalizer.java` | Field geometry, start poses, tiles, aim cells, shot-map helpers. |
| `StatusLights.java`, `Prism/` | GO EASY LED states on the goBILDA Prism (official driver in `Prism/`). |
| `DegreeServo.java`, `RobotServos.java`, `ArmControl.java` | Servos in degrees with speed limits; turret/hood/arm setup. |
| `TagVision.java` | HuskyLens AprilTag reading (off). |
| `FieldTeleOp.java` | The full map-based TeleOp (auto-aim from odometry, shot map by distance, no-shoot zone, corner resets). Kept for when odometry is reliable again. |

---

## 6. Tuned values (the numbers that matter)

**Shot map** (`FieldTeleOp.SHOT_*`, used by the map-based TeleOp and by `fire()` in the autos). Tuned on the competition practice field, blue, aiming at D4, competition pollen (softer than ours):
| Tile | Distance | Speed (ticks/s) | Hood | Turret correction (cmd deg, + = left) |
|---|---|---|---|---|
| D6 | 45.5 in | 1150 | 0° | 0 |
| C6 | 51.7 in | 1150 | 0° | +13 |
| B6 | 66.2 in | 1125 | 11° | +29 |
| A6 | 84.8 in | 1300 | 11° | +34 |

With our own (stiffer) pollen on 11 Dec the speeds were 1175 / 1175 / 1225 / 1300. **Re-tune per pollen batch.**

**Shooter** (`RobotConfig`): KF 1/2600, **KP 0.0015** (was 0.0006 — too slow to recover after each ball), KI 0.001, ready ±50 ticks/s for 0.1 s, spin-up 2500 ticks/s². Feed power **0.75** (was 1.0). One-pollen-at-a-time: drop 40 / recover 20 for 0.15 s. Back-off 0.35 turns.

**Flywheel health (Diagnostico de Shooter, 12 Dec, 12.67 V battery):** spin-up 0→1300 in **1.5 s** every time; holding 1300 needs only **0.56–0.60 power** (40% headroom); coast-down 1300→600 in **3.0 s** (no unusual friction); with the drivetrain at full power the wheel stayed 1274–1305 at 11.6 V; 12 match-like cycles all 1.5 s; 0 encoder dropouts; slowest loop 47 ms. **The motor, encoder, wiring and controller are healthy.**

**Autonomous speeds:** Solo, Corner, F1 Wait, F1 Shoot run at top power 0.3 (~13 in/s) to avoid overshoot and wall hits; Duo 0.5. With odometry the robot still ended a few inches **further** than planned on long moves.

---

## 7. What went wrong and what we learned

Each item: symptom → cause → fix → lesson.

### 7.1 The flywheel jammed and our code made it worse (the auto failure)
- **Symptom:** "blanks" out of the blue; in the last match the auto did not shoot all its preloads.
- **Evidence (shooter logs):** at the start of some bursts the motor sat at **100% power with the wheel reading 0** for 1.5 s while the battery dropped ~1.3 V (11.8 → 10.4 V): a **stalled** wheel, almost certainly a pollen wedged against it as it tried to start. Happened in at least 3 matches, including the TeleOp right after the last auto.
- **Our bug:** `ShooterController` had an "encoder missing" check (power on, no speed for 1.5 s). A stall looks exactly like that, so it switched to feed-forward-only for **the rest of the match**: the wheel then sat at ~940 of 1150, and nothing shot well again.
- **Fix (in this code, untested):** encoder-missing check removed; stall detection (full power + no motion 0.35 s) → wheel off 0.5 s, intake/indexer reversed to pull the pollen back, then a fresh spin-up; the flywheel now waits for the indexer pull-back to finish before it starts; jams are counted on the Driver Hub ("ATASCOS") and recorded.
- **Lesson:** a safety fallback that silently changes behaviour for the whole match is dangerous. Make fallbacks temporary, visible and logged. And find the **mechanical** reason pollen rests on the wheel (section 10).

### 7.2 Pinpoint I2C errors froze the control loop
- **Symptom:** occasional feeding into a slow wheel.
- **Evidence (FTC match logs):** "Error communicating with I2C device(s) 'pinpoint'" 6× in one TeleOp, 3× in another, none in autos; one stall measured ~0.27 s. While the loop is frozen, the intake keeps its last power.
- **Fix:** `SimpleTeleOp` reads the Pinpoint and drives the LEDs in a **background thread**; driving/shooting never wait on I2C. Slow reads are counted ("I2C lento").
- **Lesson:** never put slow or flaky sensor I/O in the same loop as safety-critical actuation. Check the Pinpoint cable routing (away from motor wires) and connectors.

### 7.3 HuskyLens made the position worse, not better
- AprilTag distance used uncalibrated `TAG_DISTANCE_K` / `TAG_HEIGHT_IN`, and the tag fix was trusted heavily: the moment a tag was seen, the pose jumped and aiming went "from amazing to horrible". Disabled on 11 Dec. **Calibrate before trusting a sensor**, and blend it in slowly.

### 7.4 Odometry: worked great at first, then drifted
- Fixes that worked: **Y pod direction REVERSED** (F3→F6 showed F1 before), corner reset (driver holds B in our corner), field-oriented driving only from the heading.
- Still unexplained drift in matches. Likely causes in order: pod cable or spring losing contact after hits, slightly wrong pod offsets (every turn adds error), IMU calibrating while someone moved the robot during INIT. The **Prueba de Odometria** spin and straight tests were built to tell these apart and were **never run** (section 10).
- Final competition setting: odometry **for the chassis only** (`USE_ODOMETRY = true`, `ODOMETRY_FOR_AIMING = false`); all aiming uses fixed spots.

### 7.5 FTC gives the robot no alliance information
- In FRC the field tells the robot its alliance; in FTC nothing does. We first used X/B buttons in INIT; forgetting them meant no aiming. Final solution: **separate BLUE and RED programs** + alliance colour on the LEDs during INIT.

### 7.6 The turret turns less than commanded
- At the clockwise limit (command −120°) the turret physically points −90°: **0.75 real degrees per commanded degree.** That explains why the shot map needed corrections growing to 34° at wider angles. Fixed spots now convert real → command. **Off-season:** measure the ratio properly (several angles, not one point), apply it to auto-aim, then set the map corrections back to ~0 and re-check.

### 7.7 Live tuning sticks silently changed the shot values
- In corner mode, driver 2's sticks adjusted speed and hood live; a resting thumb lowered the target speed mid-match. Removed. **Lesson:** competition controls should not have hidden "tuning" side effects.

### 7.8 Feeding fixes
- The out-of-range LED also blocked feeding (D-pad trims could push the turret past its limit) → B spots always feed, trims capped ±20°.
- LT intake kept running while shooting, and the motors coasted (FLOAT) → intake ignored while shooting, intake/indexer on **BRAKE**.
- Feed ramp (0.5 s to full) dragged pollen slowly into the wheel → instant feed at a fixed 0.75.
- Second pollen entering before the wheel recovered → one-pollen-at-a-time gate + 3× stronger recovery (KP).

### 7.9 Auto → TeleOp hand-off
- The autonomous saves "the Pinpoint's zero is this field pose + alliance" in memory; the TeleOp uses it if started within 2 minutes, once. It is lost on power-off, app restart or code upload. After Auto Solo (which starts facing the audience) field-oriented "forward" was 90° off until fixed (the TeleOp now computes "away from our drivers" from the start heading).

### 7.10 Electrical
- A **battery disconnected** mid-match (connector or switch), and the Driver Hub recorded a low of **10.37 V**. Loose main power also causes I2C errors. Check the battery connector, power switch and the hub's main power cable before every event.

### 7.11 Process lessons
- **The competition laptop died** mid-event. Recovery worked because a copy of every file existed outside it; now the code lives on GitHub. **Commit after every change that goes on the robot.**
- Uploading over **USB** was much less trouble than Wi-Fi adb at the venue.
- **Logs beat guesses.** The FTC SDK saves a system log per OpMode in `/sdcard/FIRST/matchlogs/` (one file per program name, overwritten each run); our recorders save `shooter_match_*.csv` (TeleOp) and `shooter_auto_*.csv` (autos). They only save if the OpMode **ends normally**.
- Several fixes were installed minutes before matches without a test run. Each untested change is a risk; batch changes and test them on the practice field.

---

## 8. Competition timeline

**11 Dec (setup and tuning)**
- Field-oriented TeleOp with automatic turret (odometry + HuskyLens), GO EASY LED design on the Prism (36 LEDs), velocity-controlled shooter, shot map tuned per tile with Prueba de Shooter, no-shoot radius (1.5 tiles), ramp positions.
- Fixed: LED intake/outtake swapped; Y pod reversed (odometry "working brilliantly" after); turret direction; Logitech MODE issue; HuskyLens disabled after it corrupted the pose.
- Two-driver controls, corner odometry reset, Auto Duo and Auto Solo; per-alliance programs; old programs hidden; Auto Minimal brought back as Blue/Red.
- At the venue: shot map re-tuned for competition pollen; red-LED (odometry bad reads) and yellow (no-shoot zone) explained; corner reset at either corner of our wall.

**12 Dec (competition day)**
- Morning: shots short in the TeleOp vs. Prueba de Shooter → RB/LB fixed-speed shots (1300/1175) added as plan B; ramp P1 back to zero.
- Odometry unreliable → fixed corner spots on B (F6 / F1, then D6), first with the robot facing the field centre, corrected to 45° with the robot along the wall; turret ratio 0.75 measured.
- **The laptop died** → new laptop set up (Android Studio was already installed; fork cloned; code restored from the off-laptop copy), uploads over USB.
- Odometry disconnected from aiming, then kept for the chassis only. Solo park slowed down (0.3) and routed with the path planner; moved 6 in away from the wall to avoid a flower.
- Feeding bugs found and fixed one by one (out-of-range block, LT while shooting, coasting, ramped feed); TeleOp rewritten as `SimpleTeleOp` (fixed numbers only).
- Diagnostico de Shooter: flywheel healthy. Recorders added. FTC match logs → Pinpoint I2C stalls → background I/O thread.
- Last matches: auto did not shoot every preload. Shooter logs → **flywheel jam + permanent blind mode** → fix installed (untested). New Auto F1 Shoot (wait to 12 s, fixed shot, park). No playoffs.

---

## 9. Diagnostics, logs and tools

**Pull logs from the robot:** connect by USB → Android Studio *Device Explorer* → `sdcard/FIRST/`:
- `shooter_match_<time>.csv` — TeleOp shooter recorder. Columns: `t, spot, target, vel, power, volts, ready, feeding, loop_ms, drive_pow`.
- `shooter_auto_<time>.csv` — autonomous shooter recorder: `t, target, vel, power, volts, ready, feeding, unjam, lock`.
- `shooter_diag.csv` — Diagnostico de Shooter.
- `matchlogs/Match-0-<program>.txt` — FTC system log of the last run of each program (errors, I2C problems, start/stop).

Double-click a file to open it; Android Studio keeps a copy under `%LOCALAPPDATA%\Google\AndroidStudio<version>\device-explorer\`.

**How to read a shooter log:** look for rows with `power` near 1.0 and `vel` 0 (jam), `feeding = 1` with `vel` far below `target` (feeding a slow wheel — should never happen now), `volts` below ~10.5 (battery), `loop_ms` above ~100 (loop stalls).

**Competition logs** are in `docs/GO_EASY/logs/` (TeleOp recorders, FTC match logs).

**Path planner:** `docs/GO_EASY/tools/path-planner.html` (open it in a browser) — same field math, robot size and routes as the code; animate any auto, edit `driveTo` / `fire` / `wait` steps, and copy the Java lines for `route()`. Timing is an estimate (~45 in/s at full power, ~4.5 s per fire).

---

## 10. Off-season to-do list

**First (to make the autonomous trustworthy)**
1. **Test the jam fix:** run Auto Solo and Auto F1 Shoot with 3 preloads 10 times each; pull `shooter_auto_*.csv`; confirm every pollen shoots and `unjam` is rare.
2. **Find the jam's mechanical cause:** load pollen as in a match and look at the flywheel — does a pollen rest against it? Fix the indexer stop / clearance so it can't.
3. **Test Auto F1 Shoot** on a field and correct `TURRET_REAL_DEG` if needed.

**Then (to get the "smart" robot back)**
4. Odometry: run Prueba de Odometria (spin + straight), fix the cause (pods, cable, offsets), re-route the Pinpoint I2C cable. Then set `ODOMETRY_FOR_AIMING = true` and use `FieldTeleOp` again.
5. Turret ratio: measure real vs commanded angle at 5+ points; put the result in `RobotConfig` and use it in auto-aim; re-tune the map corrections (they should become ~0).
6. HuskyLens: calibrate `TAG_DISTANCE_K` and `TAG_HEIGHT_IN` with a tape measure; use tags only as a gentle correction.
7. Move the Pinpoint/LED background thread into `AutoRoutine` and `FieldTeleOp` too.
8. Re-tune the shot map for whatever pollen the next event uses; add a mid-distance point between B6 and A6.

**Clean-up**
9. Delete dead code once the team agrees (`FieldTeleOp` OLD wrappers, StarterBot, unused corner-reset code), and keep one TeleOp + a short list of autos.
10. Verify `INDEXER_TICKS_PER_REV` (marked TODO) for the real indexer motor.
11. Write the driver cheat sheet (controls + LED meanings) on a card for the drive team.

---

## 11. Habits to keep

- One change → upload → **test on the practice field** → commit with a message saying what changed and why.
- Never cut robot power while a TeleOp is running; end it first (logs).
- Check before every match: battery ≥ 12.8 V at the start, battery connector and switch firm, Pinpoint and encoder cables seated, LED colour = our alliance, Logitech MODE light off.
- When something "randomly" fails: pull the logs before changing code.
