# Pollen Crusader calibration and PID tuning

Use this guide with **Super_OpMode**, gamepad 1 and **CHAIN_6WD**. Start at the top after a rebuild. If the robot already drives reliably, go to the section for the change you made.

[Bench checks](#bench-checks) · [Dimensions and rollout](#dimensions-and-rollout) · [Balance](#balance-and-stability) · [Recording data](#recording-a-run) · [Motor modes](#motor-velocity-pidf) · [Software PIDF](#software-velocity-pidf) · [Hub PIDF](#hub-velocity-pidf) · [Yaw PID](#yaw-rate-pid) · [Limits](#limits-and-driver-feel) · [Launches and fast turns](#launches-stops-and-fast-turns) · [Max](#testing-max) · [Crab walk](#crab-walk-and-clearance) · [Faults](#timing-faults-and-final-checks) · [Test log](#test-log)

**First session** — Check the motor directions, count five turns of each middle wheel, measure track and rollout, then drive straight and turn in Slow. Check `SOFTWARE_PIDF` and `RUN_WITHOUT_ENCODER` in INIT. Start in Slow with A. Both encoders must respond before tuning.

| File | What to change |
| --- | --- |
| [DriveConstants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java) | Hardware names and directions, geometry, ratios, response, gains, limits, logging and timing |
| [drivers-wish.properties](TeamCode/src/main/assets/drivers-wish.properties) | Buttons, layout, ordinary axes, starting gear and default steering |
| [CONTROLS.md](CONTROLS.md) | Driver reference for this guide’s button names |
| [Offline drive viewer](tools/drive-trace.html) | Open this file in a browser to inspect an example or a saved run |
| [TODO.md](TODO.md) | Mark completed measurements and remaining work |
| [Drive guide](doc/drive.md) | Equations, control loop, hardware sources and fault messages |

Use metres, kilograms, seconds and radians in the Java file unless the name specifies other units. Divide millimetres by 1,000. Enter angles with `Math.toRadians(degrees)`. Save the last working settings. Change one item per trial, rebuild and install TeamCode, then check INIT again. Stop the OpMode before installing. There is no live gain editor.

## What is known and what needs measuring

| Item | Current value | How to confirm |
| --- | --- | --- |
| Drive | Two rear REV HD Hex motors, one encoder per chain | Check motor and encoder plugs. Six linked wheels give two independent speed measurements. |
| Gearbox | **Two nominal 4:1 stages per motor** | Check for two REV-41-1602 cartridges on each side. [REV lists 76:21 per stage](https://docs.revrobotics.com/rev-crossover-products/ultraplanetary/cartridge-details). The combined reduction is 13.09750567:1. |
| Motor data | `TICKS_PER_MOTOR_REV = 28`, `MOTOR_FREE_RPM = 6000` | [HD Hex motor specifications](https://docs.revrobotics.com/duo-build/motion/motors/hd-hex-motor). These are motor-shaft values. |
| Sprockets | Equal on all three axles. `CHAIN_CENTRE_RATIO` and `CHAIN_FRONT_RATIO` both 1 | Verify tooth counts if the drive is rebuilt. Check the separate `EXTERNAL_RATIO = 1` assumption between gearbox output and rear shaft. |
| Wheels | 90 mm narrow traction in the middle and 90 mm omnis at both ends | Check tyre part numbers, load on the middle tyres and free roller movement. Measure travel under load. |
| Hub | Logo up, USB edge left, `USE_IMU = true`, `IMU_NAME = "imu"` | Verify that “ports left” is the USB edge and test the sign in INIT. |
| Frame | 288 mm calculated wheelbase, 318 mm **estimated** track, middle axle **assumed** halfway | Measure the three axle centres and actual tyre spacing with the robot assembled. |
| Mass and balance | The loaded centre lies between rear and middle axles. The midpoint, 72 mm aft of mid-frame, is an estimate. | Weigh the match-ready machine and check the least stable mechanism position. |
| Gains and limits | Initial settings for field tests | Record both sets of active motor gains, speed error, stopping distance and swept space on your tiles. |

**Settings you normally leave alone**

- `INIT_DRIVETRAINS` lists the hardware choices. The first entry becomes `DEFAULT_DRIVETRAIN`. `WHEELS` comes from the two powered entries in `Wheel`.
- `Gear.ORDER` follows the enum declaration from Slow to Max. The driver file sets the starting gear and shift buttons.
- `CARTRIDGE_4` is the exact ratio for one nominal 4:1 stage. `GEARBOX_RATIO`, `TICKS_PER_SHAFT_REV` and `FREE_TICKS_PER_SEC` are calculated from the motor and transmission data. Change the underlying hardware inputs when rebuilding.
- `DRIVER_FILE` points to the live controls asset. `LOG_TAG` is the name to filter in logcat.

**Recheck after changes.** Changing motors, cartridges, sprockets or wheels affects the count and speed checks. Moving wheels or spacers affects track and pivots. A different battery location, mechanism or payload affects balance and acceleration limits. New tyres, chain tension or tiles warrant fresh speed, turn and clearance trials.

## Bench checks

**Before powering up**, secure the battery, fasteners, encoder cables, sprockets and chain runs. Mark one sidewall on each wheel with power disconnected. Support the chassis securely so all wheels are clear. Keep hands, hair, tools and cables away from the moving parts. Have someone ready at Driver Station **STOP**. Use **B** for a drive stop while the program is running. A zero command still allows physical stopping distance.

1. Match the configuration to this table. One encoder connects to the matching motor port on each side. Select the motor type for the installed hardware. Check both sides have the same motor type. See [FTC hub ports](https://ftc-docs.firstinspires.org/en/latest/control_hard_compon/rc_components/hub/ports/ch-ports.html).

   | Side | Hardware name | Port to verify | SDK direction |
   | --- | --- | --- | --- |
   | Rear left | `CH_Motor_02` | 2 | `REVERSE` |
   | Rear right | `CH_Motor_03` | 3 | `FORWARD` |

2. Press **INIT**. Check **CHAIN_6WD**, **IMU**, **Logo UP / USB LEFT**, **366.73 ticks/rev** and the two encoder positions. Check **Feedback** and **Motor mode**. Copy **L PIDF** and **R PIDF** including the algorithm and P, I, D, F in order. Java values come from the software loops. In a hub mode, “Readback unavailable” means the port did not report them. A displayed ticks/rev value comes from configuration. The turn-count test below verifies it.
3. Do a separate IMU test on the floor. Press STOP and power down before moving the robot. With clear space and the OpMode in INIT, gently rotate the chassis clockwise as seen from above. **IMU** should go positive and settle near zero when still. Check the opposite sign turning left. Resolve a wrong sign or missing feedback before tuning yaw. Confirm `HUB_LOGO_FACING` and `HUB_USB_FACING` using the [FTC IMU convention](https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html).
4. Press STOP and power down before returning the robot to the stand. With all wheels securely raised again, reinitialize, centre both sticks, press **START**, wait for **READY**, release the shift buttons and tap **X** for Slow. Hold **A** for precision. Make very short inputs, returning both sticks to centre between them.

   | Test | Expected left / right speed after the ramp |
   | --- | --- |
   | Left stick gently up | Both positive, all six wheels rolling forward |
   | Left stick down | Both negative |
   | Hold RB, steer right | Left positive, right zero |
   | Hold LB, steer left | Left zero, right positive |
   | Hold LT, steer right | Left positive, right negative |
   | B or two mode buttons together | Both targets zero immediately. Release and centre both sticks to rearm. |

   On a stand the IMU sees little yaw even though wheels spin. Use this test for signs and counts only. **Stop immediately** for opposite wheel motion, a nonmoving encoder, binding, a climbing chain or uncontrolled acceleration. Check plugs, side assignment and `Wheel.reverse` first. `FORWARD_SIGN = -1` converts between the SDK and the robot on both reads and writes. The display uses positive forward and positive clockwise.

5. Record a side’s initial encoder position. Run that side slowly and count **five complete middle tyre turns** between matching marks using video if needed. Subtract the initial position from the final reading at the mark. Expect approximately **1,834 ticks** in magnitude per side. Compare equivalent turns on all three linked wheels. Verify both sides and both directions. Use a longer run if the marks are hard to read.
6. Press **STOP** and verify shutdown. Power down before repositioning the robot or touching the drive.

### If the count is wrong

```text
gearbox ratio      = (76 / 21)²
ticks / rear turn  = 28 × gearbox ratio × EXTERNAL_RATIO
ticks / tyre turn  = ticks / rear turn × CHAIN_CENTRE_RATIO
                   = 366.73016 with both additional ratios at 1
```

Count driven teeth divided by driving teeth for each extra reduction. `EXTERNAL_RATIO` means gearbox output turns per rear turn. Each chain ratio is rear turns per turn of that axle. Do not multiply by three for the three wheels. Check for skipped teeth, loose hubs and mismatched encoder cables. A discrepancy in counts per wheel turn comes before any rollout or PID adjustment.

## Dimensions and rollout

1. **Wheelbase** is the distance from front to rear axle centres along a side. Verify both sides. The starter-frame estimate uses `SIDE_CHANNEL_M = 0.408`, `FIRST_HOLE_M = 0.012`, `HOLE_PITCH_M = 0.016` and `SHAFT_HOLE = 4` from each end. This gives a 60 mm inset and `WHEELBASE_M = 0.288`.
2. **Middle axle** — Count large bearing holes from the rear, starting at 1. `CENTRE_SHAFT_HOLE = 13` gives 144 mm from rear to middle. Measure both gaps. If a custom mount breaks the hole pattern, use `CENTRE_AXLE_FORWARD_M = rear_to_middle - WHEELBASE_M / 2`. Positive points towards the front.
3. **Track** is the transverse distance between the centres of the two traction contact patches. Measure across the middle axle. For a symmetric frame set `TRACTION_OFFSET_M = (measured_track - CROSS_CHANNEL_M) / 2`. The 248 mm crossmember and **estimated** 35 mm offsets give 318 mm. The outside width is a separate clearance measurement.
4. **Nominal diameter** — Verify `TRACTION_DIAMETER_M` and `OMNI_DIAMETER_M`. Each linked wheel must roll the same distance per rear shaft turn. INIT checks the nominal diameter divided by ratio against the rear omni diameter within `CHAIN_ROLLOUT_TOLERANCE = 0.01`. Fix a mismatch at the hardware or input value.
5. **Loaded rollout** — Install the battery and match load. With drive power off, roll straight on the test surface, using the marks and a tape measure. Keep both sides straight. Measure distance across several revolutions for each middle tyre. Count partial turns by video if necessary. Repeat both directions three times. If the robot resists rolling, measure during a slow controlled straight pass without touching it. Use the median for each side.

   ```text
   side scale    = measured metres / (tyre turns × π × nominal diameter in metres)
   ticks / metre = ticks / tyre turn / (π × nominal diameter × side scale)
   example       = 1.396 m / (5 × π × 0.090 m) = 0.98747
   ```

   Set `LEFT_CHAIN_SCALE` and `RIGHT_CHAIN_SCALE` separately. At 1.000 the expected reading is **1,297.04 ticks/m**. Confirm against a measured straight run using position differences. A smaller scale increases the number of motor ticks commanded per metre. Check for slip if the scale changes with speed.

6. **Cross-check the turning geometry** on tiles. Use LT for a slow spin, stop and compare a marked angle with both encoder deltas. Divide each signed delta by its side’s ticks/metre. With clockwise positive, `effective track = (left metres - right metres) / turn radians`. A clockwise 180° spin uses +π and a left 180° spin uses −π. Average both directions. A systematic mismatch can indicate wrong rollout, scrub, tyre unloading or a slipping chain. Keep the physical track accurate because the stability model also uses it.

If refitting the older **REAR_GRIP** build, measure its rear contact spacing with `GRIP_OFFSET_M`, check `GRIP_DIAMETER_M` and the two scales on the `REAR_GRIP` enum entry. X during INIT only switches the software model. Return to **CHAIN_6WD** with the chains fitted.

## Balance and stability

The origin is on the floor, halfway between the front and rear axles and midway across the track. Forward, right and up are positive. Use the robot as it competes, including battery, mechanisms and payload.

**Check Loaded CG at INIT.** `LOADED_CG_FORWARD_M` takes priority over the mass calculation along the frame. Until measured, use halfway between the rear axle (−144 mm) and middle axle (0 mm). The default display should read about −72 mm forward, 0 mm right and 147 mm high. Replace −0.072 m with the measured signed value. The height is particularly important with a mechanism raised.

- **Whole-robot method** — Enter measured forward position in `LOADED_CG_FORWARD_M`, whole mass in `CHASSIS_KG` and the remaining coordinates in `CHASSIS_CG_RIGHT_M` and `CHASSIS_CG_HEIGHT_M`. Set `EACH_MOTOR_KG = 0` so the motors are counted once.
- **Separate motor method** — Use chassis values excluding both motor assemblies. Weigh one complete motor and gearbox for `EACH_MOTOR_KG`. Measure the combined motor centre using `REAR_MOTORS_CG_FORWARD_M`, `MOTORS_CG_RIGHT_M` and `MOTORS_CG_HEIGHT_M`. The current 10 kg chassis, 405 g per assembly, and all centre coordinates are placeholders. The program combines these by mass. To compute the forward position the same way, set `LOADED_CG_FORWARD_M = Double.NaN` and enter the chassis-only `CHASSIS_CG_FORWARD_M`.
- **Floor position** — Measure wheel or axle loads on level, equal-height supports. For each coordinate use `sum(load × signed position) / sum(load)`. Include the centre wheels even if their forward position is zero. Repeat with mechanisms extended.
- **Height** — Level wheel loads alone cannot determine it. Use CAD or a component mass list and `sum(mass × centre height) / total mass`. Check the highest plausible configuration. Avoid balancing a powered robot on edge.

`TIP_MARGIN = 0.55` scales an approximate static limit using `GRAVITY_MPS2 = 9.81`. Forward acceleration uses the distance from the loaded centre to the rear axle. Reverse acceleration uses the distance to the front axle. At the estimated height this gives about 2.65 and 7.94 m/s² respectively before per-side limits. These are command estimates. Measured acceleration can differ. The model assumes all end wheels can support the machine. A dropped centre axle or rocking chassis changes the support points. Keep conservative speed and acceleration limits and stop testing if any wheel lifts unexpectedly.

## Recording a run

Use an open, level area of the same tiles, with a second person watching the Driver Station. Mark a start line and a stopping line with adequate runout beyond it. Use the same payload and battery condition for comparisons. Record battery voltage under load from the Driver Station. Begin in Slow with A. Build up only after passing the stop, direction and stability checks.

**Read the signals in order.** The selected velocity controller regulates each motor’s speed independently. The chassis controller adjusts the difference between the two speeds to track yaw rate. Crab adds a heading controller above that and a separate fore/aft correction. Tune from the motors outwards.

| Display | What to compare |
| --- | --- |
| Drive | Elapsed time, last loop interval and `limited` when ramping or constrained. Observe steady plateaus separately. |
| Gear / Driver | Check gear, A, effective scale and shaped inputs. **MAX DIRECT** indicates immediate wheel requests. A small deflection may be in deadband. |
| LEFT_CHAIN / RIGHT_CHAIN | Target / measured / error in ticks per second, then signed position in ticks. Error is target minus measured. |
| Power | In software mode, signed L/R power commands. **FULL** means the side has reached +1 or −1. |
| Yaw rad/s | Goal is the feasible request. Cmd is the chassis plan after yaw feedback and ramping, before full-power compensation. Read is the measured yaw rate. |
| Speed / Encoder yaw | Forward speed, feedback source and velocity mode. With IMU active, compare the separate encoder rate to the IMU. |
| Arc while steering normally | Current yaw limit in rad/s and approximate lateral acceleration at the axle, `abs(measured forward speed × measured yaw)`. The planner also accounts for the offset of the loaded centre. |
| Crab / Arc / Heading deg | Side input, steered zero, cycle phase, estimated fore/aft excursion when available, moving heading goal, reading and wrapped error. |

The display updates about every 100 ms. Use a short recording for steady readings. For fast transients, enable the optional CSV trace below. Avoid tuning from one sample.

### Optional CSV trace

Set `LOG_TUNING = true` in the constants file for a short test, rebuild and install. The code sends a header at START and one line per active control sample to Android’s `PollenDrive` log. It uses the same encoder and IMU samples as the controller. Leave it off during normal driving.

**Try the example first.** Open [tools/drive-trace.html](tools/drive-trace.html) from the project folder in a browser. Choose **Example**, enter **1.5** and **2** seconds, and click **Apply**. The synthetic left chain target is 980 ticks/s and the mean reading is 960.4 ticks/s. The steady error is 2.00%. Click **Right chain** to compare its 5.50% error. **Motor power** shows 0.350 on both sides and zero integral for this feedforward-only example. **Full run** restores the whole graph. The viewer works offline and sends no motor commands.

**Capture a real run.** With ADB connected to the Robot Controller, save the recent buffer soon after Driver Station STOP. Use a fresh filename per trial. Keep USB cables out of the drive area. Connect after stopping for a moving trial or use a suitable wireless connection.

```sh
adb logcat -d -v raw -s PollenDrive:I > trial-01.txt
```

For longer trials the buffer can overwrite the start. With a suitable connection, start `adb logcat -T 1 -v raw -s PollenDrive:I > trial-02.txt` before START and use Ctrl+C on the laptop after STOP. See the [Android logcat reference](https://developer.android.com/tools/logcat).

1. Choose **Open trace** and select the text file. The viewer reads the newest run with a `TUNE,` header. Verify the filename and sample count. If the header was overwritten, capture another run. Check warnings for skipped rows or timing gaps before interpreting spikes.
2. Choose **Left chain**, **Right chain**, **Yaw rate** or **Crab heading**. Drag across a region to zoom or enter the interval in seconds. Use the arrow keys on the plot to step through samples. The sensor reading precedes the new command on each row, so expect a delay.
3. Compare mean and peak absolute error. A steady percentage appears for speed or yaw rate when the goal span is at most 5% of its nonzero mean magnitude. Select a plateau after the ramp. The label alone cannot tell whether the motor has settled. Heading errors wrap across ±180°. Outside L3 the heading fields are empty.
4. For `SOFTWARE_PIDF` traces, open **Motor power**. Compare `left_power` and `right_power` with `left_i_power` and `right_i_power`. **At full power** gives the percentage of selected samples with a power magnitude of 1. Hub logs have blank power columns. Older logs show `LEGACY` and still plot speeds, yaw and headings.
5. **Export CSV** saves just the selection. For a spreadsheet plot `left_goal_tps` and `left_read_tps` against `time_s`, then repeat for the right side. Compare `yaw_goal_rad_s`, `yaw_cmd_rad_s` and `yaw_read_rad_s` separately. Wrap angle differences with `MOD(goal - read + 180, 360) - 180`. Disable `LOG_TUNING` and rebuild after testing.

### A repeatable baseline

1. Hold **D-pad down** for continuous steering, centre right X and drive straight. Use steady inputs over a measured stretch. Begin with Slow + A, then Slow. Repeat in reverse. Use Medium or High only with enough space and after stable results.
2. Compare the plateau after the target stops ramping. At full straight stick with current nominal geometry, expect these approximate **commanded** values per side. Different rollout scales, steering feedback and [full-power compensation](#reading-full-power) can change each motor target.

   | Gear | Nominal speed | Nominal full stick | With A |
   | --- | ---: | ---: | ---: |
   | Slow | 0.76 m/s | 980 ticks/s | 353 ticks/s |
   | Medium | 1.40 m/s | 1,820 ticks/s | 655 ticks/s |
   | High | 2.16 m/s | 2,800 ticks/s | 1,008 ticks/s |
   | Max | 2.16 m/s | 2,800 ticks/s directly | 1,008 ticks/s |

3. For each nonzero plateau record mean measured speed, peak overshoot, time to settle, drift from the marked line and stopping distance. Use `100 × abs(mean target - mean read) / abs(mean target)` for steady error. Example — 980 requested and 926 measured gives about 5.5%. At tiny targets use absolute ticks/s because encoder readings are discrete.
4. Repeat three times in each direction and compare the median and worst run. Pick a tolerance before testing. An initial **example** goal is under 5% steady error at moderate speed with no sustained hunting. Set the actual tolerance, stopping distance and clearance for your paths. Reject a faster setting if it makes the worst stop or swing unacceptable.

## Motor velocity PIDF

Select one `VELOCITY_MODE` in [DriveConstants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java), rebuild and install. Confirm **Feedback**, **Motor mode**, **L PIDF** and **R PIDF** at INIT. The gamepad cannot switch controllers.

| `VelocityMode` | SDK motor mode | Who adjusts power | Gains to edit |
| --- | --- | --- | --- |
| **`SOFTWARE_PIDF` (selected)** | `RUN_WITHOUT_ENCODER` | Java reads `getVelocity()` and writes `setPower()` every cycle | `SOFTWARE_LEFT_PIDF` and `SOFTWARE_RIGHT_PIDF` |
| `HUB_DEFAULT` | `RUN_USING_ENCODER` | The hub receives `setVelocity(ticksPerSecond)` | Program leaves the port settings alone |
| `HUB_PIDF` | `RUN_USING_ENCODER` | The hub receives velocity commands with a shared gain override | `VELOCITY_P`, `VELOCITY_I`, `VELOCITY_D` and `VELOCITY_F` |

**Keep both encoders connected in every mode.** `RUN_WITHOUT_ENCODER` bypasses the hub's built-in speed regulation. Java still measures velocity and position. Sending `setVelocity()` would switch the port back to hub velocity control, so the software mode uses `setPower(0)` for stops too. See [FTC motor modes](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-motor-modes/tech-tip-motor-modes.html).

### Software velocity PIDF

Start with the [bench checks](#bench-checks) and save a [baseline](#a-repeatable-baseline). Check battery, gearing, encoder signs, chain tension, rubbing and tyre contact before adjusting gains. For comparison, repeat a short baseline in `HUB_DEFAULT` under the same load and battery conditions. Rebuild with the desired mode for each trial.

The following values are **starting estimates**. Java uses one [VelocityPidf](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/VelocityPidf.java) per chain with separate state. The arguments are P, I, D and F in that order. The hub uses a different scale. **Never copy the hub's F into these fields.**

```java
static final VelocityMode VELOCITY_MODE = VelocityMode.SOFTWARE_PIDF;
static final VelocityGains SOFTWARE_LEFT_PIDF  = new VelocityGains(0.90, 5.0, 0.0, 1.0);
static final VelocityGains SOFTWARE_RIGHT_PIDF = new VelocityGains(0.90, 5.0, 0.0, 1.0);
```

```text
target = final motor goal in ticks/s ÷ FREE_TICKS_PER_SEC
speed  = measured motor ticks/s ÷ FREE_TICKS_PER_SEC
error  = target − speed
plan   = ramped chassis request for this motor ÷ FREE_TICKS_PER_SEC
bias   = clamp(F × (plan − target), −I limit, +I limit)
feedforward = clamp(F × target + bias + ramp power, −1, +1)
power  = feedforward + P × error + integral contribution − D × filtered acceleration
```

`FREE_TICKS_PER_SEC` is 2,800 for these motors. P and F act on fractions of that speed. I is per second and D is in seconds. The controller applies power from 0 to +1 for forward and −1 to 0 for reverse. Overspeed can reduce power to zero. A zero target clears the loop and invokes the motor's brake setting. A direction change resets the integral and derivative history.

The plan and motor goal agree except when the other motor is at full power and behind. The bias keeps a small change in that goal from creating a second jump in feedforward. Its limit is the available integral range, zero when I is disabled. Ramp power adds a signed [acceleration feedforward term](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-feedforward.html) while speed changes. It tapers off near the request and stays off during chain take-up.

1. **Isolate the speed loop.** Save `YAW_KP`, `YAW_KI`, `YAW_KD`, `SOFTWARE_ACCEL_FF_S` and `SOFTWARE_BRAKE_FF_S`, then temporarily set all five to zero. Hold D-pad down, centre right X and drive straight in short passes with room for drift. Begin in Slow with A. Check both measured speeds follow the requested signs. Use loaded tiles for tuning. Keep the chain, acceleration and stop protections active.
2. **Measure F on each side.** For a feedforward-only trial, use `new VelocityGains(0, 0, 0, 1)` on both sides. Use the same steady, moderate input in each direction and select the settled part of each trace. Avoid creeping, slipping, shifting, ramping and **FULL** samples. Estimate `F = abs(mean power) × 2800 / abs(mean measured ticks/s)`. For 0.350 power and 900 ticks/s, F ≈ 1.089. With only F active this also equals `old F × abs(goal / measured)`. Repeat at several attainable speeds, take a representative value per side, then retest. Check the mechanics if one result is very different.
3. **Add P for quick recovery.** Keep I and D at zero. Try P = 0.20, then steps of 0.05. Compare a repeatable Slow + A to Slow transition and back. Increase P while recovery improves. Back off to the last smooth setting if speed alternates above and below target or the chain buzzes. Never stall a wheel to create load.
4. **Add I for a persistent error.** If the speed is attainable and still settles off target, try increments of 0.25 per second. Inspect **Left I** and **Right I** in the power plot. The loop limits stored effort to the smaller of `SOFTWARE_I_LIMIT = 0.18` and the absolute normalized target. The loop builds correction only within `SOFTWARE_I_ZONE = 0.09` of free speed (252 ticks/s). Larger errors can unwind stored effort. Saturated outputs cannot accumulate more effort in the saturated direction. If error stays outside this band, check the F estimate, P and available torque first. Reduce I for a delayed surge, a long downshift overshoot or slow hunting. Check F and drag if I stays pinned.
5. **Try D only if needed.** D starts at zero. If a repeatable overshoot remains, try 0.001 s steps. D uses filtered measured acceleration so a target change alone produces no derivative spike. A longer `SOFTWARE_D_FILTER_S` than 0.045 s smooths noisy measurements and adds delay. Remove D if it adds chatter or fails to improve the trace.
6. **Restore yaw feedback** and tune the [launch and brake terms](#launches-stops-and-fast-turns) separately. Verify Slow, Medium, both directions, release, B, a downshift and a reversal after stopping. Once these work, compare a clear straight run and gentle arcs in High. Record actual speed, full-power samples, yaw error and stopping distance on fresh and partly discharged batteries. Keep the settings with repeatable tracking and stopping. To revert, restore the saved mode and gains, rebuild and verify INIT.

### Reading full power

The **Gear** row shows the nominal reference. Under software PIDF, both High and [Max](#testing-max) can exceed it in either direction. Release A and fully deflect the drive stick outside crab and pivot modes. The extra range also applies to the pair of targets in a rolling turn. In High, if both chains can keep up, their targets advance one acceleration step beyond the slower side’s measured speed while preserving the yaw correction. Max scales the pair using measured wheel speeds and a small lead from `SOFTWARE_MATCH_TOLERANCE_MPS`. The [control loop description](doc/drive.md#motor-and-frame-data) explains the calculation. Hub modes use the nominal targets.

The motor can reach **FULL** while its measured speed is still below the goal. Increasing P or I cannot supply more than 100% output. Compare the two controllers using **measured** speed and steering on the same course. Neither mode guarantees extra top speed under load.

Once both encoders confirm motion in the requested common direction, if one side at full power falls behind, the software loop can lower the other side's goal by the shortfall in m/s. The reduction grows at up to `SOFTWARE_MATCH_RATE_MPS2 = 7.5` m/s², independent of the throttle ramp, so a late encoder reading cannot cause a large sudden speed cut. This helps preserve the requested speed difference for a turn. When both sides are at full power, `SOFTWARE_MATCH_TOLERANCE_MPS = 0.015` ignores small differences between their shortfalls. Check encoder noise and straight-line drift before changing this tolerance. The adjustment cannot reverse a wheel. It leaves centre spins and stationary-side pivots alone.

For example, in a **simulation** the left side could reach only 2,380 ticks/s and the right could reach 2,548. With a straight High request the left stayed at 1.000 power and the right settled near 0.934. Both measured about 2,380 ticks/s. The left goal stayed at 2,800 and the right goal followed the attainable speed. Your readings will depend on load and battery. If the machine drifts with equal measured speed, check tyre rollout, grip and chain engagement.

### Hub velocity PIDF

Use `HUB_DEFAULT` for the installed port settings. Record the algorithm and P, I, D and F shown at INIT. Resolve missing or different readbacks before using the shared override. For a known working pair of compatible PIDF ports, copy the saved coefficients to `VELOCITY_P`, `VELOCITY_I`, `VELOCITY_D` and `VELOCITY_F`, choose `HUB_PIDF`, rebuild and confirm both readbacks. See [FIRST’s PIDF example](https://github.com/FIRST-Tech-Challenge/FtcRobotController/wiki/Changing-PIDF-Coefficients).

1. Use the same straight tests with yaw gains saved and temporarily zero. Start with the hub's working F and modest P. Reduce I and D to zero separately. The [Road Runner estimate](https://github.com/acmerobotics/road-runner-quickstart/blob/quickstart1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/drive/DriveConstants.java) for hub F is `32767 / 2800 ≈ 11.7025` in firmware units. Try a small increase for consistent underspeed on both sides at attainable targets. Reduce F for overspeed.
2. Adjust P in small steps, such as 10 to 10.5, to improve speed recovery without hunting. Try a small fraction of a known working I only for sustained error. Add D last if a measured overshoot improves. Remove it for chatter. Record each change. Restore yaw feedback and recheck both directions and braking.
3. To restore the original firmware setup, choose `HUB_DEFAULT`, rebuild and install, then power-cycle the stopped hub and verify INIT readback. This mode skips gain writes. [FTC describes when custom coefficients reset](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pid_coefficients/pid-coefficients.html).

## Yaw rate PID

Yaw rate is how fast the chassis turns, in rad/s. Heading is which way the nose points, in degrees on the display. Start with **IMU** shown as the source. When IMU feedback fails the robot uses `(left speed - right speed) / track`. This fallback cannot independently verify grip or actual yaw.

1. With the velocity loops working, use Slow on clear tiles. Record both directions of **LT** centre spins, **LB** and **RB** side pivots and gentle rolling arcs with **D-pad down**. Use the same steering input and marked start/end headings each run. Include a straight run to check pulling.
2. Look at **goal**, **cmd** and **read**. If the goal is below the request or the command is ramping, examine speed and acceleration limits first. If only encoder yaw disagrees with the IMU, recheck track, rollout and slip. Fix wrong signs first.
3. Save the existing gains. For a fresh tune, begin with `YAW_KI = 0` and `YAW_KD = 0`. Adjust `YAW_KP` from a small value towards the present 0.16 starting point. Use small steps and compare speed tracking and overshoot. Back off when left/right corrections alternate or the head oscillates on a straight run.
4. Add damping with `YAW_KD` only if it improves the measured transient. The current starting value is 0.004 s. The derivative acts on filtered measurement. Reduce D for chatter. A longer `YAW_FILTER_S` than the current 0.045 s smooths noise but adds lag.
5. Add `YAW_KI` gradually only when a repeatable steady error remains. The current starting value is 0.18 per second. Hold a steady, achievable turn long enough for `YAW_SETTLE_S = 0.35`. The controller resets accumulation after a mode change, sign change or target step above `YAW_CHANGE_RAD_S = 0.08`. Limiting delays accumulation. Reduce I first for a slow overshoot after a long turn.
6. `MAX_YAW_CORRECTION_RAD_S = 0.55`, `MAX_YAW_INTEGRAL_RAD_S = 0.18` and `MAX_CORRECTION_FRACTION = 0.35` bound correction. If the controller regularly hits them, check the mechanics, requested speed and feedback before widening anything.
7. Repeat in Medium, then High if space and measured stability allow. Record time through a marked 90° turn and coast after centring the sticks. Manual pivots command a rate while held. The driver chooses when to stop. A good setting is predictable in both directions, including after sustained turns.

## Limits and driver feel

Use Slow through High to tune the ramps and cornering limits. Max bypasses them. Keep the gains fixed while adjusting limits. Start with reduced limits and increase one at a time. Repeat on the same marked course with the same driver. Measure the longest stop and widest turn, including ordinary stick release.

| Settings | Test and decision |
| --- | --- |
| `FREE_TICKS_PER_SEC = 2800` from the motor data | High and Max use this reference for stick scaling. Measure sustained forward and reverse speed, yaw and the longest stop under load. Keep the rated motor data unchanged while tuning speed response. |
| `MAX_ACCEL_MPS2 = 7.5`, `MAX_BRAKE_MPS2 = 10.0` per side | Test launch, shifting and slowing under command. Reduce for wheel spin, chain shock or lifting. Neutral, B and faults bypass the ramp. Measure the real stopping distance separately. |
| `CHAIN_TAKEUP_MPS = 0.070`, `CHAIN_TAKEUP_ACCEL_MPS2 = 3.5` | Test gentle starts and changes of direction. The controller commands zero before reversing the chain. Lengthen the gentle region or reduce its acceleration for a harsh take-up. Fix physical slack first. |
| `CHAIN_REVERSAL_RATIO = 3.0`, `CHAIN_REVERSAL_MAX_MPS = 0.30` | The first reversing sample requests zero. Wait while opposing speed exceeds `min(0.30, max(0.070, 3 × abs(next speed)))` in m/s. Lower the cap or ratio if re-engagement shocks the chains. Check for lag in crab mode. |
| `MAX_YAW_RAD_S = 6.0`, `MAX_ROLLER_MPS = 0.85` | Time centre and side pivots in both directions. Reduce for roller chatter, skidding or excessive stopping angle. The furthest roller moves laterally at yaw rate × distance from the traction axle. |
| `MAX_LATERAL_MPS2 = 3.5` | Test tightening turns while driving. Reduce for sideways slide or unloading. Start slow and leave room for both ends of the machine. |
| `Gear` scales 0.35 / 0.65 / 1.00 / 1.00 and `PRECISION_SCALE = 0.36` | Verify X down, Y up, one shift per tap, both together ignored, A for precision. A multiplies the gear. Lower gears should make small corrections easier. |
| `STICK_DEADBAND = 0.06`, `STICK_CUBIC_BLEND = 0.20`, `TRIGGER_THRESHOLD = 0.50` | Confirm both released sticks arm reliably. Use the smallest deadband that rejects drift. More cubic blend softens the middle. Confirm LT engages intentionally. |
| `AUTO_MIN_TURN = 0.08`, `AUTO_CENTRE_BAND = 0.08`, `AUTO_SIDE_BAND = 0.12`, `AUTO_HYSTERESIS = 0.04` | Compare AUTO with D-pad down using slow circles and near-pivots. Smaller bands reduce accidental snapping. Increase hysteresis slightly for mode chatter near a boundary. Check the effective Pivot display. |

### Launches, stops and fast turns

Allow space for a wide curve and a full stop. Use the same surface, battery state, payload and driver. Begin in Slow with A. Check both directions before increasing speed. Stop for wheel lift, sliding, oscillation, chain noise or an unexpectedly long stop. Fix mechanical issues before changing gains. Change one value per test.

1. **Establish a baseline.** With steady PIDF tuned, set `SOFTWARE_ACCEL_FF_S` and `SOFTWARE_BRAKE_FF_S` to zero. Record three starts and stops. Measure time from throttle application to 90% of the settled speed and distance from stick release to rest. A [CSV trace](#optional-csv-trace) shows motor response. Use tape or video to measure ground travel because the wheels can slip.
2. **Tune launch.** Increase `SOFTWARE_ACCEL_FF_S` from zero in 0.02–0.05 s steps. The shipped trial value is 0.38 s. This coefficient multiplies the change in normalized speed per second. It adds effort during the ramp without changing the steady target. Keep the smallest value that gives the quickest repeatable start with no chain shock, overshoot, drift or loss of contact. Recheck forward starts with the battery and mechanisms in their most rearward positions.
3. **Tune slowing under power.** With the same stick input, downshift or hold A. Increase `SOFTWARE_BRAKE_FF_S` from zero in the same steps. The trial value is 0.30 s. Watch for undershoot and a second surge. Reduce it if the wheels slow too far and have to accelerate again. Neutral and B bypass this term and command [zero-power braking](https://javadoc.io/static/org.firstinspires.ftc/RobotCore/6.2.0/com/qualcomm/robotcore/hardware/DcMotor.ZeroPowerBehavior.html). Measure those stops separately.
4. **Check reversals.** Start slowly. Reverse the stick on a straight run. Both power traces should reach zero on the first update. With a strong straight reversal they should resume together after both chain speeds fall below the threshold. Compare encoder signs and the turn rate during the stop. A jam or missing feedback needs inspection.
5. **Compare rolling turns.** Hold D-pad down to stay in ARC. Hold the same forward input, then steer gently, halfway and fully in separate runs. Repeat to each side. Compare straight and corner plateaus with `retained speed = 100 × abs(turn speed / straight speed)`. Estimate the radius in metres as `abs(turn speed / measured yaw)` when yaw is steady and nonzero. Record both. A high percentage with too wide a radius misses the corner. Use **Speed**, **Arc**, **Power** and **Yaw rad/s** on the Driver Station.
6. **Choose the turning limit.** Full throttle should let the outside chain keep pulling while the inside slows. Ease the throttle to tighten the line. If the measured turn rate tracks its goal but the arc is too wide, examine `MAX_LATERAL_MPS2`. A higher value allows a tighter arc and costs more forward speed. Reduce it for sliding, unloading or excessive speed loss. If yaw misses the goal, check grip, chain output, rollout and IMU sign before [tuning yaw PID](#yaw-rate-pid). Recheck with AUTO and both turn directions, including a left-to-right switch.

### Testing Max

High and Max can both use 100% motor power. Max changes how quickly the controller requests speed and how much steering is available. The [Max gear description](doc/drive.md#max-gear) covers the wheel mix and full-speed matching.

1. Complete the bench and stop checks first. With both sticks centred, tap Y twice from Medium, releasing between taps. Confirm **MAX DIRECT**. Tap X once and confirm **HIGH**. Holding Y should never shift twice.
2. On a clear floor, enter Max at neutral, hold A and try short, small inputs first. Wheel goals should change on the next sample. Max skips chain take-up, the acceleration and braking ramps, ramp feedforward, the balance estimate and the normal turn limits. Changing those settings will have no effect on a Max launch.
3. Check neutral, B and steering. The chain reversal brake still applies. Watch for skipped teeth, unintended wheel lift and sliding. End the test if any occur. Releasing A with a displaced stick immediately requests the larger range.
4. Compare the same run in High and Max. Record time to 90% speed, distance to stop and turning radius. Full steering in Max can stop the inside chain or spin the robot at full wheel speed. The **Arc** row shows the full-mix reference in Max. The CSV gear field is `MAX`. Verify X restores High and its normal turn response.

## Crab walk and clearance

The front and rear omnis let the chassis swing while the middle tyres grip. Every sideways pass uses the two drive motors to make an arc. A forward pass with the nose angled right and a reverse pass with the nose angled left both move the axle midpoint to the right. The pattern repeats while sideways input is held.

![Simulated high-gear path showing alternating forward and reverse arcs over three cycles](doc/crab-path.svg)

The figure uses the current controller, equal 55 ms motor lags, a loaded speed of 90% of nominal at full power, 10 ms updates, the left stick fully right, and no steering or tyre slip. It traces one point. Actual chassis corners, mechanisms and stopping motion extend beyond this line.

### Measure before tuning

1. Measure the furthest points of the assembled robot forward, back, left and right from the **middle axle midpoint**. Include bumpers, mechanisms and overhang. Mark an open grid with a reference line along the starting nose direction. Use fixed overhead video from a safe location or a spotter clear of the test area.
2. In **Slow**, centre the sticks and hold **L3**. Start at half left X with left Y and right X centred. Test both sides. The heading goal should alternate about ±28° for the stock stick settings. The left and right chains change speeds throughout the cycle.
3. At full horizontal input the target sweeps to **±45° around the steered zero**. Watch several complete cycles. The nose turns back through zero between swings. Confirm continuing sideways progress, alternating forward and reverse travel and no sustained quarter-turn followed by straight travel.
4. Record the lateral distance per complete cycle, maximum forward and backward excursion of the axle midpoint, heading overshoot, and the furthest point reached by **any corner**. Compare positions at matching phases after the shorter first pass. Measure both sides. Repeat with A, the other gears and changes of direction.
5. Apply right X gently during the passes. **Zero** should rotate clockwise to the right and counterclockwise to the left. Release right X. The arcs should continue around the new zero. Try left Y with sideways input to check diagonals. A pure left Y request follows the current zero forward or backward. A quick switch from full right to full left swaps passes while preserving nose motion. After a stop, the controller can start in reverse if the nose points away from the requested side.
6. Centre both sticks during different parts of the cycle. Check that the targets go to zero without a return turn. Continue holding L3, resume and verify the steered zero was retained. Release L3 with sticks centred. A new press captures the current heading. Test B and a conflicting mode button separately.
7. For a rough clearance check with fixed zero, a corner at forward offset `f` and sideways offset `r` can sweep up to `sqrt(f² + r²)` from the axle midpoint. Add the **measured** maximum fore/aft displacement, stopping travel and a margin for variation. Confirm the whole path on video. Right-stick steering rotates the path and changes the space needed.

**The 90 mm half stroke is a target at the axle midpoint.** The **Arc** estimate projects wheel speeds along zero and is clamped internally. It cannot detect a sideways slide, a skipped chain or actual corner clearance.

### Adjust the pattern

Change geometry and timing before gains. Use the same input and gear each time. The configured angles are goals and physical overshoot is possible.

| Setting | Initial value | What to adjust |
| --- | ---: | --- |
| `CRAB_HALF_STROKE_M` | 0.090 m | Reduce for less fore/aft travel. This also reduces sideways progress per pass. |
| `CRAB_MAX_ANGLE_RAD` | 45° | Reduce for less nose swing and corner sweep. Larger angles ask more of yaw tracking. Keep below 90°. |
| `CRAB_CYCLE_S` | 1.70 s | High gear nominal period. Increase first if the chains cannot keep up, the heading overshoots or commands spend much of the cycle ramping. Slow, precision and steering can lengthen the cycle. |
| `CRAB_START_S` | 0.12 s | Max skips the start ramp. In other gears, increase if entry or a direction change is too abrupt. Check chain tension too. |
| `CRAB_ZERO_RATE_RAD_S` | 120°/s | Maximum steering rate in High. Reduce for finer right-stick control. |
| `CRAB_YAW_FRACTION`, `CRAB_ZERO_FRACTION` | 0.85, 0.65 | The first leaves yaw capacity for correction. The second caps the share steering can use during the arc. Reduce the steering share if steering crowds out the swing. |
| `CRAB_STEERING_LAG_RAD` | 20° | Steering slows as the previous goal falls behind in the steer direction. Reduce to let zero run less far ahead. Check heading feedback first. |
| `CRAB_SWEEP_LAG_RAD` | 9° | Slow the phase when the nose trails the sweep by more than this angle. A smaller threshold lets a loaded robot catch up earlier. Compare sideways distance per second and peak heading error. |
| `CRAB_YAW_LEAD_S` | 0.070 s | Anticipates braking at the extremes. Increase slightly for consistently late braking, reduce if the nose turns back too early. Retest both sides. |
| `CRAB_HEADING_KP` | 3.8 per second | Increase slightly for a persistent lag at an attainable rate. Decrease for hunting around the goal. |
| `CRAB_HEADING_KD` | 0.25 | Damps yaw-rate error. Reduce for noisy corrections. Increase only if it improves overshoot without chatter. |
| `CRAB_DRIFT_KP` | 1.9 per second | With left Y centred, corrects fore/aft drift. Check rollout and slip first. Compare phase-matched passes, reduce for fore/aft surging. Deliberate left Y disables drift correction. |

## Timing, faults and final checks

| Setting or symptom | Check |
| --- | --- |
| `LOOP_MS = 10`, `TELEMETRY_MS = 100` | Inspect the loop interval and CSV gaps. Disable tuning logs when done. Avoid extra hub reads and expensive display work in the fast loop. |
| `MAX_RAMP_DT_S = 0.050`, `LOOP_GAP_S = 0.25` | Long samples get a bounded ramp and software integral step. Invalid intervals or gaps above the watchdog threshold stop the drive. Centre both sticks and investigate repeated gaps. |
| `FAULT_TIME_S = 0.55`, `FAULT_MIN_TICKS = 10`, `FAULT_MIN_RATIO = 0.10` | A signed speed below 10% of the previous nonzero motor command for both the time and expected-count thresholds triggers a fault. Inspect jammed chains, polarity, plugs, battery and measured data before considering threshold changes. Avoid deliberate stalls. |
| “did not slow before reversal” | The chain failed to slow to `BRAKE_PROGRESS_RATIO = 0.50` of the last checkpoint within `FAULT_TIME_S` while above the reversal threshold. Halving its speed restarts the timer. Inspect brake response, direction, external pushing and the selected speed. Check the trace before changing the ratio. |
| `DRIVE STOPPED` or wrong direction | Press STOP, power down, inspect the named motor and hardware, then reinitialize. See [fault messages](doc/drive.md#if-motion-stops). |
| Speeds agree but robot pulls or crab drifts | Check all six wheels, loose wheel hubs, tension, load distribution and tyre slip. A rear motor encoder can still read normal speed with a broken chain. |

- [ ] Verify neutral arming, B, mode conflicts, Driver Station STOP and restart. Test loss and reconnection of gamepad 1 with all wheels clear and stationary.
- [ ] Confirm full straight, reverse, gentle and tight turns, LT/LB/RB, shifts during motion, A and L3 in both directions. Recheck with the most demanding match load.
- [ ] Save the best repeatable configuration and record its limits. Set `LOG_TUNING = false`. Check the intended starting gear, button layout, selected build, motor mode and active gains on the final installation.
- [ ] Run `./tools/test-drive.sh`, `./gradlew :TeamCode:assembleDebug` and `./tools/test-drive.sh --sdk`. These verify the code and simulated ports. Repeat affected physical tests after installation.

## Test log

Copy this block for each session. Store actual numbers with the code revision used. Leave unmeasured items open.

```text
Date / driver / code revision / build ___________________________
Tile surface / payload / mechanism position ____________________
Battery voltage at rest / under load ___________________________
External ratio / sprocket teeth / turns counted ________________
Left and right counts over five turns __________________________
Wheelbase / rear-to-middle / track / outside dimensions (mm) ___
Left and right rollout distances / turns / scales ______________
Mass (kg) / CG forward, right, height (mm) / method ____________
IMU sign and source / encoder turn check _______________________
VELOCITY_MODE / SDK motor mode ________________________________
L PIDF algorithm and P I D F __________________________________
R PIDF algorithm and P I D F __________________________________
Software I limit / I zone / D filter / matching tolerance ______
Acceleration / brake feedforward (s) and ramp limits ____________
Time to 90% speed / stopping distance / peak heading error ______
Straight and turning speed / % retained / turn radius ___________
L/R measured speed, power and % of samples at FULL ______________
Yaw P I D / crab settings _______________________________________
Maximum acceptable stop / corner clearance / speed error _______
```

| Trial | One change | Gear, A, input | Target / measured | Overshoot / settling | Worst stop or sweep | Keep or revert |
| --- | --- | --- | --- | --- | --- | --- |
| Baseline | Original settings | | | | | |
| 1 | | | | | | |
| 2 | | | | | | |

For crab trials also record cycles, sideways travel, maximum fore/aft excursion, peak heading error, steering zero before and after the turn, and the minimum clearance of the outermost part.
