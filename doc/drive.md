# Pollen Crusader drive guide

Use the [quick start](../README.md) and [full gamepad controls](../CONTROLS.md) at the Driver Station. Follow the [calibration and PID tutorial](../CALIBRATION.md) and record the remaining hardware checks in [TODO.md](../TODO.md). The [TeamCode source map](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/readme.md) lists the Java files. The [original request and updates](drive-prompt.md) record the hardware changes.

## Current wheel layout

Each rear motor has one encoder and drives three wheels on the same side. The middle tyres resist sideways motion. The rollers on the four end wheels let the nose and tail slide sideways in opposite directions during a spin.

```text
                  FRONT
           left           right
           omni            omni
             |               |
         traction         traction   <- turning axle
             |       ×       |       <- estimated loaded balance point
           omni            omni
         motor 02        motor 03    <- encoders
                  REAR
```

## Select the drivetrain

Connect gamepad 1, release the buttons and check **Hardware** on the Driver Station. The default in [DriveConstants.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java) is `CHAIN_6WD`. Both builds use rear left `CH_Motor_02` and rear right `CH_Motor_03`.

| Selection | Turning behaviour |
| --- | --- |
| **CHAIN_6WD** | Each chain drives an omni, a thin traction wheel and another omni. The middle axle sets the turn centre. |
| **REAR_GRIP** | Grip wheels set the turn centre on the rear axle. The front omnis roll freely and the nose swings out. |

- Tap **X** during INIT to switch between the builds. Choose the one that matches the physical robot. The choice sets geometry and speed limits. It cannot disengage a chain.
- Start with all wheels clear and both sticks centred. After START the hardware choice locks. Release X and Y, then tap **X** to shift down to Slow. Check each side at low speed. On the floor, leave space for both ends of the chassis to swing.
- Press **B** for an immediate zero-speed request. Release B and return both sticks to centre before resuming. Use the Driver Station STOP to end the OpMode.

## Edit the driver's controls

The Robot Controller loads one file, [drivers-wish.properties](../TeamCode/src/main/assets/drivers-wish.properties). The default layout is arcade. Save, rebuild and deploy after changing it. The APK includes the live file.

| Setting | Accepted values and effect |
| --- | --- |
| `layout` | `ARCADE` uses axis 1 for forward and axis 2 for clockwise turn. `TANK` uses axis 1 for the left wheels and axis 2 for the right wheels. |
| `axis1`, `axis2` | Choose two distinct axes from `LEFT_X`, `LEFT_Y`, `RIGHT_X`, `RIGHT_Y`. A leading minus reverses the value. Stick up is negative on FTC gamepads. |
| `defaultTurn` | `AUTO` assists when the sticks are near a pivot. `ARC` keeps the continuous drive/turn mix. |
| `hardware` | Switch the drivetrain during INIT. |
| `startGear` | Choose `SLOW`, `MEDIUM`, `HIGH` or `MAX`. |
| `gearDown`, `gearUp` | After START, tap to shift by one step. |
| `precision`, `stop` | Hold for fine control or a drive stop. The stop binding is required. |
| `ARC`, `CENTER`, `LEFT_SIDE`, `RIGHT_SIDE` | Each button overrides the default while held. Release to return to the default. |
| `CRAB` | Hold L3 (`LEFT_STICK`) for alternating arcs with left X. Left Y adds travel and right X rotates zero in either layout. |

Use `A`, `B`, `X`, `Y`, `DPAD_UP`, `DPAD_DOWN`, `DPAD_LEFT`, `DPAD_RIGHT`, `LEFT_BUMPER`, `RIGHT_BUMPER`, `LEFT_TRIGGER`, `RIGHT_TRIGGER`, `LEFT_STICK` or `RIGHT_STICK`. Stick buttons mean clicks. Triggers engage at `TRIGGER_THRESHOLD`. Use `NONE` to disable an optional button. Each button can have one INIT action and one driving action. Keep every setting, including disabled ones. Names are case-sensitive. The file is checked at INIT.

For conventional two-stick tank control, copy the settings from the [tank example](drivers-wish.example.properties) into the live file. The example stays in the documentation folder. Move both sticks equally for straight driving, move them in opposite directions to spin, or centre one stick to stop that side. The controller applies deadband and blends linear and cubic response before mixing the sticks.

## Shift gears

The default starting gear is **Medium**. Tap **X** to shift down or **Y** to shift up. You can shift while stationary, driving or turning. Holding a button gives one shift. Pressing both together leaves the gear unchanged. Release both before the next shift. Shifting past Slow or Max keeps the current gear.

| Gear | Share of free speed | Straight speed request | Straight target per side |
| --- | ---: | ---: | ---: |
| Slow | 35% | 0.76 m/s | 980 ticks/s |
| Medium | 65% | 1.40 m/s | 1,820 ticks/s |
| High | 100% | 2.16 m/s | 2,800 ticks/s |
| Max | 100% direct | 2.16 m/s | 2,800 ticks/s |

These are approximate full-stick targets with the current settings. Slow through High scale forward and turn requests before the motion limits and acceleration ramp. During a downshift the robot can briefly be above the new target as it slows. Hold **A** for precision to use 36% of the selected speed. The gear stays selected through neutral and B stops. Starting a new OpMode restores `startGear`.

The enum order in `DriveConstants.Gear` sets the shift order. Edit the Slow and Medium fractions there and the buttons in the live file. The physical gearbox, 1:1 chains and encoder conversion stay the same in all four gears.

## Max gear

From Medium, tap **Y** twice with a release in between. **MAX DIRECT** appears on the Driver Station. Tap **X** once for High. Centre the sticks before first selecting Max because the current input applies immediately. See [testing Max](../CALIBRATION.md#testing-max).

Max sends the mixed wheel requests directly to the selected velocity controller. It bypasses the acceleration and deceleration ramps, chain take-up, balance, lateral acceleration, roller speed and yaw caps. The controller clears ramp feedforward in Max. It restores the normal turn limits and ramps when you shift down.

- In arcade, the starting mix is `left = drive + turn` and `right = drive − turn`. In tank, each stick sets its own side. If either magnitude exceeds one, the controller divides both by the larger magnitude. AUTO pivot selection, yaw correction and A precision still apply.
- At full LT spin, both chains can run at full speed in opposite directions. The nominal yaw request is `2 × wheel speed / track`, about 13.58 rad/s with this geometry. A manual side pivot uses the full moving side and a stopped side. Actual yaw depends on load and grip.
- At full wheel demand with software PIDF and A released, the controller can raise both goals above nominal in proportion to measured speed. It uses the smaller measured-to-requested ratio of the moving wheels and adds a small lead based on `SOFTWARE_MATCH_TOLERANCE_MPS`. A stationary pivot side stays at zero.
- L3 starts the repeating arc immediately and retains the sweep geometry, steering and heading tracking. The chain brake before reversing, encoder checks, B, gamepad and timing stops stay active. Motor power stays within ±1. The `limited` flag in Max can still indicate wheel normalization, output saturation, speed matching or a reversal hold.

## Fast rolling turns

In Slow through High, use the right stick for a fast arc at full throttle. Ease the throttle to turn more tightly. The outside chain can keep its full speed. The inside chain supplies the speed difference for steering. Hold D-pad down if you want to avoid AUTO snapping to a pivot at a lower throttle.

In an arcade arc, the controller maps the full steering range to the yaw rate available at the current speed. It limits yaw using the measured speed and the estimated speed of the loaded centre of gravity. After yaw feedback it fits the largest requested forward speed that leaves enough wheel speed to turn.

```text
differential = corrected yaw × track / 2
forward room = max(0, selected speed − abs(differential))
forward      = clamp(driver speed, −forward room, +forward room)
left         = forward + differential
right        = forward − differential
```

For example, at nominal High speed with a 318 mm track and 1.62 rad/s clockwise yaw, the plan asks the left chain for about 2.16 m/s and the right for 1.64 m/s. If the left chain tops out at 1.94 m/s, software feedback can reduce the right goal to about 1.42 m/s. The resulting average is about 1.68 m/s. The [field test](../CALIBRATION.md#launches-stops-and-fast-turns) checks both speed retained and corner radius.

## How pivots work

Hold one pivot button and steer to choose the direction and speed of rotation. In arcade use the horizontal axis of the right stick. In tank use the difference between the two sticks. The controller ignores the common forward component during a manual pivot. Releasing the button restores the current stick mix, so centre the sticks first if you want to stop.

| Control | Request | Six-wheel chain | Rear grip |
| --- | --- | --- | --- |
| LT | `CENTER` | Spin about the middle axle midpoint | Spin about the rear axle midpoint |
| LB | `LEFT_SIDE` | Stop the left chain and pivot about the left middle tyre | Stop the left rear wheel |
| RB | `RIGHT_SIDE` | Stop the right chain and pivot about the right middle tyre | Stop the right rear wheel |
| D-pad down | `ARC` | Continuous throttle and steering | Same |

For example, steer right while holding **RB** to stop the right chain and drive the left chain forward. With **LB** held, steering right stops the left chain and reverses the right chain. With **LT** held, steering right drives the chains in opposite directions for a clockwise spin.

In **AUTO**, the controller compares forward speed with half the requested left/right speed difference. Near zero forward speed it chooses a centre spin. Near a stopped inner side it chooses that side as the pivot. Otherwise it keeps a continuous arc. Separate entry and exit bands reduce mode chatter. Hold D-pad down to bypass automatic selection.

**Physical limit.** All six wheels face forward. Each chain sets one longitudinal speed, including when that speed is zero. The end rollers move passively. They cannot command a strafe or anchor an individual corner. On a stationary chain the middle tyre can stay planted while the two end omnis roll sideways. Slip, tread loading and contact with the field affect the actual pivot. See [REV's omni wheel description](https://www.revrobotics.com/DUO-Omni-Wheels/) and [wheel kinematics in Modern Robotics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-2-omnidirectional-wheeled-mobile-robots-part-1-of-2/).

## Assisted crab mode

Hold **L3** to take the current heading as zero. Left X requests sideways travel. Right X rotates zero while the pattern runs. Releasing the right stick leaves zero where you steered it. Both layouts use the same [crab controls](../CONTROLS.md#assisted-crab-mode).

[CrabDrive.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/CrabDrive.java) combines two movements. For right travel the nose swings right during a forward pass and left during the reverse pass. Over a cycle the two sideways components add. The fore/aft components approximately cancel. Left travel mirrors the pattern. Full sideways stick repeats the cycle continuously.

For a fixed zero and pure horizontal input, let `u` be the square root of the absolute shaped sideways command, `g` the square root of the gear and precision scale, and `p` the phase of the cycle.

```text
swing              = 45° × u
half stroke        = 90 mm × u × g
heading goal       = zero + sign(left X) × swing × sin(p)
fore/aft goal      = -half stroke × cos(p) after the first pass
nominal phase rate = 2π × g / 1.70 seconds
```

From rest at zero heading, the first pass starts halfway through the stroke and travels half as far. When resuming with L3 still held, the controller rejoins at the current nose angle. A direct left/right reversal switches the phase by half a cycle to keep the heading continuous at equal stick magnitude. Steering takes part of the yaw budget, so the phase can advance more slowly. The cycle ramps up over 0.12 s in Slow through High. Max starts immediately. If the previous heading error trails the sweep by more than 9°, the phase rate scales by `9° / lag`. This slows rotation and travel together until the nose catches up. Right X can steer zero at up to 120°/s in High before the steering and tracking limits. The yaw command anticipates changes in angular speed and corrects heading and rate errors. The common chassis yaw controller, acceleration limits and chain reversal rules still apply. The actual heading can overshoot the goal.

With left Y centred, the controller estimates fore/aft travel by projecting measured wheel speed onto the steered reference. It bounds that estimate to twice the current half stroke and corrects drift towards the planned path. Centring left X resets this estimate. Intentional left Y travel disables that correction and adds a forward or reverse component. The estimate cannot measure sideways displacement. Verify the [swept area and progress on tiles](../CALIBRATION.md#crab-walk-and-clearance).

The IMU supplies heading changes across the ±180° wrap. Losing it switches to integrated encoder yaw from the last known heading. Wheel slip can make this drift. Centre both sticks to brake without a return turn. Holding L3 keeps the steered zero even while stopped. Release L3 to restore ordinary steering. A fresh press sets a new reference.

## Motor and frame data

The [REV HD Hex specifications](https://docs.revrobotics.com/duo-build/motion/motors/hd-hex-motor) give 28 counts per motor revolution and 6,000 RPM unloaded. The code estimates 405 g per installed motor assembly. Weigh the actual two-cartridge units for the balance model. Each motor now has two nominal 4:1 cartridges. The [REV UltraPlanetary cartridge table](https://docs.revrobotics.com/rev-crossover-products/ultraplanetary/cartridge-details) gives the actual ratio of 76:21 for each REV-41-1602 cartridge. Keep the fractions in code so rounding does not accumulate.

```text
motor turns per output turn   = (76 / 21) × (76 / 21) ≈ 13.09750567
ticks per rear shaft turn     = 28 × gearbox ratio × external ratio
ticks per centre wheel turn   = ticks per rear shaft turn × centre chain ratio
                              ≈ 366.73016 with both additional ratios at 1
ticks per metre               = ticks per centre wheel turn / (π × diameter × side scale)
                              ≈ 1297.04 at 90 mm with scale = 1
free ticks per second         = 28 × 6000 / 60 = 2800
High nominal speed            = min(2800 / ticks per metre for each side)
                              ≈ 2.159 m/s at nominal rollout
High nominal motor target     = 2800 ticks/s on both sides at nominal rollout
```

High and Max use the full nominal free speed as a reference. If the measured left and right rollout differ, the side needing more counts per metre sets the shared reference. The other side receives the corresponding lower ticks/s target for the same ground speed. Load, battery voltage and grip determine what the robot can actually sustain.

**Full throttle** in `SOFTWARE_PIDF` uses the available speed beyond the nominal reference in High with A released and full forward or reverse. It applies on straights and rolling arcs. When both sides approach their nominal targets, the controller looks at how much faster each chain is moving than its target. It takes the smaller signed difference, adds one acceleration step and, if positive, increases both targets by that amount before ramping. This keeps the planned yaw correction while allowing full power above the nominal rating. A lower gear, partial throttle or precision returns to the ordinary ramp. Hub modes use the nominal targets.

`EXTERNAL_RATIO` is gearbox output turns per rear shaft turn, assumed 1.0. `CHAIN_CENTRE_RATIO` and `CHAIN_FRONT_RATIO` are rear shaft turns per revolution of the named wheel. For one stage use driven teeth divided by driving teeth. The team confirmed all sprockets are equal, so both chain ratios are 1.0. Three wheels on one side travel the same distance together. The count per metre stays the same as for one wheel. See [REV's sprocket ratios](https://docs.revrobotics.com/duo-build/motion/sprockets-and-chain) and [encoder conversion guide](https://docs.revrobotics.com/duo-control/hello-robot-java/part-3/autonomous-navigation-onbot/converting-encoder-ticks-to-a-distance).

The centre and front wheels must cover the same distance as the rear omni for each rear shaft turn. INIT checks the nominal diameter divided by axle ratio against the rear diameter. A difference above `CHAIN_ROLLOUT_TOLERANCE` (1% by default) stops initialization. Only the motor shafts have sensors. A PID gain cannot correct mismatched sprockets on a linked side.

The reported thin 90 mm centre tyre matches the dimensions of the [REV DUO Traction Wheel](https://www.revrobotics.com/DUO-Traction-Wheels/) (15 mm wide, likely REV-41-1354). The older [REV 90 mm Grip Wheel](https://www.revrobotics.com/rev-41-1267/) is 25 mm wide. Measure the installed tread centres because spacers can change the track.

The [FTC starter kit](https://www.revrobotics.com/rev-45-3529/) includes 90 mm omnis, 408 mm side channels and 248 mm cross channels. The [REV-41-1762 channel CAD](https://www.revrobotics.com/45mm-x-15mm-c-channels/) has 25 large bearing holes, with the first centre 12 mm from the end. [REV's motion pattern](https://docs.revrobotics.com/duo-build/structure/intro) spaces the 9 mm seats 16 mm apart.

```text
shaft inset at hole 4 = 12 + (4 - 1) × 16 = 60 mm
wheelbase             = 408 - 2 × 60 = 288 mm
rear to centre axle   = (13 - 4) × 16 = 144 mm if the middle shaft uses hole 13
driven track          = 248 + 2 × measured wheel offset
```

Count `CENTRE_SHAFT_HOLE` from the rear. The middle location is an estimate. Track is the spacing between the two middle contact patches. The 35 mm offsets in the file give **318 mm as an estimate**. To calibrate a side, measure the distance rolled across several full centre tyre turns under load. Divide by the number of turns and by the nominal circumference. Enter the results in `LEFT_CHAIN_SCALE` and `RIGHT_CHAIN_SCALE`. The rear grip build has its own scales.

The centre of gravity is measured from the centre of the outer wheel contact rectangle at floor height. Positive axes point forward, right and up. The team placed the loaded centre between the rear and middle axles. `LOADED_CG_FORWARD_M` defaults to their midpoint, **72 mm behind mid-frame** at the current axle spacing. Its value describes the complete robot, including both rear motors. Replace this estimate with the measured signed position. The controller combines chassis and motor masses for height and lateral position. Use `LOADED_CG_FORWARD_M = Double.NaN` to also calculate the forward position from the component masses. Include chains and extra wheels in the chassis mass when using separate motor data.

If you weigh the **whole** robot, enter its forward coordinate in `LOADED_CG_FORWARD_M`, mass, height and lateral position in `CHASSIS_*` and set `EACH_MOTOR_KG` to zero to avoid counting the motors twice. With all contact points level, multiply each axle load by its signed distance from mid-frame, sum the three products and divide by total load. Include the middle axle load in the total even if its distance is zero. Use the same weighted average with left and right tread positions for lateral balance.

## Motor control modes

`VELOCITY_MODE` in [DriveConstants.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java) selects the controller at build time. The same choice applies to both chassis configurations.

- **`SOFTWARE_PIDF` is selected.** The hub runs in `RUN_WITHOUT_ENCODER`. Java reads signed `getVelocity()` on each rear motor, evaluates its own [velocity PIDF loop](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/VelocityPidf.java) and writes `setPower()` every cycle. Left and right have independent gains, integral and filter state. Even the stop path uses only power commands in this mode.
- **`HUB_DEFAULT`** uses `RUN_USING_ENCODER` and `setVelocity(ticksPerSecond)`. The hub controls the two ports using their existing gains.
- **`HUB_PIDF`** also uses `RUN_USING_ENCODER` and `setVelocity()`. It writes one set of REV gains to both ports during setup.

All three choices need both encoders. The hub and Java gain units differ. See the [velocity PIDF tutorial](../CALIBRATION.md#motor-velocity-pidf) and FTC’s [motor mode guide](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-motor-modes/tech-tip-motor-modes.html).

## Control loop

Steps 5–7 describe the motion limits for Slow through High. [Max](#max-gear) uses the direct wheel mix in their place.

1. Read velocity and position from one bulk sample per hub. Match the [encoder connector](https://ftc-docs.firstinspires.org/en/latest/control_hard_compon/rc_components/hub/ports/ch-ports.html) to the associated motor.
2. Convert measured speeds to metres per second. Each build has one velocity reading per side. The previous working OpMode's direction settings and negative SDK forward sign are applied once at the hardware boundary. Driver telemetry uses positive forward, positive clockwise.
3. With track `T`, forward speed `v` and yaw rate `w`, the ideal speeds are `left = v + w × T/2` and `right = v - w × T/2`. A right pivot uses `v = w × T/2`. A left pivot changes the sign of that offset. A centre spin uses `v = 0`.
4. Estimate clockwise yaw as `(left - right) / T`. With a verified IMU, the controller uses the negative of the FTC Z rate instead. It filters the measured rate, applies proportional and bounded integral correction, and differentiates the measurement to avoid a spike when the driver changes the target. The integral waits for the target to settle and resets on stops, reversals, large target changes and mode changes. There is no position hold at neutral.
5. Limit yaw using wheel speed, roller speed, measured forward speed and an estimated acceleration budget. The fastest roller travels sideways at `abs(w) × distance from the pivot axle to the farther end axle`. With a centred traction axle that distance is 144 mm, compared with 288 mm on `REAR_GRIP`. A centre axle offset increases the distance on one end.
6. Give [rolling turns](#fast-rolling-turns) room for steering while keeping throttle. Scale both sides together for pivots, a stationary tank stick and crab arcs so their geometry stays intact. Check acceleration at the loaded centre of gravity before and after ramping. With speed `v` at the pivot axle and yaw `w`, the steady-turn estimate is `abs(w) × hypot(v − w × cgRight, w × (cgForward − pivotForward))`. The limit is the smaller of 3.5 m/s² and the lateral static estimate.
7. Choose a ramp rate per moving side, up to 7.5 m/s² for acceleration and 10 m/s² for slowing. On `CHAIN_6WD`, take up slack at up to 3.5 m/s² below 0.070 m/s. Interpolate both sides by the same fraction. The static acceleration estimate is `gravity × margin × distance to the loaded edge / height`. Use the rear edge for positive acceleration and the front edge for negative acceleration. Apply it to translation at the axle midpoint so a centre spin can accelerate both sides in opposite directions. In software mode, the planner can catch up to speed the encoders already report. The model assumes both end axles can support the machine. Check for rocking and lift under load.
8. Send zero on the first update that requests a stopped or reversing side. A reversing chain keeps braking while its opposing speed exceeds `min(CHAIN_REVERSAL_MAX_MPS, max(CHAIN_TAKEUP_MPS, CHAIN_REVERSAL_RATIO × abs(request)))`. For a strong straight reversal wait for both chains, even if one slows earlier. A chain above the threshold that fails to halve its speed within `FAULT_TIME_S` triggers a stop. Neutral, B and faults bypass the ramp.
9. Convert each side speed to motor ticks/s using its own rollout. In High and Max the nominal straight request is 2.16 m/s. In High, centre spins on `CHAIN_6WD` can request about 5.90 rad/s with the estimated 144 mm roller arm. The longer roller arm on `REAR_GRIP` limits spins to 2.95 rad/s.
10. In software mode, check the last motor outputs once both encoders confirm motion in the requested common direction. If a motor has reached full power and falls short, subtract its shortfall in m/s from the opposite side’s speed magnitude, stopping at zero. The reduction grows at up to `SOFTWARE_MATCH_RATE_MPS2` and clears when no longer needed. This setting only smooths the correction for unequal motor loads. This keeps a late encoder sample from cutting the other chain’s power abruptly. If both sides are at full power, only compensate when the shortfalls differ by more than `SOFTWARE_MATCH_TOLERANCE_MPS`. Matched motors can stay at full power together. The adjustment leaves spins and stopped-side pivots unchanged.
11. Each software loop uses speed feedforward and, during a ramp, temporary acceleration or braking effort. When the final goal is trimmed, it retains the original speed feedforward only within the available integral range. P acts on the final speed error. I builds near the goal and can unwind through saturation. D uses filtered measured acceleration. It limits the result to the requested direction and at most 100% power. A zero goal clears all stored effort. The telemetry, log and encoder watchdog use each motor’s final velocity goal. The chassis ramp keeps its own plan so a power shortfall cannot become an unintended steering command on the next sample.

## Read the Driver Station

During INIT, check hardware, controls, encoder position, feedback source and geometry. Check **Motor mode** against the selected velocity controller. L PIDF and R PIDF show the Java coefficients in software mode, or the algorithm and P, I, D, F read back from each hub port when available. Expect two motor rows on `CHAIN_6WD`, a 1.00:1 chain ratio and approximately 366.73 ticks per middle wheel turn. The pivot axle distance is measured from the rear axle. **Loaded CG** gives the modelled forward, right and height coordinates in millimetres from mid-frame at floor level. The displayed yaw rate is the nominal centre spin request for the starting gear before precision and feedback. During driving the display refreshes about ten times per second while the drive targets a 10 ms loop.

| Display | Interpretation |
| --- | --- |
| Drive | Controller state, limiting or ramping, elapsed time and last loop interval |
| Gear | Selected gear, precision indication, combined percentage and nominal full-stick speed |
| Driver | Selected build, stick layout, shaped throttle and steering |
| Pivot | Requested and effective mode outside crab |
| Crab | Shaped sideways command, steered zero in degrees and phase of the repeating arc |
| Arc | In ARC, the yaw limit or Max full-mix reference and estimated lateral acceleration at the pivot axle. In pure sideways crab, estimated fore/aft displacement of the axle midpoint in mm. |
| Heading deg | Moving goal, actual angle and wrapped error relative to the direction at L3 engagement |
| Speed / Encoder yaw | Measured forward speed, feedback source, velocity mode and encoder yaw for comparison when the IMU is active |
| Power | Signed motor commands in software mode. FULL marks ±1 on the corresponding side. |
| Yaw | Feasible goal, chassis command after feedback and ramping but before motor compensation, measured rate in rad/s |
| LEFT_CHAIN and RIGHT_CHAIN | Target, measured and target minus measured in ticks/s, followed by cumulative signed rear encoder position in ticks. |

Check the signs on both chains first. For approximate straight-line targets, see [Shift gears](#shift-gears). These directions assume the controls are held until the ramp settles.

| CHAIN_6WD request | Left chain | Right chain |
| --- | --- | --- |
| Straight forward | Forward (+) | Forward (+) |
| Clockwise centre spin | Forward (+) | Reverse (−) |
| Clockwise right pivot | Forward (+) | Stopped |
| Clockwise left pivot | Stopped | Reverse (−) |

### If motion stops

| Driver Station indication | Action |
| --- | --- |
| CENTRE_STICKS or READY | Return both sticks to neutral to arm. A held manual pivot also needs steering. |
| STOP_HELD, NO GAMEPAD or CONFLICT | Release stop, reconnect gamepad 1 or release conflicting mode buttons. Centre the sticks. |
| LOOP_GAP | A sample interval exceeded 250 ms or was invalid. Centre the sticks and investigate repeated delays. |
| Switch rejected | Verify the selected layout and missing or duplicate name. The last valid layout stays active. |
| DRIVE STOPPED | Stop and inspect the named motor, cable, calibration or driver file. Reinitialize after fixing the fault. See the Robot Controller log under `PollenDrive`. |

The encoder check trips if measured speed in the requested direction stays below 10% of the previous command for at least 0.55 s and the commands should have produced at least 10 counts during that time. The count threshold allows sparse pulses at very low speed. A jammed chain can cause the same symptom as a disconnected encoder. A loose or broken chain can let a rear motor spin normally while other wheels lose drive. Inspect the chains if the encoder speeds look right but the robot pulls to one side.

Java `try/catch` blocks add context to errors. The OpMode closes the hardware before reporting a fatal error, attempts to zero every mapped motor separately and restores the hub cache settings. The fault stays visible until STOP. An optional IMU failure falls back to encoder yaw.

## Tune in this order

Use [CALIBRATION.md](../CALIBRATION.md) for a step-by-step PIDF and yaw tuning procedure, controls for repeatable test runs, optional CSV logging and a results sheet. The [offline viewer](../tools/drive-trace.html) plots the logs and computes interval errors.

1. Confirm hardware, wheel signs, counts, rollout, track and balance in [TODO.md](../TODO.md). Test in Slow on a clear floor. Check each direction and every stop before increasing speed.
2. Record attainable steady speeds, left and right power, speed errors and stopping distance. Check mechanical drag and rollout first. Compare fresh and partly discharged batteries under the same payload. Reaching full output leaves no extra power for feedback.
3. [Tune the software velocity loops](../CALIBRATION.md#software-velocity-pidf) at moderate speeds. Fit feedforward separately for each side, then P, I for persistent error and D only if useful. For a hub comparison, follow the [hub procedure](../CALIBRATION.md#hub-velocity-pidf). Repeat straight, reverse, gentle turn and downshift tests in the intended mode.
4. The Control Hub IMU is enabled with the [FTC default device name](https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html) `imu`. The [REV mounting convention](https://docs.revrobotics.com/duo-control/sensors/i2c/imu/orientating-the-imu) uses the logo face and USB edge. The current settings assume logo **UP** and USB **LEFT** as viewed from the robot facing forward. At INIT, check **Hub mount** and **Feedback**. Gently turn the robot clockwise by hand and check for a positive IMU rate. If the display reports encoder fallback, check the device name and hub configuration. During driving, compare encoder yaw with the IMU reading. A consistent scale error can indicate an incorrect track or rollout. The IMU measures actual rotation but cannot locate the pivot.
5. Increase acceleration and turn limits gradually. Repeat the same left and right quarter-turns, rolling arcs and reversals. Record turn time, stopping error and chatter. Reduce yaw P or I for oscillation or overshoot. Reduce D or increase filtering for noisy readings. Keep the fastest repeatable setting that still stops where the driver intends.

## Repeat the checks

- `./tools/test-drive.sh` needs a JDK and a POSIX shell. It validates the controls file, then checks gear shifts, pivots, chain reversals, ramp limits, software velocity tracking under uneven load, full-power steering and direction switches with delayed encoder readings, first-update braking and unequal chain slowdown, four-cycle arc trajectories, steering zero, telemetry rows, failed sensors, timing gaps and 30,000 changing samples per build. It accepts remapped controls.
- `./gradlew :TeamCode:assembleDebug` builds the Android app. Use the Gradle JDK from Android Studio and an installed Android SDK.
- `./tools/test-drive.sh --sdk` adds motor port tests after the first Android build. Set `ANDROID_HOME` if your SDK is outside `~/Android/Sdk`. The script reads the cached FTC libraries with `unzip` and uses in-memory motors to exercise name lookup, hardware switching, signed velocity and power, all three motor modes, PIDF readback, simulated IMU signs, brake behaviour and cleanup after a failed write.

These checks do not drive a robot. Only testing the physical build can establish gains and speed limits for a particular surface.
