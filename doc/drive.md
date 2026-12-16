# Pollen Crusader drive guide

Use the [quick start and control table](../README.md) at the Driver Station. Use [TODO.md](../TODO.md) to record the remaining hardware checks. The [TeamCode source map](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/readme.md) lists the Java files. The [original request and updates](drive-prompt.md) record the hardware changes.

## Current wheel layout

Each rear motor has one encoder and drives three wheels on the same side. The middle tyres resist sideways motion. The rollers on the four end wheels let the nose and tail slide sideways in opposite directions during a spin.

```text
                  FRONT
           left           right
           omni            omni
             |               |
         traction         traction   <- turning axle
             |               |
           omni            omni
         motor 02        motor 03    <- encoders
                  REAR
```

## Select the robot and driver

Every INIT starts with the main driver file. The first entry in `INIT_DRIVETRAINS` sets `DEFAULT_DRIVETRAIN` in [DriveConstants.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java). Connect gamepad 1, release the buttons and check **Hardware** and **Profile** on the Driver Station.

| Selection | Driven hardware | Turning behaviour |
| --- | --- | --- |
| **CHAIN_6WD** (default) | Rear left `CH_Motor_02` and rear right `CH_Motor_03` drive both chains | Each chain drives an omni, a thin traction wheel and another omni. The middle axle sets the turn centre. |
| **REAR_GRIP** | Same motors on the previous four-wheel chassis | Grip wheels set the turn centre on the rear axle. The front omnis roll freely and the nose swings out. |
| **FOUR_OMNI** (opt-in) | The rear pair plus front left `CH_Motor_00` and front right `CH_Motor_01` | Opposite side speeds request a spin about the chassis centre. Both axles can slide sideways. |

- Tap **X** during INIT to switch between `CHAIN_6WD` and `REAR_GRIP`. Both use only ports 02 and 03. Changing the model changes the geometry and limits. It cannot disengage a chain.
- To restore the older independent four-motor option, add `Drivetrain.FOUR_OMNI` to `INIT_DRIVETRAINS` and rebuild. Keep it off the list when front ports have other uses. A missing or duplicate device rejects the switch and leaves the previous selection active. A configured name alone cannot prove a motor or encoder is plugged in.
- Tap **Y** during INIT to switch between the main and practice profiles. Release the buttons between selections. Hardware and profile changes are independent and lock at START. Changing the compiled default changes the next INIT.
- Start with all wheels clear, both sticks centred and the practice profile. Check one side at a time at low speed. On the floor, leave space for both ends of the chassis to swing.
- Press **B** for an immediate zero-speed request. Release B and return both sticks to centre before resuming. Use the Driver Station STOP to end the OpMode.

## Edit the driver's controls

Open [drivers-wish.properties](../TeamCode/src/main/assets/drivers-wish.properties) for normal use or [drivers-wish.example.properties](../TeamCode/src/main/assets/drivers-wish.example.properties) for the practice test. Both ship inside the APK. Save, rebuild and deploy, then check the selected profile at INIT. No files need to be copied onto the hub separately.

| Setting | Accepted values and effect |
| --- | --- |
| `layout` | `ARCADE` uses axis 1 for forward and axis 2 for clockwise turn. `TANK` uses axis 1 for the left wheels and axis 2 for the right wheels. |
| `axis1`, `axis2` | Choose two distinct axes from `LEFT_X`, `LEFT_Y`, `RIGHT_X`, `RIGHT_Y`. A leading minus reverses the value. Stick up is negative on FTC gamepads. |
| `defaultTurn` | `AUTO` assists when the sticks are near a pivot. `ARC` keeps the continuous drive/turn mix. |
| `profile`, `hardware` | INIT-only selection buttons. |
| `startGear` | Starting speed range for this profile. Choose `SLOW`, `MEDIUM` or `HIGH`. |
| `gearDown`, `gearUp` | After START, tap to shift by one step. |
| `precision`, `stop` | Hold for fine control or a drive stop. The stop binding is required. |
| `ARC`, `CENTER`, `LEFT_SIDE`, `RIGHT_SIDE`, `FRONT_LEFT`, `FRONT_RIGHT`, `BACK_LEFT`, `BACK_RIGHT` | Each button overrides the default while held. Release to return to the default. |

Use `A`, `B`, `X`, `Y`, `DPAD_UP`, `DPAD_DOWN`, `DPAD_LEFT`, `DPAD_RIGHT`, `LEFT_BUMPER`, `RIGHT_BUMPER`, `LEFT_TRIGGER`, `RIGHT_TRIGGER`, `LEFT_STICK` or `RIGHT_STICK`. Stick buttons mean clicks. Triggers engage at `TRIGGER_THRESHOLD`. Use `NONE` to disable an optional button. Each button can have one INIT action and one driving action. Keep every setting, including disabled ones. Names are case-sensitive. Both files are checked at INIT.

To try conventional two-stick tank control at normal speed, change just these lines in the main file. The practice file has its own reduced wheel-speed cap.

```properties
layout=TANK
axis1=-LEFT_Y
axis2=-RIGHT_Y
defaultTurn=ARC
```

In tank mode, move the sticks equally for straight driving, move them in opposite directions to spin, or centre one stick to stop that side. The controller applies deadband and blends linear and cubic response before mixing the sticks. The practice wheel cap is 35% and precision multiplies the current cap by 36%.

## Shift gears

Both driver files start in **Medium**. After START, centre the sticks and release X and Y. Tap **X** to shift down or **Y** to shift up. You can shift while stationary, driving or turning. Holding a button gives one shift. Pressing both together leaves the gear unchanged. Release both before the next shift. Shifting past Slow or High keeps the current gear.

| Gear | Profile speed | Main straight target per side | Practice straight target per side |
| --- | ---: | ---: | ---: |
| Slow | 35% | 784 ticks/s | 274 ticks/s |
| Medium | 65% | 1,456 ticks/s | 510 ticks/s |
| High | 100% | 2,240 ticks/s | 784 ticks/s |

These are approximate full-stick targets with the current settings. High uses the full configured speed for the profile. The gear scales forward and turn requests before the motion limits and acceleration ramp. During a downshift the robot can briefly be above the new target as it slows. Hold precision to reduce the selected speed temporarily. The gear stays selected through neutral and B stops. Starting a new OpMode restores `startGear`.

Change the fractions in `DriveConstants.Gear` and the buttons in each driver file. The physical gearbox, 1:1 chains and encoder conversion stay the same in all three software gears.

## How pivots work

Manual pivot buttons select a point, but the steering input controls rotation. In arcade use right X. In tank use the difference between the two sticks. The common forward component is ignored during a manual pivot. Releasing the button restores the current stick mix, so centre the sticks first if you want to stop.

| Request | Six-wheel chain | Rear grip | Four powered omnis |
| --- | --- | --- | --- |
| `CENTER` | Equal and opposite chain speeds about the middle axle midpoint | Spin about rear axle midpoint | Spin about nominal frame centre |
| `LEFT_SIDE` or `RIGHT_SIDE` | Stop that chain and pivot about its middle tyre | Stop that rear wheel | Stop both wheels on that side |
| A specific corner | Use the middle tyre on that side. The display shows the resolved side. | Use the rear wheel on that side | Brake the selected corner. When both inner targets reach zero, let its same-side partner coast. |
| `ARC` | Continuous throttle and steering | Same | Same |

In both profiles, hold **LB** for the left middle tyre, **RB** for the right middle tyre or **LT** for a centre spin on `CHAIN_6WD`. For example, steer right in Main while holding **RB** to stop the right chain and drive the left chain forward. With **LB** held, steering right stops the left chain and reverses the right chain. With **LT** held, steering right drives the chains in opposite directions for a clockwise spin.

For corner requests, hold D-pad left or right for the front pair or **RT** for the rear right. The rear-left button is D-pad up in Main and **A** in Practice.

In **AUTO**, the controller compares forward speed with half the requested left/right speed difference. Near zero forward speed it chooses a centre spin. Near a stopped inner side it chooses that side as the pivot. Otherwise it keeps a continuous arc. Separate entry and exit bands reduce mode chatter. In four-omni precision driving, a low-speed side pivot favours the front corner when driving forward and the back corner in reverse. Hold the ARC key to bypass automatic selection.

**Physical limit.** All six wheels face forward. Each chain sets one longitudinal speed, including when that speed is zero. The end rollers move passively. They cannot command a strafe or anchor an individual corner. On a stationary chain the middle tyre can stay planted while the two end omnis roll sideways. Slip, tread loading and contact with the field affect the actual pivot. See [REV's omni wheel description](https://www.revrobotics.com/DUO-Omni-Wheels/) and [wheel kinematics in Modern Robotics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-2-omnidirectional-wheeled-mobile-robots-part-1-of-2/).

## Motor and frame data

The [REV HD Hex specifications](https://docs.revrobotics.com/duo-build/motion/motors/hd-hex-motor) give 28 counts per motor revolution and 6,000 RPM unloaded. The nominal two-stage motor assembly is 405 g. The [REV UltraPlanetary cartridge table](https://docs.revrobotics.com/rev-crossover-products/ultraplanetary/cartridge-details) gives the tooth ratios. Keep the fractions in code so rounding does not accumulate.

```text
motor turns per output turn   = (76 / 21) × (68 / 13) = 18.93040293
ticks per rear shaft turn     = 28 × gearbox ratio × external ratio
ticks per centre wheel turn   = ticks per rear shaft turn × centre chain ratio
                              = 530.05128 with both additional ratios at 1
ticks per metre               = ticks per centre wheel turn / (π × diameter × side scale)
                              ≈ 1874.67 at 90 mm with scale = 1
free ticks per second         = 28 × 6000 / 60 = 2800
usable ticks per second       = 2800 × 0.80 = 2240
```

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

Count `CENTRE_SHAFT_HOLE` from the rear. The middle location is an estimate. Track is the spacing between the two middle contact patches. The 35 mm offsets in the file give **318 mm as an estimate**. To calibrate a side, measure the distance rolled across several full centre tyre turns under load. Divide by the number of turns and by the nominal circumference. Enter the results in `LEFT_CHAIN_SCALE` and `RIGHT_CHAIN_SCALE`. The older builds have their own scales.

The centre of gravity is measured from the centre of the outer wheel contact rectangle at floor height. Positive axes point forward, right and up. The code combines the chassis and installed drive motors by mass. Both two-motor builds put the motor group at the rear. Include chains and extra wheels in the chassis mass. The four-motor build assumes a symmetric motor group. The rearward bias is known qualitatively. The mass, precise offsets and height are estimates.

If you weigh the **whole** robot, enter that mass and its measured centre in `CHASSIS_*` and set `EACH_MOTOR_KG` to zero to avoid counting the motors twice. With all contact points level, multiply each axle load by its signed distance from mid-frame, sum the three products and divide by total load. Include the middle axle load in the total even if its distance is zero. Use the same weighted average with left and right tread positions for lateral balance.

## Control loop

1. Read one bulk sample per hub. Each powered motor uses `DcMotorEx`, `RUN_USING_ENCODER` and signed `setVelocity(ticksPerSecond)`. The hub adjusts each port independently. FTC describes the [encoder modes and velocity control](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-motor-modes/tech-tip-motor-modes.html). Match the [encoder connector](https://ftc-docs.firstinspires.org/en/latest/control_hard_compon/rc_components/hub/ports/ch-ports.html) to the associated motor.
2. Convert measured speeds to metres per second. The chain build has one velocity reading per side. Only `FOUR_OMNI` averages two motor readings per side. The previous working OpMode's direction settings and negative SDK forward sign are applied once at the hardware boundary. Driver telemetry uses positive forward, positive clockwise.
3. With track `T`, forward speed `v` and yaw rate `w`, the ideal speeds are `left = v + w × T/2` and `right = v - w × T/2`. A right pivot uses `v = w × T/2`. A left pivot changes the sign of that offset. A centre spin uses `v = 0`.
4. Estimate clockwise yaw as `(left - right) / T`. With a verified IMU, the controller uses the negative of the FTC Z rate instead. It filters the measured rate, applies proportional and bounded integral correction, and differentiates the measurement to avoid a spike when the driver changes the target. The integral waits for the target to settle and resets on stops, reversals, large target changes and mode changes. There is no position hold at neutral.
5. Limit yaw using wheel speed, roller speed, measured forward speed and an estimated acceleration budget. The fastest roller travels sideways at `abs(w) × distance from the pivot axle to the farther end axle`. With a centred traction axle that distance is 144 mm, compared with 288 mm on `REAR_GRIP`. A centre axle offset increases the distance on one end.
6. Scale both sides together to preserve the turn shape. The controller checks centripetal acceleration at the loaded centre of gravity before and after the speed ramp. Static tipping limits use `gravity × margin × distance to the nearest support edge / height` along each axis. This assumes both end axles support the chassis. Check for rocking or wheel lift on the real frame. These estimates cannot guarantee traction or prevent a tip.
7. On `CHAIN_6WD`, limit acceleration from rest to `CHAIN_TAKEUP_ACCEL_MPS2` (1.5 m/s²) below `CHAIN_TAKEUP_MPS` (0.10 m/s). Interpolate both sides by the same fraction. Send a zero-speed target on a reversing side before taking up slack in the opposite direction. This controls the command, and the actual shaft can still be moving. Neutral, stop and faults bypass the ramp.
8. Convert each side speed to motor ticks/s using its own rollout. In High the main profile's ceilings are about 1.195 m/s straight ahead and 5.0 rad/s for a centre spin on `CHAIN_6WD`. The old rear-axle spin is limited to 2.95 rad/s. Actual performance depends on load, battery, chain condition and surface.

## Read the Driver Station

During INIT, check hardware, profile, encoder position, feedback source and geometry. Expect two motor rows on `CHAIN_6WD`, a 1.00:1 chain ratio and approximately 530.05 ticks per middle wheel turn. The pivot axle distance is measured from the rear axle. The displayed yaw ceiling is the physical model limit before practice, precision or motion limits. During driving the display refreshes about ten times per second while the drive targets a 15 ms loop.

| Display | Interpretation |
| --- | --- |
| Drive | Controller state, elapsed time and last loop interval |
| Gear | Selected gear, precision indication, combined percentage of full drive speed and wheel speed target cap |
| Driver | Selected build, stick layout, shaped throttle and steering |
| Pivot | Requested mode, effective mode and whether the controller is limiting or ramping |
| Yaw | Feasible goal, wheel command after feedback and ramping, measured rate in rad/s |
| LEFT_CHAIN and RIGHT_CHAIN | Target, measured and target minus measured in ticks/s, followed by cumulative signed rear encoder position in ticks. Only the four-motor build uses FLOAT for a corner assist. |

These **simulated steady commands** use the initial geometry and main profile after the ramp. Check signs before comparing magnitudes. With real feedback, the numbers can change.

| CHAIN_6WD request | Medium left / right (ticks/s) | High left / right (ticks/s) |
| --- | ---: | ---: |
| Full straight forward | +1456 / +1456 | +2240 / +2240 |
| Full clockwise centre spin | +969 / −969 | +1490 / −1490 |
| Full clockwise right pivot | +1456 / 0 | +2193 / 0 |
| Full clockwise left pivot | 0 / −1456 | 0 / −2193 |

### If motion stops

| Driver Station indication | Action |
| --- | --- |
| CENTRE_STICKS or READY | Return both sticks to neutral to arm. A held manual pivot also needs steering. |
| STOP_HELD, NO GAMEPAD or CONFLICT | Release stop, reconnect gamepad 1 or release simultaneous pivot buttons. Centre the sticks. |
| LOOP_GAP | A sample interval exceeded 250 ms or was invalid. Centre the sticks and investigate repeated delays. |
| Switch rejected | Verify the selected layout and missing or duplicate name. The last valid layout stays active. |
| DRIVE STOPPED | Stop and inspect the named motor, cable, calibration or driver file. Reinitialize after fixing the fault. See the Robot Controller log under `PollenDrive`. |

The encoder check trips if measured speed in the requested direction stays below 10% of the previous command for at least 0.55 s and the commands should have produced at least 10 counts during that time. The count threshold allows sparse pulses at very low speed. A jammed chain can cause the same symptom as a disconnected encoder. A loose or broken chain can let a rear motor spin normally while other wheels lose drive. Inspect the chains if the encoder speeds look right but the robot pulls to one side.

Java `try/catch` blocks add context to errors. The OpMode closes the hardware before reporting a fatal error, attempts to zero every mapped motor separately and restores the hub cache settings. The fault stays visible until STOP. An optional IMU failure falls back to encoder yaw.

## Tune in this order

1. Confirm hardware, wheel signs, counts, rollout, track and balance in [TODO.md](../TODO.md). Test the practice profile on a clear floor. Check each direction and every stop before increasing speed.
2. Choose a straight speed both motors can maintain on a partly discharged battery. If measured velocity consistently falls short, reduce `USABLE_RPM_FRACTION` or `MAX_WHEEL_MPS`. Investigate a large error on one chain mechanically first.
3. Leave `OVERRIDE_HUB_PIDF` off until you have measurements for the installed motors. Use [FTC's coefficient guide](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pid_coefficients/pid-coefficients.html) for the hub. If overriding, start with measured feedforward and small P. Add I only for sustained residual error and D only if useful. Keep a log of original gains and change one variable at a time.
4. The Control Hub IMU is enabled with the [FTC default device name](https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html) `imu`. The [REV mounting convention](https://docs.revrobotics.com/duo-control/sensors/i2c/imu/orientating-the-imu) uses the logo face and USB edge. The current settings assume logo **UP** and USB **LEFT** as viewed from the robot facing forward. At INIT, check **Hub mount** and **Feedback**. Gently turn the robot clockwise by hand and check for a positive IMU rate. If the display reports encoder fallback, check the device name and hub configuration. During driving, compare encoder yaw with the IMU reading. A consistent scale error can indicate an incorrect track or rollout. The IMU measures actual rotation but cannot locate the pivot.
5. Increase acceleration and turn limits gradually. Repeat the same left and right quarter-turns, rolling arcs and reversals. Record turn time, stopping error and chatter. Reduce yaw P or I for oscillation or overshoot. Reduce D or increase filtering for noisy readings. Keep the fastest repeatable setting that still stops where the driver intends.

## Repeat the checks

- `./tools/test-drive.sh` needs a JDK and a POSIX shell. It validates both actual driver files, then checks gear shifts, pivots, chain reversals, ramp limits, simulated motor lag, failed sensors, timing gaps and 30,000 changing samples per build. It accepts remapped controls.
- `./gradlew :TeamCode:assembleDebug` builds the Android app. Use the Gradle JDK from Android Studio and an installed Android SDK.
- `./tools/test-drive.sh --sdk` adds motor port tests after the first Android build. Set `ANDROID_HOME` if your SDK is outside `~/Android/Sdk`. The script reads the cached FTC libraries with `unzip` and uses in-memory motors to exercise name lookup, hardware switching, signed velocity, brake behaviour and cleanup after a failed write.

These checks do not drive a robot. Only testing the physical build can establish gains and speed limits for a particular surface.
