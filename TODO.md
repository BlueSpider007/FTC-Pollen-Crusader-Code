# Pollen Crusader commissioning checklist

Follow the [calibration and PID tutorial](CALIBRATION.md) for measurement procedures and the test log. Record measured values in [DriveConstants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java). Rebuild and deploy after changing the file. The [drive guide](doc/drive.md) has the equations, driver controls and troubleshooting steps.

## Commission the six-wheel chain drive

The team confirmed two rear motors, equal sprockets on all three axles, 90 mm thin traction wheels in the middle and 90 mm omnis at both ends. The axle ratios are 1:1. The checks below cover measurements and assembly details still needed.

- [x] The Control Hub configuration lists `CH_Motor_02` on port 2, `CH_Motor_03` on port 3 and the BHI260AP IMU as `imu`.
- [ ] Confirm the left and right **rear** motors and encoders are physically connected to ports 2 and 3 respectively. Leave the other four wheels out of the drive motor configuration.
- [ ] Check the centre wheel part number against REV-41-1354. Verify the middle tyres carry load on the tiles and all four omni roller sets move freely. Record any centre axle drop or offset and check that all six tread centres line up along their respective sides.
- [ ] Confirm `EXTERNAL_RATIO = 1.0` from gearbox output to rear shaft. Both motors now use two nominal 4:1 UltraPlanetary stages each. Check the 1:1 chains for binding, slack, misalignment and skipped teeth with power off.
- [ ] With all wheels supported clear, confirm **CHAIN_6WD** at INIT and look for about 366.73 ticks/rev. Keep hands away from chains and sprockets. Mark the wheels with power off and check the marks during low-speed tests. Five complete revolutions on one side should change its encoder by about 1,834 counts. Check all three wheels on that side rotate together.
- [ ] At START, centre both sticks to arm. Tap **X** to shift from Medium to Slow. Gently push the left stick forward, then centre it. With **RB** held, steer right to drive the left chain forward. With **LB** held, steer left to drive the right chain forward. Check forward rotation, measured speed sign, steering direction and **B** stop. Verify the Driver Station STOP ends the OpMode. Resolve any mismatch before floor tests.

## Replace the estimates

| What to record | Current assumption | Where to edit |
| --- | --- | --- |
| Distance between the middle tyre centres | 318 mm, based on a 248 mm crossmember and **estimated** 35 mm per side | `TRACTION_OFFSET_M = (measured track in metres - CROSS_CHANNEL_M) / 2` |
| Front to rear axle spacing | 288 mm from the fourth large holes on both ends of a 408 mm channel | `SIDE_CHANNEL_M`, `SHAFT_HOLE`, `WHEELBASE_M` |
| Rear to middle and middle to front axle spacing | 144 mm each, assumed hole 13 from the rear | `CENTRE_SHAFT_HOLE` or set `CENTRE_AXLE_FORWARD_M` directly for a custom mount |
| Loaded travel per centre wheel revolution, left and right | 282.74 mm at nominal diameter | `LEFT_CHAIN_SCALE` and `RIGHT_CHAIN_SCALE` |
| Track on `REAR_GRIP` if refitted | 318 mm, also estimated | `GRIP_OFFSET_M` |
| Loaded chassis with chains, excluding drive motor assemblies | 10 kg placeholder | `CHASSIS_KG` |
| Match-ready balance between rear and middle axles | Midpoint assumed, 72 mm behind mid-frame. Check **Loaded CG** at INIT against axle weights. | `LOADED_CG_FORWARD_M` in metres from mid-frame, negative towards rear |
| Chassis balance excluding those motors | 66 mm back as a fallback, centred left to right, 155 mm above the floor, all estimates | `CHASSIS_CG_*`. The forward component only applies with `LOADED_CG_FORWARD_M = Double.NaN`. |
| Installed motor mass and group balance point | Estimated 405 g each at the rear axle, centred across the frame | `EACH_MOTOR_KG`, `REAR_MOTORS_CG_FORWARD_M`, `MOTORS_CG_*` |
| Control Hub IMU | Enabled as `imu`, logo up and USB edge to the robot's left | `IMU_NAME`, `HUB_LOGO_FACING`, `HUB_USB_FACING`, `USE_IMU` |

- [ ] Measure with the battery and match mechanisms installed. Recheck the balance with mechanisms in their highest or furthest position. Use conservative limits for the least stable configuration.
- [ ] Confirm the left-facing ports are the USB ports. Check for **IMU** feedback at INIT and confirm that turning the robot right produces a positive yaw rate.

## Tune on the actual tiles

- [ ] Verify Medium at START, X for a downshift and Y for an upshift. Check one shift per tap through Slow, Medium, High and Max. Verify A for precision and B to stop in all four gears.
- [ ] [Test Max separately](CALIBRATION.md#testing-max). With sticks centred, tap Y twice from Medium. Check **MAX DIRECT**, immediate small speed changes, braking before reversals and a return to High with X. Watch for wheel lift, sliding or skipped teeth.
- [ ] Confirm INIT shows `SOFTWARE_PIDF`, `RUN_WITHOUT_ENCODER` and Java gains on both sides. Check signed velocity and power on the stand, including zero on B. Both encoder leads must stay connected.
- [ ] [Tune the two software velocity loops](CALIBRATION.md#software-velocity-pidf) on loaded tiles. Start in Slow with A. Check each side’s F, P, I and D at attainable speeds in both directions. Compare with `HUB_DEFAULT` under the same conditions. Restore the selected mode and yaw gains after isolated tests.
- [ ] Record loaded speed, steering and stopping distance at each gear on both a fresh and a partly discharged battery. High and Max use 2,800 ticks/s as a reference. Full software throttle on straights and rolling arcs can exceed it. Record the measured speed at **FULL** and how well the faster chain follows the slower one on straight runs and rolling turns. Check downshifts for surging.
- [ ] Test starts, reversals and downshifts with A during a crab pass. Check encoder speed through zero and the `CHAIN_REVERSAL_RATIO` brake hold. Confirm immediate zero power on a hard reversal and no re-engagement above `CHAIN_REVERSAL_MAX_MPS`. Adjust `CHAIN_TAKEUP_MPS` and `CHAIN_TAKEUP_ACCEL_MPS2` if the chains jerk or hesitate. Correct excessive slack or binding mechanically first.
- [ ] [Check launch, braking and high-speed steering](CALIBRATION.md#launches-stops-and-fast-turns) in both directions. Record time to 90% speed, distance to stop and speed retained in a turn. Confirm the outside chain can reach **FULL** and the driver can still make the corner. Verify the 10 ms loop target with logging off.
- [ ] Tune `SOFTWARE_ACCEL_FF_S` and `SOFTWARE_BRAKE_FF_S` after steady motor gains. Check for wheel lift, overshoot, skipping teeth and oscillation under load.
- [ ] Tune acceleration, braking, roller speed, yaw and lateral limits in small steps. Test slow arcs, reverse turns, centre spins with LT, side pivots with LB and RB, and transitions back to straight driving. Measure turn time and overshoot in both directions.
- [ ] In Slow on a clear floor, hold L3 and check [assisted crab mode](CONTROLS.md#assisted-crab-mode). Test half and full sideways stick each way. Check that the alternating arcs continue, measure net sideways progress and trace the outermost corners. Compare target and measured heading. Watch for the sweep slowing when heading trails by more than `CRAB_SWEEP_LAG_RAD`. Test forward and reverse diagonals. Repeat with A and gear shifts.
- [ ] While arcing, steer zero both ways with right stick X. Release the right stick and verify the new zero stays set. Centre both sticks while holding L3 and check that both chains stop. Release L3 and press again to capture the current facing direction. Check B and conflicting mode buttons stop the drive.
- [ ] Watch all six wheels during testing. The two rear encoders can report normal speeds even if a chain has jumped or come off.
- [ ] Check for wheel slip, roller chatter, unintended lift, false stall trips and overshoot. Record the velocity mode, L/R PIDF settings, yaw gains, arc settings and input preferences in the [test log](CALIBRATION.md#test-log). Disable `LOG_TUNING` after testing.
- [ ] After any changes, rerun `./tools/test-drive.sh`, rebuild the APK and repeat the affected hardware checks.
