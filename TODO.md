# Pollen Crusader commissioning checklist

Record measured values in [DriveConstants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriveConstants.java). Rebuild and deploy after changing the file. The [drive guide](doc/drive.md) has the equations, driver profiles and troubleshooting steps.

## Commission the six-wheel chain drive

The team confirmed two rear motors, equal sprockets on all three axles, 90 mm thin traction wheels in the middle and 90 mm omnis at both ends. The axle ratios are 1:1. The checks below cover measurements and assembly details still needed.

- [x] The Control Hub configuration lists `CH_Motor_02` on port 2, `CH_Motor_03` on port 3 and the BHI260AP IMU as `imu`.
- [ ] Confirm the left and right **rear** motors and encoders are physically connected to ports 2 and 3 respectively. Leave the other four wheels out of the drive motor configuration.
- [ ] Check the centre wheel part number against REV-41-1354. Verify the middle tyres carry load on the tiles and all four omni roller sets move freely. Record any centre axle drop or offset and check that all six tread centres line up along their respective sides.
- [ ] Confirm `EXTERNAL_RATIO = 1.0` from gearbox output to rear shaft. Keep the two nominal 4 and 5 UltraPlanetary stages separate from the confirmed 1:1 chains. Check for binding, slack, misalignment and skipped teeth with power off.
- [ ] With all wheels supported clear, select **CHAIN_6WD** and **Practice TANK** at INIT. Keep hands away from chains and sprockets. Mark the wheels with power off and check the marks during low-speed tests. Five complete revolutions on one side should change its encoder by about 2,650 counts with the current gearing. Check all three wheels on that side rotate together.
- [ ] At START, release both sticks to arm. Gently move one stick at a time. Check forward rotation, measured speed sign, steering direction and **B** stop. Verify the Driver Station STOP ends the OpMode. Resolve any mismatch before floor tests.

## Replace the estimates

| What to record | Current assumption | Where to edit |
| --- | --- | --- |
| Distance between the middle tyre centres | 318 mm, based on a 248 mm crossmember and **estimated** 35 mm per side | `TRACTION_OFFSET_M = (measured track in metres - CROSS_CHANNEL_M) / 2` |
| Front to rear axle spacing | 288 mm from the fourth large holes on both ends of a 408 mm channel | `SIDE_CHANNEL_M`, `SHAFT_HOLE`, `WHEELBASE_M` |
| Rear to middle and middle to front axle spacing | 144 mm each, assumed hole 13 from the rear | `CENTRE_SHAFT_HOLE` or set `CENTRE_AXLE_FORWARD_M` directly for a custom mount |
| Loaded travel per centre wheel revolution, left and right | 282.74 mm at nominal diameter | `LEFT_CHAIN_SCALE` and `RIGHT_CHAIN_SCALE` |
| Track on older builds if refitted | 318 mm, also estimated | `GRIP_OFFSET_M` or `OMNI_OFFSET_M` |
| Loaded chassis with chains, excluding drive motor assemblies | 10 kg placeholder | `CHASSIS_KG` |
| Chassis balance point excluding those motors | 25 mm back, centred left to right, 155 mm above the floor, all estimates | `CHASSIS_CG_*` |
| Installed motor mass and group balance point | Two 405 g assemblies at the rear axle, centred across the frame | `EACH_MOTOR_KG`, `REAR_MOTORS_CG_FORWARD_M`, `MOTORS_CG_*` |
| Control Hub IMU | Enabled as `imu`, logo up and USB edge to the robot's left | `IMU_NAME`, `HUB_LOGO_FACING`, `HUB_USB_FACING`, `USE_IMU` |

- [ ] Measure with the battery and match mechanisms installed. Recheck the balance with mechanisms in their highest or furthest position. Use conservative limits for the least stable configuration.
- [ ] Confirm the left-facing ports are the USB ports. Check for **IMU** feedback at INIT and confirm that turning the robot right produces a positive yaw rate.

## Tune on the actual tiles

- [ ] In Practice, verify Medium at START, X for a downshift and Y for an upshift. Check one shift per tap and a smooth speed change in both directions. Verify precision and B in all three gears. Repeat in Main once the robot tracks straight.
- [ ] Check straight tracking and compare target and measured ticks/s on each motor under load. Verify the weakest motor can maintain the speed cap with a partly discharged battery.
- [ ] Test starts and reversals. Adjust `CHAIN_TAKEUP_MPS` and `CHAIN_TAKEUP_ACCEL_MPS2` if the chains jerk or hesitate. Correct excessive slack or binding mechanically first.
- [ ] Tune acceleration, braking, roller speed, yaw and lateral limits in small steps. Test slow arcs, reverse turns, middle axle spins, pivots about each middle tyre and transitions back to straight driving. Measure turn time and overshoot in both directions.
- [ ] Watch all six wheels during testing. The two rear encoders can report normal speeds even if a chain has jumped or come off.
- [ ] Check for wheel slip, roller chatter, unintended lift, false stall trips and overshoot. Tune hub PIDF only after checking directions, encoders, friction and gearing. Record the final gains and input preferences.
- [ ] If returning to four powered omnis, repeat the port, direction, rollout and track checks for all four wheels. Verify each corner assist on the floor. A passive roller cannot hold an exact lateral position.
- [ ] After any changes, rerun `./tools/test-drive.sh`, rebuild the APK and repeat the affected hardware checks.
