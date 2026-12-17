# Pollen Crusader TeamCode

Start at [the project README](../../../../../../../../README.md) for the hardware map and build instructions. The [gamepad guide](../../../../../../../../CONTROLS.md) covers every control. The [calibration tutorial](../../../../../../../../CALIBRATION.md) covers field measurements, PID tuning and logging. The [drive guide](../../../../../../../../doc/drive.md) explains the controller and tuning procedure.

| File | Responsibility |
| --- | --- |
| [Super_OpMode.java](Super_OpMode.java) | Registered TeleOp, gamepad snapshot, INIT selection, timing and Driver Station telemetry |
| [DriveConstants.java](DriveConstants.java) | Motor ports, gearbox and chain ratios, axle geometry, per-side rollout, mass, gains and limits |
| [DriversWish.java](DriversWish.java) | Validates the controls file, shapes axes, handles gear shifts and resolves held buttons |
| [DriveController.java](DriveController.java) | Maintains speed in rolling turns, resolves pivots, ramps for loaded balance, brakes before reversals and checks encoder feedback |
| [CrabDrive.java](CrabDrive.java) | Plans alternating forward and reverse arcs, slows the sweep when heading lags and steers the zero angle |
| [VelocityPidf.java](VelocityPidf.java) | Converts a single motor’s speed error into signed power with speed and acceleration feedforward, bounded integration near target and filtered derivative |
| [DriveTrace.java](DriveTrace.java) | Logs optional encoder, yaw, heading, velocity mode, software power and integral samples |
| [DriveHardware.java](DriveHardware.java) | Maps active motors, reads encoders and optional IMU, applies velocity or power and stops on exit |

Edit [drivers-wish.properties](../../../../../assets/drivers-wish.properties) to remap the controller or set `startGear`. The app loads only this file. To use the [tank example](../../../../../../../../doc/drivers-wish.example.properties), copy its settings into the live file, rebuild and deploy. Tune the speed fractions in `DriveConstants.Gear`.

Both drivetrains use the two rear motors, `BACK_LEFT` and `BACK_RIGHT`. Each has two nominal 4:1 cartridges for a combined reduction of about 13.098:1. During INIT, X switches between `CHAIN_6WD` (default) and `REAR_GRIP`. After START, X shifts down and Y shifts up through Slow, Medium, High and Max. [Max](../../../../../../../../doc/drive.md#max-gear) uses direct wheel targets and retains the reversal and stop interlocks. On the chain drive, hold LT to turn about the middle axle midpoint or LB and RB individually to pivot about the corresponding middle tyre.

The selected `VELOCITY_MODE` is `SOFTWARE_PIDF`. Java reads `getVelocity()` and writes `setPower()` in `RUN_WITHOUT_ENCODER`. See [motor tuning](../../../../../../../../CALIBRATION.md#motor-velocity-pidf) for the separate Java and hub gains. Full throttle in High or Max can exceed `nominalWheelMps` on straights and rolling arcs when both chains keep up. `DriveController.motorGoalTps()` gives the final reference after adjustment for a saturated chain.

Hold L3 to walk sideways with left X. Left Y adds forward or reverse travel. Right X rotates the reference during that press. The `CRAB_*` settings in `DriveConstants.java` tune assisted crab mode.

Run [the laptop checks](../../../../../../../../tools/test-drive.sh) after changes and work through [TODO.md](../../../../../../../../TODO.md) on the robot. Keep new team OpModes in this package. The SDK's [samples](../../../../../../../../FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples) live in a separate module.
