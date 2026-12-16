# Pollen Crusader TeamCode

Start at [the project README](../../../../../../../../README.md) for the controls, hardware map and build instructions. The [drive guide](../../../../../../../../doc/drive.md) explains the controller and tuning procedure.

| File | Responsibility |
| --- | --- |
| [Super_OpMode.java](Super_OpMode.java) | Registered TeleOp, gamepad snapshot, INIT selection, timing and Driver Station telemetry |
| [DriveConstants.java](DriveConstants.java) | Motor ports, gearbox and chain ratios, axle geometry, per-side rollout, mass, gains and limits |
| [DriversWish.java](DriversWish.java) | Validates the driver files, shapes axes, handles gear shifts and resolves held buttons |
| [DriveController.java](DriveController.java) | Resolves pivots, limits speed through transitions and chain reversals, corrects yaw and checks encoder feedback |
| [DriveHardware.java](DriveHardware.java) | Maps active motors, reads encoders and optional IMU, applies motor targets and stops on exit |

Edit the [main driver file](../../../../../assets/drivers-wish.properties) or [practice driver file](../../../../../assets/drivers-wish.example.properties) to remap the controller. INIT defaults to `CHAIN_6WD` and the main profile. Both choices lock at START. Then X shifts down and Y shifts up. Set `startGear` in each file and tune the speed fractions in `DriveConstants.Gear`.

Each rear motor drives three linked wheels. The `Wheel` enum names motor locations. Only `BACK_LEFT` and `BACK_RIGHT` have encoder readings in this build. The pivot axle is the middle pair of traction tyres. The first entry in `INIT_DRIVETRAINS` sets the default and X cycles the list.

Run [the laptop checks](../../../../../../../../tools/test-drive.sh) after changes and work through [TODO.md](../../../../../../../../TODO.md) on the robot. Keep new team OpModes in this package. The SDK's [samples](../../../../../../../../FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples) live in a separate module.
