/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.IOException;
import java.io.InputStream;
import java.util.EnumSet;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;
import static org.firstinspires.ftc.teamcode.DriversWish.Axis;
import static org.firstinspires.ftc.teamcode.DriversWish.Button;

/** Select the physical drivetrain during INIT, then centre both sticks. */
@TeleOp(name = "Super_OpMode")
public class Super_OpMode extends LinearOpMode {
    private final Gamepad pad = new Gamepad();
    private final double[] axes = new double[Axis.values().length];
    private final EnumSet<Button> held = EnumSet.noneOf(Button.class);
    private boolean connected;

    @Override public void runOpMode() {
        // Closing the hardware stops every mapped motor on STOP, interruption or an exception.
        try (DriveHardware robot = new DriveHardware(VELOCITY_MODE)) {
            DriveController drive = new DriveController(DEFAULT_DRIVETRAIN, VELOCITY_MODE);
            DriversWish wish = loadControls();
            robot.initialize(hardwareMap, drive.build);
            telemetry.setMsTransmissionInterval(TELEMETRY_MS);

            ElapsedTime clock = new ElapsedTime();
            int selection = 0;
            boolean released = false;
            String warning = null;
            double nextDisplay = 0;
            while (opModeInInit()) {
                readControls(wish);
                boolean hardware = held.contains(wish.hardware);
                if (connected && released && hardware && INIT_DRIVETRAINS.length > 1) {
                    selection = (selection + 1) % INIT_DRIVETRAINS.length;
                    Drivetrain next = INIT_DRIVETRAINS[selection];
                    warning = robot.select(hardwareMap, next);
                    if (warning == null) drive = new DriveController(next, VELOCITY_MODE);
                    nextDisplay = 0;
                }
                released = connected && !hardware;
                if (clock.milliseconds() >= nextDisplay) {
                    robot.sample(false);
                    showInit(robot, drive, wish, warning);
                    nextDisplay = clock.milliseconds() + TELEMETRY_MS;
                }
                sleep(LOOP_MS);
            }
            if (isStopRequested()) return;
            waitForStart();
            if (LOG_TUNING) RobotLog.ii(LOG_TAG, "TUNE," + DriveTrace.HEADER);
            clock.reset();
            nextDisplay = 0;
            double previous = -LOOP_MS / 1000.0;
            while (opModeIsActive()) {
                double startedMs = clock.milliseconds();
                readControls(wish);
                robot.sample(wish.mode == DriversWish.Mode.CRAB);
                double now = clock.seconds();
                double dt = now - previous;
                previous = now;
                drive.update(wish, robot.measuredTps, robot.imuYaw, robot.imuHeading, dt);
                if (isStopRequested()) break;
                robot.apply(drive);
                if (LOG_TUNING) RobotLog.ii(LOG_TAG, "TUNE," + DriveTrace.row(now, dt, drive, wish, robot.measuredTps));
                if (startedMs >= nextDisplay) {
                    showDrive(robot, drive, wish, now, dt);
                    nextDisplay = startedMs + TELEMETRY_MS;
                }
                long remaining = Math.round(LOOP_MS - (clock.milliseconds() - startedMs));
                if (remaining > 0) sleep(remaining);
            }
        } catch (IOException | RuntimeException error) {
            showFault(error);
        }
    }

    private DriversWish loadControls() throws IOException {
        try (InputStream stream = hardwareMap.appContext.getAssets().open(DRIVER_FILE)) {
            return new DriversWish(stream);
        } catch (IOException error) {
            throw new IOException("Cannot read " + DRIVER_FILE, error);
        }
    }

    private void readControls(DriversWish wish) {
        try {
            pad.copy(gamepad1);
            connected = pad.getGamepadId() >= 0;
            axes[Axis.LEFT_X.ordinal()] = pad.left_stick_x;
            axes[Axis.LEFT_Y.ordinal()] = pad.left_stick_y;
            axes[Axis.RIGHT_X.ordinal()] = pad.right_stick_x;
            axes[Axis.RIGHT_Y.ordinal()] = pad.right_stick_y;
            held.clear();
            if (pad.a) held.add(Button.A);
            if (pad.b) held.add(Button.B);
            if (pad.x) held.add(Button.X);
            if (pad.y) held.add(Button.Y);
            if (pad.dpad_up) held.add(Button.DPAD_UP);
            if (pad.dpad_down) held.add(Button.DPAD_DOWN);
            if (pad.dpad_left) held.add(Button.DPAD_LEFT);
            if (pad.dpad_right) held.add(Button.DPAD_RIGHT);
            if (pad.left_bumper) held.add(Button.LEFT_BUMPER);
            if (pad.right_bumper) held.add(Button.RIGHT_BUMPER);
            if (pad.left_trigger >= TRIGGER_THRESHOLD) held.add(Button.LEFT_TRIGGER);
            if (pad.right_trigger >= TRIGGER_THRESHOLD) held.add(Button.RIGHT_TRIGGER);
            if (pad.left_stick_button) held.add(Button.LEFT_STICK);
            if (pad.right_stick_button) held.add(Button.RIGHT_STICK);
            wish.read(axes, held);
            if (!connected) wish.stopped = true;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Gamepad 1: " + error.getMessage(), error);
        }
    }

    private String motorLabel(Drivetrain build, Wheel wheel) {
        try {
            if (build != Drivetrain.CHAIN_6WD) return wheel.name();
            return wheel.left ? "LEFT_CHAIN" : "RIGHT_CHAIN";
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Invalid drive motor", error);
        }
    }

    private void showInit(DriveHardware robot, DriveController drive, DriversWish wish, String warning) {
        try {
            telemetry.addData("INIT", connected ? "Centre sticks before START" : "Connect gamepad 1");
            telemetry.addData("Hardware", "%s | %s", drive.build,
                    wish.hardware == Button.NONE || INIT_DRIVETRAINS.length == 1 ? "locked" : wish.hardware + " to switch");
            if (warning != null) telemetry.addData("Switch rejected", warning);
            telemetry.addData("Controls", "%s | %s | stop %s | precision %s",
                    wish.layout, wish.defaultTurn, wish.stop, wish.precision);
            telemetry.addData("Gear at START", "%s | %s down | %s up", wish.gear, wish.gearDown, wish.gearUp);
            telemetry.addData("Feedback", "%s | %s", robot.yawSource, drive.velocityMode);
            telemetry.addData("Motor mode", drive.velocityMode == VelocityMode.SOFTWARE_PIDF
                    ? "RUN_WITHOUT_ENCODER" : "RUN_USING_ENCODER");
            if (USE_IMU) {
                telemetry.addData("Hub mount", "Logo %s | USB %s", HUB_LOGO_FACING, HUB_USB_FACING);
                if (Double.isFinite(robot.imuYaw)) telemetry.addData("IMU", "%+.2f rad/s (right +)", robot.imuYaw);
                else telemetry.addData("IMU", "Check device name '%s' and configuration", IMU_NAME);
            }
            if (drive.build == Drivetrain.CHAIN_6WD) {
                telemetry.addData("Chain", "2 rear motors | %.0f mm centre | %.2f:1", TRACTION_DIAMETER_M * 1000,
                        CHAIN_CENTRE_RATIO);
            }
            telemetry.addData("Wheel", "%.2f ticks/rev | %.2f m/s nominal in %s", drive.build.ticksPerRev,
                    drive.nominalWheelMps * wish.gear.scale, wish.gear);
            telemetry.addData("Track / base", "%.0f / %.0f mm", drive.build.trackM * 1000, WHEELBASE_M * 1000);
            telemetry.addData("Loaded CG (mm)", "fwd %+.0f | right %+.0f | height %.0f",
                    drive.build.cgForwardM * 1000, drive.build.cgRightM * 1000, drive.build.cgHeightM * 1000);
            telemetry.addData("Pivot axle", "%.0f mm from rear | %.2f rad/s in %s",
                    (drive.build.pivotForwardM + WHEELBASE_M / 2) * 1000,
                    (wish.gear == Gear.MAX ? drive.wheelYaw : drive.maxYaw) * wish.gear.scale, wish.gear);
            for (Wheel wheel : WHEELS) {
                telemetry.addData(motorLabel(drive.build, wheel), "%s | %d ticks",
                        wheel.hardwareName, robot.position[wheel.ordinal()]);
                PIDFCoefficients gains = robot.velocityPidf[wheel.ordinal()];
                String label = wheel.left ? "L PIDF" : "R PIDF";
                if (drive.velocityMode == VelocityMode.SOFTWARE_PIDF) {
                    VelocityGains active = drive.software[wheel.ordinal()].gains;
                    telemetry.addData(label, "Java | %.3f %.3f %.4f %.3f", active.p, active.i, active.d, active.f);
                } else if (gains == null) telemetry.addData(label, "Readback unavailable");
                else telemetry.addData(label, "%s | %.3f %.3f %.4f %.4f",
                        gains.algorithm, gains.p, gains.i, gains.d, gains.f);
            }
            telemetry.update();
        } catch (RuntimeException error) {
            throw new IllegalStateException("INIT telemetry failed", error);
        }
    }

    private void showDrive(DriveHardware robot, DriveController drive, DriversWish wish, double time, double dt) {
        try {
            telemetry.addData("Drive", "%s%s | %.1f s | %.1f ms", connected ? drive.state : "NO GAMEPAD",
                    drive.limited ? " (limited)" : "", time, dt * 1000);
            double scale = wish.speedScale();
            String gear = wish.gear == Gear.MAX ? "MAX DIRECT" : wish.gear.name();
            telemetry.addData("Gear", "%s%s | %.2f%% | %.2f m/s nominal", gear,
                    wish.precisionHeld ? " + precision" : "", 100 * scale, drive.nominalWheelMps * scale);
            telemetry.addData("Driver", "%s | %s | %.2f drive | %.2f turn", drive.build, wish.layout, wish.drive, wish.turn);
            if (drive.mode == DriversWish.Mode.CRAB) {
                telemetry.addData("Crab", "side %+.2f | zero %+.1f deg | phase %.0f deg",
                        wish.crabSide, Math.toDegrees(drive.crab.zero), Math.toDegrees(drive.crab.phase));
                if (wish.crabSide != 0 && wish.drive == 0) {
                    telemetry.addData("Arc", "est. fore/aft %+.0f mm", drive.crab.excursionM * 1000);
                }
                telemetry.addData("Heading deg", "goal %+.1f | read %+.1f | error %+.1f",
                        Math.toDegrees(drive.crab.target), Math.toDegrees(drive.crab.heading),
                        Math.toDegrees(drive.crab.error));
            } else {
                telemetry.addData("Pivot", "%s -> %s", wish.mode, drive.mode);
                if (drive.arcYawLimit > 0) {
                    telemetry.addData("Arc", "%s %.2f rad/s | axle lateral %.2f m/s² est.",
                            wish.gear == Gear.MAX ? "full mix" : "yaw limit", drive.arcYawLimit,
                            Math.abs(drive.measuredForward * drive.measuredYaw));
                }
            }
            telemetry.addData("Speed", "%.2f m/s | %s | %s", drive.measuredForward, robot.yawSource, drive.velocityMode);
            if (drive.velocityMode == VelocityMode.SOFTWARE_PIDF) {
                VelocityPidf l = drive.software[Wheel.BACK_LEFT.ordinal()];
                VelocityPidf r = drive.software[Wheel.BACK_RIGHT.ordinal()];
                telemetry.addData("Power", "L %+.3f%s | R %+.3f%s",
                        l.power, l.saturated ? " FULL" : "", r.power, r.saturated ? " FULL" : "");
            }
            telemetry.addData("Yaw rad/s", "goal %.2f | cmd %.2f | read %.2f",
                    drive.targetYaw, drive.commandedYaw, drive.measuredYaw);
            if (Double.isFinite(robot.imuYaw)) telemetry.addData("Encoder yaw", "%+.2f rad/s", drive.encoderYaw);
            telemetry.addLine("Motor   target / read / error (ticks/s) | position");
            for (Wheel wheel : WHEELS) {
                int i = wheel.ordinal();
                double goal = drive.motorGoalTps(i);
                telemetry.addData(motorLabel(drive.build, wheel), "%.0f / %.0f / %+.0f | %d", goal,
                        robot.measuredTps[i], goal - robot.measuredTps[i], robot.position[i]);
            }
            telemetry.update();
        } catch (RuntimeException error) {
            throw new IllegalStateException("Drive telemetry failed", error);
        }
    }

    // The try-with-resources block has already stopped the motors. Never retry a failed drive loop.
    private void showFault(Exception error) {
        try {
            RobotLog.ee(LOG_TAG, error, "Drive fault");
            telemetry.clearAll();
            telemetry.setMsTransmissionInterval(0);
            telemetry.addData("DRIVE STOPPED", error.getMessage());
            telemetry.addLine("Press STOP. Check the robot and re-initialize.");
            telemetry.update();
            // Otherwise the SDK can replace the fault message immediately with its idle screen.
            while (!isStopRequested()) sleep(TELEMETRY_MS);
        } catch (RuntimeException displayError) {
            RobotLog.ee(LOG_TAG, displayError, "Cannot display drive fault");
        }
    }
}
