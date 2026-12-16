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
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.IOException;
import java.io.InputStream;
import java.util.EnumSet;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;
import static org.firstinspires.ftc.teamcode.DriversWish.Axis;
import static org.firstinspires.ftc.teamcode.DriversWish.Button;

/** Select physical drivetrain and driver profile during INIT, then centre both sticks. */
@TeleOp(name = "Super_OpMode")
public class Super_OpMode extends LinearOpMode {
    private final Gamepad pad = new Gamepad();
    private final double[] axes = new double[Axis.values().length];
    private final EnumSet<Button> held = EnumSet.noneOf(Button.class);
    private boolean connected;

    @Override public void runOpMode() {
        // Closing the hardware stops every mapped motor on STOP, interruption or an exception.
        try (DriveHardware robot = new DriveHardware()) {
            DriveController drive = new DriveController(DEFAULT_DRIVETRAIN);
            DriversWish primary = loadProfile(false);
            DriversWish practice = loadProfile(true);
            DriversWish wish = primary;
            robot.initialize(hardwareMap, drive.build);
            telemetry.setMsTransmissionInterval(TELEMETRY_MS);

            ElapsedTime clock = new ElapsedTime();
            int selection = 0;
            boolean released = false;
            String warning = null;
            double nextDisplay = 0;
            while (opModeInInit()) {
                readControls(wish);
                boolean profile = held.contains(wish.profile);
                boolean hardware = held.contains(wish.hardware);
                if (connected && released && profile != hardware) {
                    if (profile) {
                        wish = wish.practice ? primary : practice;
                    } else {
                        // Advance even after a rejected selection so the next tap can skip it.
                        selection = (selection + 1) % INIT_DRIVETRAINS.length;
                        Drivetrain next = INIT_DRIVETRAINS[selection];
                        warning = robot.select(hardwareMap, next);
                        if (warning == null) drive = new DriveController(next);
                    }
                    nextDisplay = 0;
                }
                released = connected && !profile && !hardware;
                if (clock.milliseconds() >= nextDisplay) {
                    robot.sample();
                    showInit(robot, drive, wish, warning);
                    nextDisplay = clock.milliseconds() + TELEMETRY_MS;
                }
                sleep(LOOP_MS);
            }
            if (isStopRequested()) return;
            waitForStart();
            clock.reset();
            nextDisplay = 0;
            double previous = -LOOP_MS / 1000.0;
            while (opModeIsActive()) {
                double startedMs = clock.milliseconds();
                robot.sample();
                readControls(wish);
                double now = clock.seconds();
                double dt = now - previous;
                previous = now;
                drive.update(wish, robot.measuredTps, robot.imuYaw, dt);
                if (isStopRequested()) break;
                robot.apply(drive);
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

    private DriversWish loadProfile(boolean practice) throws IOException {
        String name = practice ? PRACTICE_FILE : DRIVER_FILE;
        try (InputStream stream = hardwareMap.appContext.getAssets().open(name)) {
            return new DriversWish(stream, practice);
        } catch (IOException error) {
            throw new IOException("Cannot read " + name, error);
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
            telemetry.addData("Profile", "%s %s | %s", wish.practice ? "Practice" : "Main",
                    wish.layout, wish.profile == Button.NONE ? "locked" : wish.profile + " to switch");
            telemetry.addData("Controls", "Stop %s | precision %s | %s", wish.stop, wish.precision, wish.defaultTurn);
            telemetry.addData("Gear at START", "%s | %s down | %s up", wish.gear, wish.gearDown, wish.gearUp);
            telemetry.addData("Feedback", "%s | %s PIDF", robot.yawSource, OVERRIDE_HUB_PIDF ? "custom" : "hub");
            if (USE_IMU) {
                telemetry.addData("Hub mount", "Logo %s | USB %s", HUB_LOGO_FACING, HUB_USB_FACING);
                if (Double.isFinite(robot.imuYaw)) telemetry.addData("IMU", "%+.2f rad/s (right +)", robot.imuYaw);
                else telemetry.addData("IMU", "Check device name '%s' and configuration", IMU_NAME);
            }
            if (drive.build == Drivetrain.CHAIN_6WD) {
                telemetry.addData("Chain", "2 rear motors | %.0f mm centre | %.2f:1", TRACTION_DIAMETER_M * 1000,
                        CHAIN_CENTRE_RATIO);
            }
            telemetry.addData("Wheel", "%.2f ticks/rev | %.2f m/s in %s", drive.build.ticksPerRev,
                    drive.maxWheelMps * wish.gear.scale * (wish.practice ? PRACTICE_SCALE : 1), wish.gear);
            telemetry.addData("Track / base", "%.0f / %.0f mm", drive.build.trackM * 1000, WHEELBASE_M * 1000);
            telemetry.addData("Pivot axle", "%.0f mm from rear | %.2f rad/s max",
                    (drive.build.pivotForwardM + WHEELBASE_M / 2) * 1000, drive.maxYaw);
            for (Wheel wheel : drive.build.motors) {
                telemetry.addData(motorLabel(drive.build, wheel), "%s | %d ticks",
                        wheel.hardwareName, robot.position[wheel.ordinal()]);
            }
            telemetry.update();
        } catch (RuntimeException error) {
            throw new IllegalStateException("INIT telemetry failed", error);
        }
    }

    private void showDrive(DriveHardware robot, DriveController drive, DriversWish wish, double time, double dt) {
        try {
            telemetry.addData("Drive", "%s | %.1f s | %.1f ms", connected ? drive.state : "NO GAMEPAD", time, dt * 1000);
            double scale = wish.speedScale();
            telemetry.addData("Gear", "%s%s | %.2f%% | %.2f m/s target cap", wish.gear,
                    wish.precisionHeld ? " + precision" : "", 100 * scale, drive.maxWheelMps * scale);
            telemetry.addData("Driver", "%s | %s | %.2f drive | %.2f turn", drive.build, wish.layout, wish.drive, wish.turn);
            telemetry.addData("Pivot", "%s -> %s%s", wish.mode, drive.mode, drive.limited ? " (limited)" : "");
            telemetry.addData("Speed", "%.2f m/s | %s", drive.measuredForward, robot.yawSource);
            telemetry.addData("Yaw rad/s", "goal %.2f | cmd %.2f | read %.2f",
                    drive.targetYaw, drive.commandedYaw, drive.measuredYaw);
            if (Double.isFinite(robot.imuYaw)) telemetry.addData("Encoder yaw", "%+.2f rad/s", drive.encoderYaw);
            telemetry.addLine("Motor   target / read / error (ticks/s) | position");
            for (Wheel wheel : drive.build.motors) {
                int i = wheel.ordinal();
                telemetry.addData(motorLabel(drive.build, wheel), "%.0f / %.0f / %+.0f | %d%s", drive.targetTps[i],
                        robot.measuredTps[i], drive.targetTps[i] - robot.measuredTps[i], robot.position[i],
                        wheel == drive.coast ? " FLOAT" : "");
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
