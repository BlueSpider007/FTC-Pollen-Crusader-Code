package org.firstinspires.ftc.teamcode;

import java.io.IOException;
import java.util.EnumSet;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;

/** Exercise the software loop with power-driven motors, independently of hub velocity mode. */
public final class VelocityChecks {
    private static final double DT = LOOP_MS / 1000.0;
    private static final int LEFT = Wheel.BACK_LEFT.ordinal(), RIGHT = Wheel.BACK_RIGHT.ordinal();

    public static void main(String[] args) throws IOException {
        try {
            if (!VelocityChecks.class.desiredAssertionStatus()) throw new IllegalStateException("Use java -ea");
            terms();
            for (int sign : new int[]{1, -1}) loadedMotor(sign);
            for (Drivetrain build : Drivetrain.values()) {
                drive(build);
                stall(build);
                for (int sign : new int[]{1, -1}) {
                    steering(build, sign, 0, 0.85, 0.85);
                    steering(build, sign, 0, 1.10, 1.10);
                    steering(build, sign, 0, 1.06, 1.10);
                    for (double turn : new double[]{0, -0.12, 0.12}) steering(build, sign, turn, 0.85, 0.91);
                }
            }
            System.out.println("Software PIDF, full-power steering, loaded motors, reversals, stops and logs passed.");
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Velocity controller check failed", error);
        }
    }

    private static void terms() {
        try {
            VelocityPidf loop = new VelocityPidf(new VelocityGains(0.5, 1, 0.01, 1));
            double free = FREE_TICKS_PER_SEC;
            loop.update(0.4 * free, 0.2 * free, DT);
            assert Math.abs(loop.power - (0.4 + 0.5 * 0.2 + 0.2 * DT)) < 1e-8;
            loop.update(0.5 * free, 0.2 * free, DT);
            assert Math.abs(loop.power - (0.5 + 0.5 * 0.3 + 0.5 * DT)) < 1e-8 : "D reacted to target";
            loop.update(0.5 * free, 0.3 * free, DT);
            double d = 0.01 * 0.1 / (SOFTWARE_D_FILTER_S + DT);
            assert Math.abs(loop.power - (0.5 + 0.5 * 0.2 + 0.7 * DT - d)) < 1e-8;
            loop.update(0, free, DT);
            assert loop.power == 0 && loop.integral == 0 && !loop.saturated;
            for (int i = 0; i < 100; i++) loop.update(free, 0, DT);
            assert loop.power == 1 && loop.saturated && loop.integral == 0 : "Windup at full power";
            loop.update(0.05 * free, 0.95 * free, DT);
            assert loop.power == 0 : "Overspeed must not reverse the chain";
            loop.update(-0.2 * free, -0.2 * free, DT);
            assert Math.abs(loop.power + 0.2) < 1e-8 : "Stale PID state after reversal";
            for (double bad : new double[]{0, -DT, Double.NaN, LOOP_GAP_S + DT}) {
                try {
                    loop.update(100, 0, bad);
                    throw new AssertionError("Invalid sample accepted");
                } catch (IllegalStateException expected) {
                    assert loop.power == 0 && loop.integral == 0;
                }
            }
            try {
                new VelocityPidf(new VelocityGains(Double.NaN, 0, 0, 1));
                throw new AssertionError("Invalid gain accepted");
            } catch (IllegalArgumentException expected) {
                assert expected.getMessage().contains("PIDF");
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Velocity PIDF terms", error);
        }
    }

    // Use fixed example gains here so teams can still run the checks during an F-only trial.
    private static void loadedMotor(int sign) {
        try {
            VelocityPidf loop = new VelocityPidf(new VelocityGains(0.55, 2.5, 0, 1));
            double actual = 0;
            for (double fraction : new double[]{0.4, 1.0, 0.3}) {
                double target = sign * fraction * FREE_TICKS_PER_SEC;
                for (int step = 0; step < 5 / DT; step++) {
                    double dt = DT * (step % 2 == 0 ? 0.75 : 1.25);
                    loop.update(target, actual, dt);
                    assert loop.power * sign >= 0 && Math.abs(loop.power) <= 1;
                    assert Math.abs(loop.integral) <= SOFTWARE_I_LIMIT;
                    actual += (loop.power * 0.82 * FREE_TICKS_PER_SEC - actual) * dt / (0.070 + dt);
                }
                if (fraction == 1) {
                    assert loop.saturated && loop.power == sign && Math.abs(actual) < Math.abs(target);
                } else {
                    assert Math.abs(actual - target) < 0.01 * Math.abs(target) : "Loaded motor did not settle";
                }
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Simulated velocity tracking", error);
        }
    }

    // At full throttle two equally loaded chains can both use 100%. With unequal
    // loads, preserve the requested turn even if neither can reach free speed.
    private static void steering(Drivetrain build, int sign, double turn,
                                 double leftFraction, double rightFraction) throws IOException {
        try {
            DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
            DriveController drive = new DriveController(build, VelocityMode.SOFTWARE_PIDF);
            double[] read = new double[WHEELS.length], speed = new double[WHEELS.length];
            boolean matched = leftFraction == rightFraction;
            for (int i = 0; i < drive.software.length; i++) {
                drive.software[i] = new VelocityPidf(new VelocityGains(0.55, 2.5, 0, 1));
            }
            drive.update(wish, read, 0, Double.NaN, DT);
            wish.drive = sign;
            wish.turn = turn;
            wish.mode = DriversWish.Mode.ARC;
            for (int step = 0; step < 6 / DT; step++) {
                drive.update(wish, read, Double.NaN, Double.NaN, DT);
                if (step * DT > 5) {
                    assert Math.signum(drive.targetYaw) == Math.signum(turn);
                    assert Math.abs(drive.measuredYaw - drive.targetYaw) < 0.03 : "Steering lost at full power";
                    assert drive.software[LEFT].saturated || drive.software[RIGHT].saturated;
                    if (turn == 0) {
                        double achievable = Math.min(leftFraction, rightFraction) * drive.nominalWheelMps;
                        assert Math.abs(sign * drive.measuredForward - achievable) < 0.005 : "Speed capped";
                    }
                    if (matched) {
                        assert drive.software[LEFT].power == sign && drive.software[RIGHT].power == sign;
                    } else if (turn == 0) {
                        assert drive.software[LEFT].power == sign && !drive.software[RIGHT].saturated;
                        assert Math.abs(drive.encoderYaw * build.trackM) < 0.005;
                    }
                }
                for (Wheel wheel : WHEELS) {
                    int i = wheel.ordinal();
                    // Matched ground speeds can have different encoder rates after calibration.
                    double fraction = wheel.left ? leftFraction : rightFraction;
                    double limit = fraction * drive.nominalWheelMps * build.ticksPerMetre[i];
                    double lag = matched || wheel.left ? 0.065 : 0.045;
                    speed[i] += (drive.software[i].power * limit - speed[i]) * DT / (lag + DT);
                    read[i] = Math.round(speed[i]);
                    assert sign * drive.motorGoalTps(i) >= 0;
                    assert Math.abs(drive.motorGoalTps(i)) <= Math.abs(drive.targetTps[i]) + 1e-8;
                }
            }
            String[] row = DriveTrace.row(6, DT, drive, wish, read).split(",", -1);
            assert Double.parseDouble(row[7]) == drive.motorGoalTps(LEFT);
            assert Double.parseDouble(row[9]) == drive.motorGoalTps(RIGHT);
            if (leftFraction > 1) {
                // Precision must exit full throttle through the ordinary braking ramp.
                // Compare chassis speed so small yaw corrections on one chain cancel.
                double previous = sign * (drive.targetTps[LEFT] / build.ticksPerMetre[LEFT]
                        + drive.targetTps[RIGHT] / build.ticksPerMetre[RIGHT]) / 2;
                assert previous > drive.nominalWheelMps;
                double resolution = 1 / Math.min(build.ticksPerMetre[LEFT], build.ticksPerMetre[RIGHT]);
                wish.precisionHeld = true;
                for (int i = 0; i < 1 / DT; i++) {
                    drive.update(wish, read, Double.NaN, Double.NaN, DT);
                    double next = sign * (drive.targetTps[LEFT] / build.ticksPerMetre[LEFT]
                            + drive.targetTps[RIGHT] / build.ticksPerMetre[RIGHT]) / 2;
                    assert next <= previous + resolution && previous - next <= MAX_BRAKE_MPS2 * DT + 1e-8;
                    previous = next;
                    System.arraycopy(drive.targetTps, 0, read, 0, read.length);
                }
                assert Math.abs(previous - drive.nominalWheelMps * PRECISION_SCALE) < resolution;
            }
            wish.stopped = true;
            drive.update(wish, read, Double.NaN, Double.NaN, DT);
            for (VelocityPidf loop : drive.software) assert loop.power == 0 && loop.goalTps == 0;
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Full throttle " + build + " direction " + sign + " turn " + turn
                    + " speeds " + leftFraction + "/" + rightFraction, error);
        }
    }

    private static void drive(Drivetrain build) throws IOException {
        try {
            DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
            DriveController drive = new DriveController(build, VelocityMode.SOFTWARE_PIDF);
            double[] read = new double[WHEELS.length];
            drive.update(wish, read, 0, Double.NaN, DT);
            assert drive.software[LEFT] != drive.software[RIGHT];
            assert drive.software[LEFT].gains == SOFTWARE_LEFT_PIDF && drive.software[RIGHT].gains == SOFTWARE_RIGHT_PIDF;
            for (int step = 0; step < 8 / DT; step++) {
                double time = step * DT;
                wish.read(new double[]{0, time < 5 ? -1 : 1, 0, 0}, time >= 2 && time < 3
                        ? EnumSet.of(DriversWish.Button.X) : EnumSet.noneOf(DriversWish.Button.class));
                drive.update(wish, read, 0, Double.NaN, DT);
                if (time > 1.5 && time < 2) {
                    assert Math.abs(Math.max(drive.targetTps[LEFT], drive.targetTps[RIGHT]) - FREE_TICKS_PER_SEC) < 1e-6;
                }
                for (Wheel wheel : WHEELS) {
                    int i = wheel.ordinal();
                    double power = drive.software[i].power;
                    assert Math.abs(power) <= 1 && power * drive.targetTps[i] >= 0;
                    if (drive.targetTps[i] == 0) assert power == 0;
                    double fullSpeed = (wheel.left ? 0.85 : 0.93) * FREE_TICKS_PER_SEC;
                    double lag = wheel.left ? 0.065 : 0.045;
                    read[i] += (power * fullSpeed - read[i]) * DT / (lag + DT);
                }
            }
            assert read[LEFT] < 0 && read[RIGHT] < 0;
            String[] row = DriveTrace.row(8, DT, drive, wish, read).split(",", -1);
            assert row.length == DriveTrace.HEADER.split(",").length && row[19].equals("SOFTWARE_PIDF");
            assert Double.parseDouble(row[20]) == drive.software[LEFT].power;
            assert Double.parseDouble(row[23]) == drive.software[RIGHT].integral;
            drive.update(wish, read, 0, Double.NaN, LOOP_GAP_S + DT);
            assert drive.state == DriveController.State.LOOP_GAP;
            for (VelocityPidf loop : drive.software) assert loop.power == 0 && loop.integral == 0;
        } catch (RuntimeException error) {
            throw new AssertionError("Software drive on " + build, error);
        }
    }

    private static void stall(Drivetrain build) throws IOException {
        DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
        DriveController drive = new DriveController(build, VelocityMode.SOFTWARE_PIDF);
        double[] read = new double[WHEELS.length];
        drive.update(wish, read, 0, Double.NaN, DT);
        wish.drive = 1;
        try {
            for (int i = 0; i < (FAULT_TIME_S + 1) / DT; i++) {
                drive.update(wish, read, 0, Double.NaN, DT);
                read[LEFT] = drive.targetTps[LEFT];
            }
            throw new AssertionError("Software drive ignored missing encoder");
        } catch (IllegalStateException expected) {
            assert expected.getMessage().contains("BACK_RIGHT");
            for (VelocityPidf loop : drive.software) assert loop.power == 0 && loop.integral == 0;
        }
    }
}
