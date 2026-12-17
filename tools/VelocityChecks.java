package org.firstinspires.ftc.teamcode;

import java.io.IOException;
import java.util.EnumSet;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;

/** Exercise the software loop with power-driven motors, independently of hub velocity mode. */
public final class VelocityChecks {
    private static final double DT = LOOP_MS / 1000.0;
    private static final int LEFT = Wheel.BACK_LEFT.ordinal(), RIGHT = Wheel.BACK_RIGHT.ordinal();
    // Keep the simulated motor tests repeatable during feedforward-only calibration.
    private static final VelocityGains TEST_GAINS = new VelocityGains(0.90, 5.0, 0, 1);

    public static void main(String[] args) throws IOException {
        try {
            if (!VelocityChecks.class.desiredAssertionStatus()) throw new IllegalStateException("Use java -ea");
            terms();
            for (int sign : new int[]{1, -1}) {
                loadedMotor(sign);
                rampFeedforward(sign);
                rollingTurns(sign, 0.90, 0.90, 0.160, 0);
                rollingTurns(sign, 0.73, 0.88, 0.160, 0);
                rollingTurns(sign, 0.825, 0.975, 0.045, 5);
                reversal(sign, Gear.HIGH);
                reversal(sign, Gear.MAX);
            }
            for (Drivetrain build : Drivetrain.values()) {
                drive(build);
                for (Gear gear : new Gear[]{Gear.HIGH, Gear.MAX}) {
                    stall(build, gear);
                    for (int sign : new int[]{1, -1}) {
                        steering(build, gear, sign, 0, 0.85, 0.85);
                        steering(build, gear, sign, 0, 1.10, 1.10);
                        steering(build, gear, sign, 0, 1.06, 1.10);
                        for (double turn : new double[]{0, -0.12, 0.12}) {
                            steering(build, gear, sign, turn, 0.85, 0.91);
                        }
                    }
                }
            }
            System.out.println("High and Max PIDF, steering, load mismatch, reversals, stops and logs passed.");
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Velocity controller check failed", error);
        }
    }

    private static void terms() {
        try {
            VelocityPidf loop = new VelocityPidf(new VelocityGains(0.5, 1, 0.01, 1));
            double free = FREE_TICKS_PER_SEC;
            double e = Math.min(0.02, SOFTWARE_I_ZONE / 4);
            double first = 0.2 + 2 * e, second = first + e;
            loop.update(first * free, first * free, 0.2 * free, 0, DT);
            assert Math.abs(loop.power - (first + e + 2 * e * DT)) < 1e-8;
            loop.update(second * free, second * free, 0.2 * free, 0, DT);
            assert Math.abs(loop.power - (second + 1.5 * e + 5 * e * DT)) < 1e-8 : "D reacted to target";
            loop.update(second * free, second * free, (0.2 + e) * free, 0, DT);
            double d = 0.01 * e / (SOFTWARE_D_FILTER_S + DT);
            assert Math.abs(loop.power - (second + e + 7 * e * DT - d)) < 1e-8;
            loop.update(second * free, second * free, (second + 1.1) * free, 0, DT);
            assert loop.integral == 0 : "Large error crossed zero while unwinding";
            loop.update(0, 0, free, 0, DT);
            assert loop.power == 0 && loop.integral == 0 && !loop.saturated;
            loop.update(0.3 * free, 0.3 * free, (0.3 - SOFTWARE_I_ZONE - e) * free, 0.04, DT);
            assert loop.integral == 0 && Math.abs(loop.power - (0.34 + 0.5 * (SOFTWARE_I_ZONE + e))) < 1e-8;
            for (int i = 0; i < 100; i++) loop.update(free, free, 0, 0, DT);
            assert loop.power == 1 && loop.saturated && loop.integral == 0 : "Windup at full power";
            loop.update(0.05 * free, 0.05 * free, 0.95 * free, 0, DT);
            assert loop.power == 0 : "Overspeed must not reverse the chain";
            loop.update(-0.2 * free, -0.2 * free, -0.2 * free, 0, DT);
            assert Math.abs(loop.power + 0.2) < 1e-8 : "Stale PID state after reversal";
            for (double bad : new double[]{0, -DT, Double.NaN, LOOP_GAP_S + DT}) {
                try {
                    loop.update(100, 100, 0, 0, bad);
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

    private static void loadedMotor(int sign) {
        try {
            VelocityPidf loop = new VelocityPidf(TEST_GAINS);
            double actual = 0;
            for (double fraction : new double[]{0.4, 1.0, 0.3}) {
                double target = sign * fraction * FREE_TICKS_PER_SEC;
                for (int step = 0; step < 5 / DT; step++) {
                    double dt = DT * (step % 2 == 0 ? 0.75 : 1.25);
                    loop.update(target, target, actual, 0, dt);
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

    // Isolate both ramp terms from PID and full-power matching. The simulated
    // encoders follow the plan exactly one sample later.
    private static void rampFeedforward(int sign) throws IOException {
        try {
            DriveController drive = new DriveController(Drivetrain.CHAIN_6WD, VelocityMode.SOFTWARE_PIDF);
            DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
            double[] read = new double[WHEELS.length];
            for (int i = 0; i < drive.software.length; i++) {
                drive.software[i] = new VelocityPidf(new VelocityGains(0, 0, 0, 1));
            }
            drive.update(wish, read, 0, Double.NaN, DT);
            wish.drive = 0.8 * sign;
            boolean boosted = false, reduced = false;
            for (boolean braking : new boolean[]{false, true}) {
                wish.precisionHeld = braking;
                for (int step = 0; step < 2 / DT; step++) {
                    drive.update(wish, read, 0, Double.NaN, DT);
                    for (int i = 0; i < read.length; i++) {
                        double extra = sign * (drive.software[i].power - drive.targetTps[i] / FREE_TICKS_PER_SEC);
                        if (Math.abs(read[i]) < CHAIN_TAKEUP_MPS * drive.build.ticksPerMetre[i]
                                || drive.targetTps[i] == read[i]) {
                            assert Math.abs(extra) < 1e-8 : "Ramp power during take-up or steady travel";
                        }
                        assert braking ? extra <= 1e-8 : extra >= -1e-8;
                        boosted |= extra > 1e-8;
                        reduced |= extra < -1e-8;
                        read[i] = drive.targetTps[i];
                    }
                }
            }
            assert boosted == (SOFTWARE_ACCEL_FF_S > 0) : "Acceleration feedforward";
            assert reduced == (SOFTWARE_BRAKE_FF_S > 0) : "Braking feedforward";
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Ramp feedforward direction " + sign, error);
        }
    }

    // Accelerate in High, turn both ways without lifting, then return to straight.
    // Only motor power drives this simulation. Feed back rounded encoder readings.
    private static void rollingTurns(int sign, double leftMax, double rightMax,
                                     double lag, int delayedSamples) throws IOException {
        try {
            Drivetrain build = Drivetrain.CHAIN_6WD;
            DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
            DriveController drive = new DriveController(build, VelocityMode.SOFTWARE_PIDF);
            double[][] samples = new double[delayedSamples + 1][WHEELS.length];
            int index = 0;
            double[] speed = new double[WHEELS.length];
            for (int i = 0; i < drive.software.length; i++) drive.software[i] = new VelocityPidf(TEST_GAINS);
            drive.update(wish, samples[index], 0, Double.NaN, DT);
            wish.drive = sign;
            double straight = Math.min(leftMax, rightMax) * drive.nominalWheelMps;
            double response = 1 - Math.exp(-DT / lag);
            for (int turn : new int[]{0, 1, -1, 0}) {
                wish.turn = turn;
                int outside = turn * sign > 0 ? LEFT : RIGHT;
                for (int step = 0; step < 4 / DT; step++) {
                    double[] read = samples[index];
                    index = (index + 1) % samples.length;
                    drive.update(wish, read, Double.NaN, Double.NaN, DT);
                    assert drive.mode == DriversWish.Mode.ARC;
                    if (turn != 0 && step * DT > 0.20) {
                        assert turn * drive.measuredYaw > 0 : "Steering did not change direction promptly";
                    }
                    if (step * DT > 3) {
                        assert sign * drive.measuredForward > 0.80 * straight : "Excess speed loss";
                        assert Math.abs(drive.measuredYaw - drive.targetYaw) < 0.08 : "Turn rate lost under load";
                        if (turn == 0) {
                            assert Math.abs(sign * drive.measuredForward - straight) < 0.01;
                        } else {
                            assert turn * drive.measuredYaw > 1 : "Kept speed by ignoring steering";
                            assert sign * drive.software[outside].power > 0.97 : "Outside chain backed off";
                            assert Math.abs(drive.targetYaw) <= drive.arcYawLimit;
                        }
                    }
                    for (Wheel wheel : WHEELS) {
                        int i = wheel.ordinal();
                        double full = (wheel.left ? leftMax : rightMax) * drive.nominalWheelMps;
                        speed[i] += (full * drive.software[i].power - speed[i]) * response;
                        read[i] = Math.round(speed[i] * build.ticksPerMetre[i]);
                    }
                }
            }
            wish.drive = 0;
            drive.update(wish, samples[index], 0, Double.NaN, DT);
            for (VelocityPidf loop : drive.software) assert loop.power == 0 && loop.integral == 0;
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("High-speed steering " + sign + " loads " + leftMax + "/" + rightMax, error);
        }
    }

    private static void reversal(int sign, Gear gear) throws IOException {
        try {
            Drivetrain build = Drivetrain.CHAIN_6WD;
            DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
            wish.gear = gear;
            DriveController drive = new DriveController(build, VelocityMode.SOFTWARE_PIDF);
            double[] read = new double[WHEELS.length];
            drive.update(wish, read, 0, Double.NaN, DT);
            wish.drive = sign;
            for (int i = 0; i < 2 / DT; i++) {
                drive.update(wish, read, 0, Double.NaN, DT);
                for (int j = 0; j < read.length; j++) {
                    double mps = Math.min(0.9 * drive.nominalWheelMps, sign * drive.targetTps[j] / build.ticksPerMetre[j]);
                    read[j] = sign * mps * build.ticksPerMetre[j];
                }
            }
            assert sign * drive.measuredForward > 0.8 * drive.nominalWheelMps;
            wish.drive = -sign;
            // First update must brake. One chain slows sooner, the other needs
            // longer than FAULT_TIME_S in total but continues to make progress.
            int interval = (int) (0.75 * FAULT_TIME_S / DT);
            for (int step = 0; step < 2 * interval; step++) {
                if (step == 1) read[LEFT] = 0;
                if (step == interval) read[RIGHT] *= BRAKE_PROGRESS_RATIO * 0.95;
                drive.update(wish, read, 0, Double.NaN, DT);
                for (VelocityPidf loop : drive.software) {
                    assert loop.power == 0 && loop.goalTps == 0 && loop.integral == 0 : "Late or uneven braking";
                }
            }
            read[RIGHT] = sign * 0.9 * CHAIN_REVERSAL_MAX_MPS * build.ticksPerMetre[RIGHT];
            drive.update(wish, read, 0, Double.NaN, DT);
            for (VelocityPidf loop : drive.software) assert sign * loop.power < 0 : "Reversal did not resume";
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError(gear + " chain reversal " + sign, error);
        }
    }

    // At full throttle two equally loaded chains can both use 100%. With unequal
    // loads, preserve the requested turn even if neither can reach free speed.
    private static void steering(Drivetrain build, Gear gear, int sign, double turn,
                                 double leftFraction, double rightFraction) throws IOException {
        try {
            DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
            wish.gear = gear;
            DriveController drive = new DriveController(build, VelocityMode.SOFTWARE_PIDF);
            double[] read = new double[WHEELS.length], speed = new double[WHEELS.length];
            boolean matched = leftFraction == rightFraction;
            for (int i = 0; i < drive.software.length; i++) {
                drive.software[i] = new VelocityPidf(TEST_GAINS);
            }
            drive.update(wish, read, 0, Double.NaN, DT);
            wish.drive = sign;
            wish.turn = turn;
            wish.mode = DriversWish.Mode.ARC;
            for (int step = 0; step < 6 / DT; step++) {
                drive.update(wish, read, Double.NaN, Double.NaN, DT);
                if (step == 0 && turn == 0 && gear == Gear.MAX) {
                    for (VelocityPidf loop : drive.software) assert loop.power == sign : "Max launch power";
                }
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
                // High ramps down into precision. Max applies it in one update.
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
                    if (gear == Gear.MAX) {
                        assert Math.abs(next - drive.nominalWheelMps * PRECISION_SCALE) < resolution;
                    } else {
                        assert next <= previous + resolution && previous - next <= MAX_BRAKE_MPS2 * DT + 1e-8;
                    }
                    previous = next;
                    System.arraycopy(drive.targetTps, 0, read, 0, read.length);
                }
                assert Math.abs(previous - drive.nominalWheelMps * PRECISION_SCALE) < resolution;
            }
            wish.stopped = true;
            drive.update(wish, read, Double.NaN, Double.NaN, DT);
            for (VelocityPidf loop : drive.software) assert loop.power == 0 && loop.goalTps == 0;
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Full throttle " + build + " " + gear + " direction " + sign + " turn " + turn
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

    private static void stall(Drivetrain build, Gear gear) throws IOException {
        DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
        wish.gear = gear;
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
