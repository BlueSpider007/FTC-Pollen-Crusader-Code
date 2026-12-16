package org.firstinspires.ftc.teamcode;

import java.util.Arrays;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;
import static org.firstinspires.ftc.teamcode.DriversWish.Mode;

/**
 * One update per sample. All wheel signals are positive forward, yaw is positive clockwise.
 * The hub closes one velocity loop per motor. This loop controls chassis turn rate.
 */
final class DriveController {
    enum State { CENTRE_STICKS, READY, DRIVING, STOP_HELD, CONFLICT, LOOP_GAP }

    final double[] targetTps = new double[WHEELS.length];
    final Drivetrain build;
    final double maxWheelMps, maxYaw;
    State state = State.CENTRE_STICKS;
    Mode mode = Mode.AUTO;
    Wheel coast;
    double measuredForward, measuredYaw, encoderYaw, targetYaw, commandedYaw;
    boolean limited;

    private final double[] faultSeconds = new double[WHEELS.length];
    private final double[] faultTicks = new double[WHEELS.length];
    private final double longitudinalLimit, lateralLimit;
    private boolean armed;
    private double left, right, filteredYaw, integral, settledSeconds;

    DriveController(Drivetrain build) {
        try {
            DriveConstants.validate(build);
            this.build = build;
            double speed = MAX_WHEEL_MPS;
            for (Wheel wheel : build.motors) {
                double ticks = build.ticksPerMetre[wheel.ordinal()];
                speed = Math.min(speed, FREE_TICKS_PER_SEC * USABLE_RPM_FRACTION / ticks);
            }
            maxWheelMps = speed;
            // The roller furthest from the traction axle has the highest sideways speed.
            maxYaw = Math.min(MAX_YAW_RAD_S, Math.min(MAX_ROLLER_MPS / build.rollerArmM, 2 * speed / build.trackM));
            double tipScale = GRAVITY_MPS2 * TIP_MARGIN / build.cgHeightM;
            longitudinalLimit = tipScale * (WHEELBASE_M / 2 - Math.abs(build.cgForwardM));
            lateralLimit = Math.min(MAX_LATERAL_MPS2, tipScale * (build.trackM / 2 - Math.abs(build.cgRightM)));
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Drive setup: " + error.getMessage(), error);
        }
    }

    /** Pass NaN for imuYaw when no IMU is available. The first active sample must be neutral. */
    void update(DriversWish wish, double[] measuredTps, double imuYaw, double dt) {
        try {
            observe(measuredTps, imuYaw);
            boolean neutral = wish.drive == 0 && wish.turn == 0;
            if (wish.stopped || wish.conflict || !(dt > 0 && dt <= LOOP_GAP_S)) {
                armed = false;
                wish.updateGear(false);
                brake(wish.stopped ? State.STOP_HELD : wish.conflict ? State.CONFLICT : State.LOOP_GAP);
                return;
            }
            if (neutral) armed = true;
            if (wish.updateGear(armed)) integral = settledSeconds = 0;
            if (!armed || neutral || (wish.mode != Mode.AUTO && wish.mode != Mode.ARC && wish.turn == 0)) {
                brake(armed ? State.READY : State.CENTRE_STICKS);
                mode = physicalPivot(wish.mode);
                return;
            }
            checkEncoders(measuredTps, dt);
            plan(wish, dt);
            state = State.DRIVING;
        } catch (RuntimeException error) {
            armed = false;
            brake(State.CENTRE_STICKS);
            throw new IllegalStateException("Drive stopped: " + error.getMessage(), error);
        }
    }

    private void observe(double[] measured, double imuYaw) {
        try {
            double leftSum = 0, rightSum = 0;
            for (Wheel wheel : build.motors) {
                int i = wheel.ordinal();
                double mps = measured[i] / build.ticksPerMetre[i];
                if (!Double.isFinite(mps)) throw new IllegalArgumentException("Bad velocity on " + wheel);
                if (wheel.left) leftSum += mps;
                else rightSum += mps;
            }
            measuredForward = (leftSum + rightSum) / build.motors.length;
            encoderYaw = 2 * (leftSum - rightSum) / (build.motors.length * build.trackM);
            measuredYaw = Double.isNaN(imuYaw) ? encoderYaw : imuYaw;
            if (!Double.isFinite(measuredYaw)) throw new IllegalArgumentException("Bad yaw rate");
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Sensor input: " + error.getMessage(), error);
        }
    }

    // Compare each encoder with the last command, before publishing a new one.
    private void checkEncoders(double[] measured, double dt) {
        try {
            for (Wheel wheel : build.motors) {
                int i = wheel.ordinal();
                // The hub rounds to integer ticks/s. At low speed allow enough time for
                // several encoder counts instead of ignoring small commands indefinitely.
                double command = Math.round(FORWARD_SIGN * targetTps[i]) * FORWARD_SIGN;
                boolean stalled = command != 0 && measured[i] / command < FAULT_MIN_RATIO;
                faultSeconds[i] = stalled ? faultSeconds[i] + dt : 0;
                faultTicks[i] = stalled ? faultTicks[i] + Math.abs(command) * dt : 0;
                if (faultSeconds[i] >= FAULT_TIME_S && faultTicks[i] >= FAULT_MIN_TICKS) {
                    throw new IllegalStateException(wheel + " stalled, reversed or missing encoder");
                }
            }
        } catch (RuntimeException error) {
            throw new IllegalStateException("Wheel feedback: " + error.getMessage(), error);
        }
    }

    // Both ends of a chain share the middle tyre's longitudinal speed and brake.
    private Mode physicalPivot(Mode requested) {
        try {
            if (requested.side == 0 || build == Drivetrain.FOUR_OMNI) return requested;
            if (build == Drivetrain.CHAIN_6WD) return requested.side < 0 ? Mode.LEFT_SIDE : Mode.RIGHT_SIDE;
            return requested.side < 0 ? Mode.BACK_LEFT : Mode.BACK_RIGHT;
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Invalid pivot for " + build, error);
        }
    }

    private void plan(DriversWish wish, double dt) {
        try {
            double scale = wish.speedScale();
            double speed = maxWheelMps * scale;
            double forward = wish.drive * speed;
            boolean tank = wish.layout == DriversWish.Layout.TANK;
            double yaw = wish.turn * (tank ? 2 * speed / build.trackM : maxYaw * scale);
            Mode selected = physicalPivot(wish.mode == Mode.AUTO ? automatic(wish, forward, yaw) : wish.mode);
            boolean pivotChanged = selected != mode;
            mode = selected;

            double halfTrack = build.trackM / 2;
            double pivotRight = mode.side * halfTrack;
            double yawLimit = mode.corner == null ? maxYaw : Math.min(maxYaw, MAX_ROLLER_MPS / WHEELBASE_M);
            if (mode != Mode.ARC) {
                yawLimit = Math.min(yawLimit, maxWheelMps / (halfTrack + Math.abs(pivotRight)));
                if (wish.mode != Mode.AUTO) yaw = wish.turn * yawLimit * scale;
                forward = yaw * pivotRight;
            }
            // The tank layout already scales the two sticks independently.
            yawLimit = tank && mode == Mode.ARC ? Math.min(yawLimit, MAX_YAW_RAD_S * scale) : yawLimit * scale;
            // At speed a sharp command can demand too much lateral acceleration before braking.
            if (Math.abs(measuredForward) * yawLimit > lateralLimit) {
                yawLimit = lateralLimit / Math.abs(measuredForward);
            }
            double feasible = fit(forward, yaw, speed, yawLimit);
            forward *= feasible;
            if (pivotChanged || Math.signum(targetYaw) != Math.signum(yaw)
                    || Math.abs(targetYaw - yaw * feasible) > YAW_CHANGE_RAD_S) {
                integral = settledSeconds = 0;
            }
            targetYaw = yaw * feasible;
            double corrected = targetYaw + yawCorrection(forward, dt);
            if (mode != Mode.ARC) {
                forward = corrected * pivotRight;
            } else if (tank && Math.abs(wish.drive) == Math.abs(wish.turn)) {
                // A centred tank stick must stay stopped even when the yaw loop adds effort.
                forward = corrected * Math.signum(wish.drive * wish.turn) * halfTrack;
            }
            double outputScale = fit(forward, corrected, speed, yawLimit);
            limited = feasible < 1 || outputScale < 1;
            double differential = corrected * halfTrack;
            ramp((forward + differential) * outputScale, (forward - differential) * outputScale, dt);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Planning " + mode + ": " + error.getMessage(), error);
        }
    }

    /** Only snap when the sticks already describe a near-centre or near-stationary-side turn. */
    private Mode automatic(DriversWish wish, double forward, double yaw) {
        try {
            if (Math.abs(wish.turn) < AUTO_MIN_TURN) return Mode.ARC;
            double ratio = forward / (yaw * build.trackM / 2);
            double centreBand = AUTO_CENTRE_BAND + (mode == Mode.CENTER ? AUTO_HYSTERESIS : 0);
            if (Math.abs(ratio) <= centreBand) return Mode.CENTER;
            boolean rightSide = ratio > 0;
            boolean sameSide = mode.side * ratio > 0;
            double sideBand = AUTO_SIDE_BAND + (sameSide ? AUTO_HYSTERESIS : 0);
            if (Math.abs(Math.abs(ratio) - 1) > sideBand) return Mode.ARC;
            if (build == Drivetrain.FOUR_OMNI && wish.precisionHeld
                    && Math.max(Math.abs(forward), Math.abs(measuredForward)) <= AUTO_CORNER_MAX_MPS) {
                if (forward > 0) return rightSide ? Mode.FRONT_RIGHT : Mode.FRONT_LEFT;
                return rightSide ? Mode.BACK_RIGHT : Mode.BACK_LEFT;
            }
            return rightSide ? Mode.RIGHT_SIDE : Mode.LEFT_SIDE;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Automatic pivot selection failed", error);
        }
    }

    /** Uniformly scale both sides to preserve curvature. Centripetal demand scales quadratically. */
    private double fit(double forward, double yaw, double speed, double yawLimit) {
        try {
            double peak = Math.abs(forward) + Math.abs(yaw) * build.trackM / 2;
            double ratio = Math.max(1, Math.max(peak / speed, Math.abs(yaw) / yawLimit));
            double pivotForward = build.pivotForwardM;
            if (mode.corner != null) pivotForward = (mode.corner.front ? 1 : -1) * WHEELBASE_M / 2;
            return Math.min(1 / ratio, lateralScale(forward, yaw, pivotForward));
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not bound chassis speed", error);
        }
    }

    private double lateralScale(double forward, double yaw, double pivotForward) {
        try {
            double cgSpeed = Math.hypot(forward - yaw * build.cgRightM, yaw * (build.cgForwardM - pivotForward));
            double acceleration = Math.abs(yaw) * cgSpeed;
            return acceleration > lateralLimit ? Math.sqrt(lateralLimit / acceleration) : 1;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not bound turning acceleration", error);
        }
    }

    // Bounded PID on yaw rate. Differentiate the measurement to avoid a kick on stick changes.
    private double yawCorrection(double forward, double dt) {
        try {
            double derivative = (measuredYaw - filteredYaw) / (YAW_FILTER_S + dt);
            filteredYaw += dt * derivative;
            double error = targetYaw - filteredYaw;
            double reference = targetYaw == 0 ? 2 * Math.abs(forward) / build.trackM : Math.abs(targetYaw);
            double bound = Math.min(MAX_YAW_CORRECTION_RAD_S, reference * MAX_CORRECTION_FRACTION);
            double pd = YAW_KP * error - YAW_KD * derivative;
            settledSeconds = limited ? 0 : settledSeconds + dt;
            if ((settledSeconds >= YAW_SETTLE_S && Math.abs(pd + integral) < bound) || error * integral < 0) {
                integral = Math.max(-MAX_YAW_INTEGRAL_RAD_S,
                        Math.min(MAX_YAW_INTEGRAL_RAD_S, integral + error * YAW_KI * dt));
            }
            return Math.max(-bound, Math.min(bound, pd + integral));
        } catch (RuntimeException error) {
            throw new IllegalStateException("Yaw control failed", error);
        }
    }

    // Limit only the chain taking up slack. A stationary inside wheel must not slow the
    // outside wheel for the entire pivot. Stops and faults bypass this ramp.
    private double takeupFraction(double current, double target, double dt) {
        try {
            if (Math.abs(current) >= CHAIN_TAKEUP_MPS || Math.abs(target) <= Math.abs(current)) return 1;
            return Math.min(1, CHAIN_TAKEUP_ACCEL_MPS2 * dt / Math.abs(target - current));
        } catch (RuntimeException error) {
            throw new IllegalStateException("Chain acceleration limit failed", error);
        }
    }

    // Interpolate both sides by the same fraction. This keeps pivots centred through acceleration.
    private void ramp(double nextLeft, double nextRight, double dt) {
        try {
            boolean braking = Math.abs(nextLeft) <= Math.abs(left) && Math.abs(nextRight) <= Math.abs(right);
            double acceleration = Math.min(longitudinalLimit, braking ? MAX_BRAKE_MPS2 : MAX_ACCEL_MPS2);
            double change = Math.max(Math.abs(nextLeft - left), Math.abs(nextRight - right));
            double elapsed = Math.min(dt, MAX_RAMP_DT_S);
            double step = acceleration * elapsed;
            double fraction = change > step ? step / change : 1;
            double stopLeft = 1, stopRight = 1;
            if (build == Drivetrain.CHAIN_6WD) {
                fraction = Math.min(fraction, takeupFraction(left, nextLeft, elapsed));
                fraction = Math.min(fraction, takeupFraction(right, nextRight, elapsed));
                // Land exactly on zero for one command before loading the other chain run.
                if (left * nextLeft < 0) stopLeft = left / (left - nextLeft);
                if (right * nextRight < 0) stopRight = right / (right - nextRight);
                fraction = Math.min(fraction, Math.min(stopLeft, stopRight));
            }
            if (fraction < 1) {
                limited = true;
                left = fraction == stopLeft ? 0 : left + (nextLeft - left) * fraction;
                right = fraction == stopRight ? 0 : right + (nextRight - right) * fraction;
                // Two valid endpoint speeds can still exceed the lateral limit in between,
                // e.g. adding forward motion while slowing a fast spin on the centre tyres.
                double trim = lateralScale((left + right) / 2, (left - right) / build.trackM, build.pivotForwardM);
                left *= trim;
                right *= trim;
            } else {
                left = nextLeft;
                right = nextRight;
            }
            commandedYaw = (left - right) / build.trackM;
            coast = null;
            for (Wheel wheel : build.motors) {
                double tps = (wheel.left ? left : right) * build.ticksPerMetre[wheel.ordinal()];
                if (!Double.isFinite(tps)) throw new IllegalStateException("Bad target on " + wheel);
                targetTps[wheel.ordinal()] = tps;
                // Both inner wheels need zero longitudinal speed. Relax only the partner's brake.
                if (build == Drivetrain.FOUR_OMNI && mode.corner != null && wheel.left == mode.corner.left
                        && wheel != mode.corner && tps == 0) {
                    coast = wheel;
                }
            }
        } catch (RuntimeException error) {
            throw new IllegalStateException("Wheel targets: " + error.getMessage(), error);
        }
    }

    private void brake(State reason) {
        try {
            state = reason;
            mode = Mode.AUTO;
            coast = null;
            limited = false;
            left = right = targetYaw = commandedYaw = integral = settledSeconds = 0;
            filteredYaw = measuredYaw;
            Arrays.fill(targetTps, 0);
            Arrays.fill(faultSeconds, 0);
            Arrays.fill(faultTicks, 0);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not reset drive controller", error);
        }
    }
}
