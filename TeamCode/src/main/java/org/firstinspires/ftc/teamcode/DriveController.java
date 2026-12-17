package org.firstinspires.ftc.teamcode;

import java.util.Arrays;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;
import static org.firstinspires.ftc.teamcode.DriversWish.Mode;

/**
 * One update per sample. All wheel signals are positive forward, yaw is positive clockwise.
 * The chassis turn-rate loop feeds either hub or software velocity control per motor.
 */
final class DriveController {
    enum State { CENTRE_STICKS, READY, DRIVING, STOP_HELD, CONFLICT, LOOP_GAP }

    // Chassis plan after ramping. motorGoalTps() includes any full-power compensation.
    final double[] targetTps = new double[WHEELS.length];
    final Drivetrain build;
    final VelocityMode velocityMode;
    final VelocityPidf[] software = new VelocityPidf[WHEELS.length];
    final double nominalWheelMps, maxYaw;
    State state = State.CENTRE_STICKS;
    Mode mode = Mode.AUTO;
    double measuredForward, measuredYaw, encoderYaw, targetYaw, commandedYaw;
    final CrabDrive crab = new CrabDrive();
    boolean limited;

    private final double[] faultSeconds = new double[WHEELS.length];
    private final double[] faultTicks = new double[WHEELS.length];
    private final double[] measuredMps = new double[WHEELS.length];
    private final double[] reversalSeconds = new double[WHEELS.length];
    private final double longitudinalLimit, lateralLimit;
    private boolean armed;
    private double left, right, filteredYaw, integral, settledSeconds;

    DriveController(Drivetrain build, VelocityMode velocityMode) {
        try {
            DriveConstants.validate(build, velocityMode);
            this.build = build;
            this.velocityMode = velocityMode;
            // Reference for stick scaling. Full straight software throttle can exceed it.
            double speed = Double.POSITIVE_INFINITY;
            for (Wheel wheel : WHEELS) {
                if (velocityMode == VelocityMode.SOFTWARE_PIDF) {
                    software[wheel.ordinal()] = new VelocityPidf(wheel.left ? SOFTWARE_LEFT_PIDF : SOFTWARE_RIGHT_PIDF);
                }
                double ticks = build.ticksPerMetre[wheel.ordinal()];
                speed = Math.min(speed, FREE_TICKS_PER_SEC / ticks);
            }
            nominalWheelMps = speed;
            // The roller furthest from the traction axle has the highest sideways speed.
            maxYaw = Math.min(MAX_YAW_RAD_S, Math.min(MAX_ROLLER_MPS / build.rollerArmM, 2 * speed / build.trackM));
            double tipScale = GRAVITY_MPS2 * TIP_MARGIN / build.cgHeightM;
            longitudinalLimit = tipScale * (WHEELBASE_M / 2 - Math.abs(build.cgForwardM));
            lateralLimit = Math.min(MAX_LATERAL_MPS2, tipScale * (build.trackM / 2 - Math.abs(build.cgRightM)));
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Drive setup: " + error.getMessage(), error);
        }
    }

    /** Pass NaN for unavailable IMU readings. The first active sample must be neutral. */
    void update(DriversWish wish, double[] measuredTps, double imuYaw, double imuHeading, double dt) {
        try {
            observe(measuredTps, imuYaw);
            boolean neutral = wish.drive == 0 && wish.turn == 0 && wish.crabSide == 0;
            if (wish.stopped || wish.conflict || !(dt > 0 && dt <= LOOP_GAP_S)) {
                armed = false;
                wish.updateGear(false);
                brake(wish.stopped ? State.STOP_HELD : wish.conflict ? State.CONFLICT : State.LOOP_GAP);
                return;
            }
            if (neutral && wish.sticksNeutral) armed = true;
            if (wish.updateGear(armed)) integral = settledSeconds = 0;
            if (armed && wish.mode == Mode.CRAB) {
                crab.update(wish, mode != Mode.CRAB, imuHeading, measuredYaw, measuredForward, nominalWheelMps, maxYaw, dt);
            }
            if (!armed || neutral || (wish.mode.pivot && wish.turn == 0)) {
                brake(armed ? State.READY : State.CENTRE_STICKS);
                if (armed) mode = wish.mode;
                return;
            }
            checkEncoders(measuredTps, dt);
            plan(wish, dt);
            if (velocityMode == VelocityMode.SOFTWARE_PIDF) controlMotors(measuredTps, dt);
            state = State.DRIVING;
        } catch (RuntimeException error) {
            armed = false;
            brake(State.CENTRE_STICKS);
            throw new IllegalStateException("Drive stopped: " + error.getMessage(), error);
        }
    }

    double motorGoalTps(int i) {
        try {
            return velocityMode == VelocityMode.SOFTWARE_PIDF ? software[i].goalTps : targetTps[i];
        } catch (RuntimeException error) {
            throw new IllegalStateException("Motor goal unavailable for index " + i, error);
        }
    }

    // When one side is flat out, keep the requested speed difference by taking its
    // shortfall off the other side. Leave the chassis plan intact for the next ramp.
    private void controlMotors(double[] measuredTps, double dt) {
        try {
            int l = Wheel.BACK_LEFT.ordinal(), r = Wheel.BACK_RIGHT.ordinal();
            double goalL = targetTps[l], goalR = targetTps[r];
            if (left * right > 0) {
                double sign = Math.signum(left);
                boolean fullL = software[l].power == sign, fullR = software[r].power == sign;
                double lossL = sign * (left - measuredMps[l]);
                double lossR = sign * (right - measuredMps[r]);
                // If both are at full power, only trim for a meaningful mismatch.
                // Never reverse a motor, change a pivot or trim a stationary chain.
                if (fullL && lossL > 0 && (!fullR || lossL > lossR + SOFTWARE_MATCH_TOLERANCE_MPS)) {
                    goalR = sign * Math.max(0, Math.abs(right) - lossL) * build.ticksPerMetre[r];
                } else if (fullR && lossR > 0 && (!fullL || lossR > lossL + SOFTWARE_MATCH_TOLERANCE_MPS)) {
                    goalL = sign * Math.max(0, Math.abs(left) - lossR) * build.ticksPerMetre[l];
                }
            }
            software[l].update(goalL, measuredTps[l], dt);
            software[r].update(goalR, measuredTps[r], dt);
            limited |= software[l].saturated || software[r].saturated || goalL != targetTps[l] || goalR != targetTps[r];
        } catch (RuntimeException error) {
            throw new IllegalStateException("Motor velocity control failed", error);
        }
    }

    private void observe(double[] measured, double imuYaw) {
        try {
            for (Wheel wheel : WHEELS) {
                int i = wheel.ordinal();
                measuredMps[i] = measured[i] / build.ticksPerMetre[i];
                if (!Double.isFinite(measuredMps[i])) throw new IllegalArgumentException("Bad velocity on " + wheel);
            }
            double leftMps = measuredMps[Wheel.BACK_LEFT.ordinal()];
            double rightMps = measuredMps[Wheel.BACK_RIGHT.ordinal()];
            measuredForward = (leftMps + rightMps) / 2;
            encoderYaw = (leftMps - rightMps) / build.trackM;
            measuredYaw = Double.isNaN(imuYaw) ? encoderYaw : imuYaw;
            if (!Double.isFinite(measuredYaw)) throw new IllegalArgumentException("Bad yaw rate");
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Sensor input: " + error.getMessage(), error);
        }
    }

    // Compare each encoder with the last command, before publishing a new one.
    private void checkEncoders(double[] measured, double dt) {
        try {
            for (Wheel wheel : WHEELS) {
                int i = wheel.ordinal();
                // The hub rounds to integer ticks/s. At low speed allow enough time for
                // several encoder counts instead of ignoring small commands indefinitely.
                double command = velocityMode == VelocityMode.SOFTWARE_PIDF ? motorGoalTps(i)
                        : Math.round(FORWARD_SIGN * targetTps[i]) * FORWARD_SIGN;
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

    private void plan(DriversWish wish, double dt) {
        try {
            double scale = wish.speedScale();
            double speed = nominalWheelMps * scale;
            double forward = wish.drive * speed;
            boolean tank = wish.layout == DriversWish.Layout.TANK;
            double yaw = wish.turn * (tank ? 2 * speed / build.trackM : maxYaw * scale);
            Mode selected = wish.mode == Mode.AUTO ? automatic(wish, forward, yaw) : wish.mode;
            boolean pivotChanged = selected != mode;
            mode = selected;

            double halfTrack = build.trackM / 2;
            double pivotRight = mode.side * halfTrack;
            double yawLimit = maxYaw;
            if (mode == Mode.CRAB) {
                forward = crab.forwardMps;
                yaw = crab.yawRadS;
            } else if (mode.pivot) {
                yawLimit = Math.min(yawLimit, nominalWheelMps / (halfTrack + Math.abs(pivotRight)));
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
            if (mode.pivot) {
                forward = corrected * pivotRight;
            } else if (mode == Mode.ARC && tank && Math.abs(wish.drive) == Math.abs(wish.turn)) {
                // A centred tank stick must stay stopped even when the yaw loop adds effort.
                forward = corrected * Math.signum(wish.drive * wish.turn) * halfTrack;
            }
            double outputScale = fit(forward, corrected, speed, yawLimit);
            limited = feasible < 1 || outputScale < 1;
            double differential = corrected * halfTrack;
            double nextLeft = (forward + differential) * outputScale;
            double nextRight = (forward - differential) * outputScale;
            if (velocityMode == VelocityMode.SOFTWARE_PIDF && mode == Mode.ARC
                    && wish.gear == Gear.HIGH && !wish.precisionHeld && Math.abs(wish.drive) == 1 && wish.turn == 0) {
                // At full straight stick keep asking for one acceleration step beyond
                // the slower side's measured speed, even on a faster-than-rated run.
                // Add the same amount to both sides to preserve the yaw correction.
                double leadL = wish.drive * (measuredMps[Wheel.BACK_LEFT.ordinal()] - nextLeft);
                double leadR = wish.drive * (measuredMps[Wheel.BACK_RIGHT.ordinal()] - nextRight);
                double step = Math.min(longitudinalLimit, MAX_ACCEL_MPS2) * Math.min(dt, MAX_RAMP_DT_S);
                double extra = wish.drive * Math.max(0, Math.min(leadL, leadR) + step);
                nextLeft += extra;
                nextRight += extra;
            }
            ramp(nextLeft, nextRight, yawLimit, dt);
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
            return Math.min(1 / ratio, lateralScale(forward, yaw));
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not bound chassis speed", error);
        }
    }

    private double lateralScale(double forward, double yaw) {
        try {
            double cgSpeed = Math.hypot(forward - yaw * build.cgRightM, yaw * (build.cgForwardM - build.pivotForwardM));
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

    // A zero command does not mean the chain has stopped. If it is still moving
    // quickly the other way, let the hub brake before loading the opposite run.
    private boolean waitForChain(Wheel wheel, double current, double next, double dt) {
        try {
            int i = wheel.ordinal();
            double threshold = Math.max(CHAIN_TAKEUP_MPS, CHAIN_REVERSAL_RATIO * Math.abs(next));
            boolean waiting = current == 0 && measuredMps[i] * next < 0 && Math.abs(measuredMps[i]) > threshold;
            reversalSeconds[i] = waiting ? reversalSeconds[i] + dt : 0;
            if (reversalSeconds[i] >= FAULT_TIME_S) {
                throw new IllegalStateException(wheel + " did not slow before reversal");
            }
            return waiting;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Chain brake: " + error.getMessage(), error);
        }
    }

    // Interpolate both sides by the same fraction. This keeps pivots centred through acceleration.
    private void ramp(double nextLeft, double nextRight, double yawLimit, double dt) {
        try {
            if (build == Drivetrain.CHAIN_6WD) {
                boolean holdLeft = waitForChain(Wheel.BACK_LEFT, left, nextLeft, dt);
                boolean holdRight = waitForChain(Wheel.BACK_RIGHT, right, nextRight, dt);
                if (holdLeft || holdRight) {
                    // The moving side must also respect the turn limit with its partner stopped.
                    double cap = yawLimit * build.trackM;
                    nextLeft = holdLeft ? 0 : Math.copySign(Math.min(cap, Math.abs(nextLeft)), nextLeft);
                    nextRight = holdRight ? 0 : Math.copySign(Math.min(cap, Math.abs(nextRight)), nextRight);
                    limited = true;
                }
            }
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
            } else {
                left = nextLeft;
                right = nextRight;
            }
            // A ramp between valid endpoints or a held chain can exceed the lateral limit.
            double trim = lateralScale((left + right) / 2, (left - right) / build.trackM);
            left *= trim;
            right *= trim;
            commandedYaw = (left - right) / build.trackM;
            for (Wheel wheel : WHEELS) {
                double tps = (wheel.left ? left : right) * build.ticksPerMetre[wheel.ordinal()];
                if (!Double.isFinite(tps)) throw new IllegalStateException("Bad target on " + wheel);
                targetTps[wheel.ordinal()] = tps;
            }
        } catch (RuntimeException error) {
            throw new IllegalStateException("Wheel targets: " + error.getMessage(), error);
        }
    }

    private void brake(State reason) {
        try {
            state = reason;
            mode = Mode.AUTO;
            limited = false;
            left = right = targetYaw = commandedYaw = integral = settledSeconds = 0;
            filteredYaw = measuredYaw;
            Arrays.fill(targetTps, 0);
            if (velocityMode == VelocityMode.SOFTWARE_PIDF) {
                for (VelocityPidf loop : software) loop.reset();
            }
            Arrays.fill(faultSeconds, 0);
            Arrays.fill(faultTicks, 0);
            Arrays.fill(reversalSeconds, 0);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not reset drive controller", error);
        }
    }
}
