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

    // Chassis plan before motor matching. Max bypasses the normal ramp.
    final double[] targetTps = new double[WHEELS.length];
    final Drivetrain build;
    final VelocityMode velocityMode;
    final VelocityPidf[] software = new VelocityPidf[WHEELS.length];
    final double nominalWheelMps, wheelYaw, maxYaw;
    State state = State.CENTRE_STICKS;
    Mode mode = Mode.AUTO;
    double measuredForward, measuredYaw, encoderYaw, targetYaw, commandedYaw, arcYawLimit;
    final CrabDrive crab = new CrabDrive();
    boolean limited;

    private final double[] faultSeconds = new double[WHEELS.length];
    private final double[] faultTicks = new double[WHEELS.length];
    private final double[] measuredMps = new double[WHEELS.length];
    private final double[] reversalSeconds = new double[WHEELS.length];
    private final double[] brakingFromMps = new double[WHEELS.length];
    private final double forwardAccelLimit, backwardAccelLimit, lateralLimit;
    private double leftFeedforward, rightFeedforward;
    private double matchTrimMps; // positive reduces the right goal, negative reduces the left
    private boolean armed;
    private double left, right, filteredYaw, integral, settledSeconds;

    DriveController(Drivetrain build, VelocityMode velocityMode) {
        try {
            DriveConstants.validate(build, velocityMode);
            this.build = build;
            this.velocityMode = velocityMode;
            // Reference for stick scaling. Full software throttle can exceed it.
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
            wheelYaw = 2 * speed / build.trackM; // full opposite wheel requests
            maxYaw = Math.min(MAX_YAW_RAD_S, Math.min(MAX_ROLLER_MPS / build.rollerArmM, wheelYaw));
            double tipScale = GRAVITY_MPS2 * TIP_MARGIN / build.cgHeightM;
            // Forward acceleration loads the rear axle. Braking from forward loads the front.
            forwardAccelLimit = tipScale * (WHEELBASE_M / 2 + build.cgForwardM);
            backwardAccelLimit = tipScale * (WHEELBASE_M / 2 - build.cgForwardM);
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
            double yawRange = wish.gear == Gear.MAX ? wheelYaw : maxYaw;
            if (armed && wish.mode == Mode.CRAB) {
                crab.update(wish, mode != Mode.CRAB, imuHeading, measuredYaw, measuredForward, nominalWheelMps, yawRange, dt);
            }
            if (!armed || neutral || (wish.mode.pivot && wish.turn == 0)) {
                brake(armed ? State.READY : State.CENTRE_STICKS);
                if (armed) mode = wish.mode;
                return;
            }
            checkEncoders(measuredTps, dt);
            plan(wish, yawRange, dt);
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
            double trim = 0;
            // During a reversal the previous direction can look like a huge speed
            // deficit. Wait for both encoders to confirm the new direction.
            if (left * right > 0 && measuredMps[l] * left > 0 && measuredMps[r] * right > 0) {
                double sign = Math.signum(left);
                boolean fullL = software[l].power == sign, fullR = software[r].power == sign;
                double lossL = sign * (left - measuredMps[l]);
                double lossR = sign * (right - measuredMps[r]);
                // A late encoder sample during acceleration can look like a huge
                // shortfall. Grow the trim by at most one wheel acceleration step.
                double step = SOFTWARE_MATCH_RATE_MPS2 * Math.min(dt, MAX_RAMP_DT_S);
                if (fullL && lossL > 0 && (!fullR || lossL > lossR + SOFTWARE_MATCH_TOLERANCE_MPS)) {
                    trim = Math.min(lossL, Math.max(0, matchTrimMps) + step);
                    goalR = sign * Math.max(0, Math.abs(right) - trim) * build.ticksPerMetre[r];
                } else if (fullR && lossR > 0 && (!fullL || lossR > lossL + SOFTWARE_MATCH_TOLERANCE_MPS)) {
                    trim = -Math.min(lossR, Math.max(0, -matchTrimMps) + step);
                    goalL = sign * Math.max(0, Math.abs(left) + trim) * build.ticksPerMetre[l];
                }
            }
            matchTrimMps = trim;
            software[l].update(targetTps[l], goalL, measuredTps[l], leftFeedforward, dt);
            software[r].update(targetTps[r], goalR, measuredTps[r], rightFeedforward, dt);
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

    private void plan(DriversWish wish, double yawRange, double dt) {
        try {
            boolean direct = wish.gear == Gear.MAX;
            double scale = wish.speedScale();
            double speed = nominalWheelMps * scale;
            double forward = wish.drive * speed;
            boolean tank = wish.layout == DriversWish.Layout.TANK;
            double yaw = wish.turn * (tank ? 2 * speed / build.trackM : yawRange * scale);
            Mode selected = wish.mode == Mode.AUTO ? automatic(wish, forward, yaw) : wish.mode;
            boolean pivotChanged = selected != mode;
            mode = selected;

            double halfTrack = build.trackM / 2;
            double pivotRight = mode.side * halfTrack;
            double yawLimit = yawRange;
            if (mode == Mode.CRAB) {
                forward = crab.forwardMps;
                yaw = crab.yawRadS;
            } else if (mode.pivot) {
                yawLimit = Math.min(yawLimit, nominalWheelMps / (halfTrack + Math.abs(pivotRight)));
                if (wish.mode != Mode.AUTO) yaw = wish.turn * yawLimit * scale;
                forward = yaw * pivotRight;
            }
            // The tank layout already scales the two sticks independently.
            yawLimit = !direct && tank && mode == Mode.ARC
                    ? Math.min(yawLimit, MAX_YAW_RAD_S * scale) : yawLimit * scale;
            // At speed a sharp command can demand too much lateral acceleration before braking.
            if (!direct && Math.abs(measuredForward) * yawLimit > lateralLimit) {
                yawLimit = lateralLimit / Math.abs(measuredForward);
            }
            boolean tankPivot = tank && mode == Mode.ARC && Math.abs(wish.drive) == Math.abs(wish.turn);
            // In Max use the full differential mix, normalizing the pair together
            // when throttle plus turn would exceed the available wheel range.
            boolean assistedArc = !direct && mode == Mode.ARC && !tankPivot;
            if (assistedArc) {
                // Map the whole steering stick onto the available turn rate at speed.
                // A lateral acceleration constraint should not scale down throttle.
                yawLimit = rollingYawLimit(forward, yawLimit);
                if (!tank) yaw = wish.turn * yawLimit;
            }
            arcYawLimit = mode == Mode.ARC ? yawLimit : 0;
            double feasible = assistedArc ? 1 : fit(forward, yaw, speed, yawLimit, direct);
            forward *= feasible;
            if (pivotChanged || Math.signum(targetYaw) != Math.signum(yaw)
                    || Math.abs(targetYaw - yaw * feasible) > YAW_CHANGE_RAD_S) {
                integral = settledSeconds = 0;
            }
            targetYaw = Math.max(-yawLimit, Math.min(yawLimit, yaw * feasible));
            double corrected = targetYaw + yawCorrection(forward, dt);
            double outputScale = 1;
            limited = feasible < 1;
            if (assistedArc) {
                // Reserve just enough wheel speed for steering. At full stick the
                // outside chain stays at full speed while the inside chain slows.
                limited |= Math.abs(corrected) > yawLimit;
                corrected = Math.max(-yawLimit, Math.min(yawLimit, corrected));
                double headroom = Math.max(0, speed - Math.abs(corrected) * halfTrack);
                limited |= Math.abs(forward) > headroom;
                forward = Math.copySign(Math.min(Math.abs(forward), headroom), forward);
            } else if (mode.pivot) {
                forward = corrected * pivotRight;
            } else if (tankPivot) {
                // A centred tank stick must stay stopped even when the yaw loop adds effort.
                forward = corrected * Math.signum(wish.drive * wish.turn) * halfTrack;
            }
            if (!assistedArc) outputScale = fit(forward, corrected, speed, yawLimit, direct);
            limited |= outputScale < 1;
            double differential = corrected * halfTrack;
            double nextLeft = (forward + differential) * outputScale;
            double nextRight = (forward - differential) * outputScale;
            boolean fullRange = velocityMode == VelocityMode.SOFTWARE_PIDF && !wish.precisionHeld;
            if (direct && fullRange && (outputScale < 1 || feasible < 1
                    || Math.max(Math.abs(nextLeft), Math.abs(nextRight)) >= nominalWheelMps)) {
                // Allow above-rated speed at full demand, preserving both the
                // wheel ratio and a stationary pivot side. No acceleration step.
                double factor = measuredScale(nextLeft, nextRight);
                nextLeft *= factor;
                nextRight *= factor;
            } else if (fullRange && assistedArc && wish.gear == Gear.HIGH && Math.abs(wish.drive) == 1) {
                // At full throttle keep asking for one acceleration step beyond
                // the slower side's measured speed, even on a faster-than-rated run.
                // Add the same amount to both sides to preserve the yaw correction.
                double leadL = wish.drive * (measuredMps[Wheel.BACK_LEFT.ordinal()] - nextLeft);
                double leadR = wish.drive * (measuredMps[Wheel.BACK_RIGHT.ordinal()] - nextRight);
                double limit = wish.drive > 0 ? forwardAccelLimit : backwardAccelLimit;
                double step = Math.min(limit, MAX_ACCEL_MPS2) * Math.min(dt, MAX_RAMP_DT_S);
                double extra = wish.drive * Math.max(0, Math.min(leadL, leadR) + step);
                nextLeft += extra;
                nextRight += extra;
            }
            commandWheels(nextLeft, nextRight, yawLimit, dt, direct);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Planning " + mode + ": " + error.getMessage(), error);
        }
    }

    private double measuredScale(double leftRequest, double rightRequest) {
        try {
            // Called only for a pair with at least one full-scale request.
            double l = leftRequest == 0 ? Double.POSITIVE_INFINITY
                    : measuredMps[Wheel.BACK_LEFT.ordinal()] / leftRequest;
            double r = rightRequest == 0 ? Double.POSITIVE_INFINITY
                    : measuredMps[Wheel.BACK_RIGHT.ordinal()] / rightRequest;
            double achieved = Math.min(l, r);
            // Keep a positive speed error beyond nominal so encoder rounding
            // cannot knock the slower side out of full-power matching.
            return achieved > 1 ? achieved + SOFTWARE_MATCH_TOLERANCE_MPS / nominalWheelMps : 1;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Full-speed matching failed", error);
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

    private double rollingYawLimit(double forward, double limit) {
        try {
            // Bound speed at the loaded CG for either turn direction. The final
            // ramp checks the exact combination of forward speed and yaw again.
            double cgSpeed = Math.hypot(Math.abs(forward) + limit * Math.abs(build.cgRightM),
                    limit * (build.cgForwardM - build.pivotForwardM));
            return cgSpeed * limit > lateralLimit ? lateralLimit / cgSpeed : limit;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Rolling turn limit failed", error);
        }
    }

    /** Uniform scaling preserves the pivot point or the shape of the crab arc. */
    private double fit(double forward, double yaw, double speed, double yawLimit, boolean direct) {
        try {
            double peak = Math.abs(forward) + Math.abs(yaw) * build.trackM / 2;
            if (direct) return peak > speed ? speed / peak : 1;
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

    // Choose the rate independently for each side so one braking motor cannot
    // force the other to use its brake rate. A stationary pivot side has no cost.
    private double wheelFraction(double current, double target, double dt) {
        try {
            if (current == target) return 1;
            boolean braking = Math.abs(target) < Math.abs(current);
            double rate = braking ? MAX_BRAKE_MPS2 : MAX_ACCEL_MPS2;
            if (build == Drivetrain.CHAIN_6WD && !braking && Math.abs(current) < CHAIN_TAKEUP_MPS) {
                rate = Math.min(rate, CHAIN_TAKEUP_ACCEL_MPS2);
            }
            return Math.min(1, rate * dt / Math.abs(target - current));
        } catch (RuntimeException error) {
            throw new IllegalStateException("Wheel acceleration limit failed", error);
        }
    }

    // A zero command does not mean the chain has stopped. If it is still moving
    // quickly the other way, let the hub brake before loading the opposite run.
    private boolean waitForChain(Wheel wheel, double current, double next, double dt) {
        try {
            int i = wheel.ordinal();
            double threshold = Math.min(CHAIN_REVERSAL_MAX_MPS,
                    Math.max(CHAIN_TAKEUP_MPS, CHAIN_REVERSAL_RATIO * Math.abs(next)));
            double speed = Math.abs(measuredMps[i]);
            boolean waiting = current == 0 && measuredMps[i] * next < 0 && speed > threshold;
            if (!waiting || speed <= brakingFromMps[i] * BRAKE_PROGRESS_RATIO) {
                reversalSeconds[i] = 0;
            }
            if (waiting && reversalSeconds[i] == 0) brakingFromMps[i] = speed;
            if (waiting) reversalSeconds[i] += dt;
            if (reversalSeconds[i] >= FAULT_TIME_S) {
                throw new IllegalStateException(wheel + " did not slow before reversal");
            }
            return waiting;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Chain brake: " + error.getMessage(), error);
        }
    }

    // Add signed acceleration feedforward only while ramping. Fade it out as
    // the requested speed approaches, including small stick movements.
    private double rampPower(Wheel wheel, double previous, double ramped, double requested, double elapsed) {
        try {
            double change = ramped - previous;
            double remaining = requested - ramped;
            if (change * remaining <= 0 || ramped == 0) return 0;
            double gain = Math.abs(ramped) > Math.abs(previous) ? SOFTWARE_ACCEL_FF_S : SOFTWARE_BRAKE_FF_S;
            if (build == Drivetrain.CHAIN_6WD && Math.abs(previous) < CHAIN_TAKEUP_MPS) return 0;
            double room = Math.abs(remaining);
            if (Math.abs(ramped) < Math.abs(previous)) {
                room += Math.max(0, Math.signum(ramped) * (measuredMps[wheel.ordinal()] - requested));
            }
            double extra = Math.min(room, gain * Math.abs(change) / elapsed);
            return Math.copySign(extra, change) * build.ticksPerMetre[wheel.ordinal()] / FREE_TICKS_PER_SEC;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Acceleration feedforward failed", error);
        }
    }

    // The reversal interlock and encoder checks apply in every gear.
    private void commandWheels(double nextLeft, double nextRight, double yawLimit, double dt, boolean direct) {
        try {
            boolean chain = build == Drivetrain.CHAIN_6WD;
            boolean holdLeft = left * nextLeft < 0 || (chain && waitForChain(Wheel.BACK_LEFT, left, nextLeft, dt));
            boolean holdRight = right * nextRight < 0 || (chain && waitForChain(Wheel.BACK_RIGHT, right, nextRight, dt));
            // On a hard straight reversal, prevent the first chain to slow from
            // pulling the chassis around while the other chain is still braking.
            if ((holdLeft || holdRight) && mode == Mode.ARC && targetYaw == 0 && nextLeft * nextRight > 0
                    && Math.min(Math.abs(nextLeft), Math.abs(nextRight)) >= CHAIN_REVERSAL_MAX_MPS) {
                holdLeft = holdRight = true;
            }
            limited |= holdLeft || holdRight;
            if (holdLeft) nextLeft = 0;
            if (holdRight) nextRight = 0;
            if (direct) {
                // Publish immediately. No residual ramp power from the previous gear.
                left = nextLeft;
                right = nextRight;
                leftFeedforward = rightFeedforward = 0;
            } else {
                ramp(nextLeft, nextRight, yawLimit, dt);
            }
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

    // Slow through High interpolate the moving sides together, preserving pivots.
    private void ramp(double nextLeft, double nextRight, double yawLimit, double dt) {
        try {
            if (nextLeft == 0 || nextRight == 0) {
                // With one side stopped, the wheel speed difference is the entire turn.
                double cap = yawLimit * build.trackM;
                nextLeft = Math.copySign(Math.min(cap, Math.abs(nextLeft)), nextLeft);
                nextRight = Math.copySign(Math.min(cap, Math.abs(nextRight)), nextRight);
                left = nextLeft == 0 ? 0 : Math.copySign(Math.min(cap, Math.abs(left)), left);
                right = nextRight == 0 ? 0 : Math.copySign(Math.min(cap, Math.abs(right)), right);
            }
            double oldLeft = left, oldRight = right;
            double elapsed = Math.min(dt, MAX_RAMP_DT_S);
            double fraction = Math.min(wheelFraction(left, nextLeft, elapsed), wheelFraction(right, nextRight, elapsed));
            // A pure spin changes wheel speeds without accelerating the axle midpoint.
            double deltaForward = ((nextLeft - left) + (nextRight - right)) / 2;
            if (deltaForward != 0) {
                double maxChange = (deltaForward > 0 ? forwardAccelLimit : backwardAccelLimit) * elapsed;
                if (velocityMode == VelocityMode.SOFTWARE_PIDF) {
                    // The motors can run ahead of the plan under acceleration feedforward.
                    // Catch up to measured speed before applying the next acceleration step.
                    double ahead = Math.signum(deltaForward) * (measuredForward - (left + right) / 2);
                    maxChange += Math.max(0, ahead);
                }
                fraction = Math.min(fraction, maxChange / Math.abs(deltaForward));
            }
            if (fraction < 1) {
                limited = true;
                left += (nextLeft - left) * fraction;
                right += (nextRight - right) * fraction;
            } else {
                left = nextLeft;
                right = nextRight;
            }
            // A ramp can start outside the normal turn envelope after leaving Max.
            double yaw = (left - right) / build.trackM;
            double trim = lateralScale((left + right) / 2, yaw);
            if (Math.abs(yaw) > maxYaw) trim = Math.min(trim, maxYaw / Math.abs(yaw));
            limited |= trim < 1;
            left *= trim;
            right *= trim;
            leftFeedforward = rampPower(Wheel.BACK_LEFT, oldLeft, left, nextLeft, elapsed);
            rightFeedforward = rampPower(Wheel.BACK_RIGHT, oldRight, right, nextRight, elapsed);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Wheel ramp failed", error);
        }
    }

    private void brake(State reason) {
        try {
            state = reason;
            mode = Mode.AUTO;
            limited = false;
            left = right = targetYaw = commandedYaw = arcYawLimit = integral = settledSeconds = 0;
            leftFeedforward = rightFeedforward = matchTrimMps = 0;
            filteredYaw = measuredYaw;
            Arrays.fill(targetTps, 0);
            if (velocityMode == VelocityMode.SOFTWARE_PIDF) {
                for (VelocityPidf loop : software) loop.reset();
            }
            Arrays.fill(faultSeconds, 0);
            Arrays.fill(faultTicks, 0);
            Arrays.fill(reversalSeconds, 0);
            Arrays.fill(brakingFromMps, 0);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not reset drive controller", error);
        }
    }
}
