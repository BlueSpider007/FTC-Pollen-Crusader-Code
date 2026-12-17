package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;

/**
 * Sideways progress from two driven chains. In the first half of a cycle the nose
 * swings toward the requested side while driving forward. In the second half it
 * swings the other way while reversing. The side components add over a cycle.
 */
final class CrabDrive {
    // Radians, clockwise positive. The reference starts at zero on each L3 press.
    double heading, zero, target, error;
    double forwardMps, yawRadS;
    double phase, excursionM;

    private double lastImuHeading = Double.NaN;
    private double runTime, direction;
    private double entryCos, entryEnd;

    void update(DriversWish wish, boolean entering, double imuHeading, double measuredYaw,
                double measuredForward, double speedLimit, double yawLimit, double dt) {
        try {
            if (entering) {
                heading = zero = error = 0;
                direction = 0;
            } else {
                // Use the short change across the IMU's ±180° wrap. Losing the IMU
                // continues from the last good heading without resetting the reference.
                double delta = Double.isFinite(imuHeading) && Double.isFinite(lastImuHeading)
                        ? Math.IEEEremainder(imuHeading - lastImuHeading, 2 * Math.PI)
                        : measuredYaw * dt;
                heading = Math.IEEEremainder(heading + delta, 2 * Math.PI);
            }
            lastImuHeading = imuHeading;

            double scale = wish.speedScale();
            double yawBudget = yawLimit * scale * CRAB_YAW_FRACTION;
            double steeringLimit = wish.crabSide == 0 ? yawBudget : yawBudget * CRAB_ZERO_FRACTION;
            double zeroRate = wish.turn * Math.min(CRAB_ZERO_RATE_RAD_S * scale, steeringLimit);
            // Avoid accumulating a turn that the motors cannot follow. Let the
            // driver steer back immediately even if the last goal was missed.
            double lag = Math.signum(zeroRate) * error;
            if (lag > 0) zeroRate *= Math.max(0, 1 - lag / CRAB_STEERING_LAG_RAD);
            double previousZero = zero;
            zero = Math.IEEEremainder(zero + zeroRate * dt, 2 * Math.PI);
            double speed = speedLimit * scale;
            double plannedYaw = zeroRate;
            if (wish.crabSide == 0) {
                direction = phase = excursionM = 0;
                target = wish.drive == 0 && wish.turn == 0 ? heading : zero;
                forwardMps = wish.drive * speed;
            } else {
                plannedYaw += arc(wish, measuredForward, speed, yawBudget - Math.abs(zeroRate), previousZero, dt);
            }
            error = Math.IEEEremainder(target - heading, 2 * Math.PI);
            // Track the moving heading using the existing yaw-rate controller underneath.
            yawRadS = plannedYaw + CRAB_HEADING_KP * error + CRAB_HEADING_KD * (plannedYaw - measuredYaw);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Crab drive update failed", error);
        }
    }

    /** Return the turn rate of the arc, separate from the driver's steering rate. */
    private double arc(DriversWish wish, double measuredForward, double speed,
                       double availableYaw, double previousZero, double dt) {
        try {
            // The product of sweep and travel produces the sideways speed. Scale
            // both by the square root to retain control at short stick throws.
            double strength = Math.sqrt(Math.abs(wish.crabSide));
            double sweep = CRAB_MAX_ANGLE_RAD * strength;
            double side = Math.signum(wish.crabSide);
            if (direction == 0) {
                // Rejoin at the current nose angle after a stop. Start with a
                // reverse pass if facing away from the requested side.
                double offset = side * Math.IEEEremainder(heading - previousZero, 2 * Math.PI);
                phase = Math.asin(Math.min(1, Math.abs(offset) / sweep));
                if (offset < 0) phase += Math.PI;
                entryCos = Math.cos(phase);
                entryEnd = offset < 0 ? 2 * Math.PI : Math.PI;
                runTime = excursionM = 0;
            } else if (direction != side) {
                // Swapping passes reverses travel but preserves the heading
                // and its rate through a sudden left/right stick reversal.
                phase = (phase + Math.PI) % (2 * Math.PI);
                entryCos = 0;
            }
            direction = side;
            double gear = Math.sqrt(wish.speedScale());
            double stroke = CRAB_HALF_STROKE_M * strength * gear;
            double rate = Math.min(2 * Math.PI * gear / CRAB_CYCLE_S, availableYaw / sweep);
            // Slow travel and yaw together only when the nose trails the sweep.
            // After a peak the same heading error can help the next half-pass.
            double lagging = direction * Math.signum(Math.cos(phase)) * error;
            if (lagging > CRAB_SWEEP_LAG_RAD) rate *= CRAB_SWEEP_LAG_RAD / lagging;
            runTime = wish.gear == Gear.MAX ? CRAB_START_S : Math.min(CRAB_START_S, runTime + dt);
            rate *= runTime / CRAB_START_S;
            phase += rate * dt;
            if (phase >= entryEnd) entryCos = 0;
            phase %= 2 * Math.PI;

            double sin = Math.sin(phase), cos = Math.cos(phase);
            target = Math.IEEEremainder(zero + direction * sweep * sin, 2 * Math.PI);
            // The entry pass starts at zero displacement and reaches one end of
            // the stroke. From then on, travel between +stroke and -stroke.
            double amplitude = stroke / (1 + Math.abs(entryCos));
            double goal = amplitude * (entryCos - cos);
            double along = amplitude * rate * sin;
            double projection = Math.cos(heading - zero);
            if (wish.drive == 0) {
                // Correct residual forward drift using the two motor encoders.
                excursionM += measuredForward * projection * dt;
                excursionM = Math.max(-2 * stroke, Math.min(2 * stroke, excursionM));
                along += CRAB_DRIFT_KP * (goal - excursionM);
            } else {
                // Intentional forward motion must not be undone by the drift loop.
                excursionM = goal;
            }
            double arcSpeed = along / Math.max(Math.cos(CRAB_MAX_ANGLE_RAD), projection);
            // Blend left Y from straight travel toward a diagonal as X increases.
            double diagonalSpeed = stroke * rate * Math.tan(sweep) / 2;
            forwardMps = arcSpeed + wish.drive * (speed * (1 - strength) + diagonalSpeed * strength);
            // Add angular acceleration times the estimated motor delay. This
            // starts braking before each peak instead of waiting for overshoot.
            return direction * sweep * rate * (cos - CRAB_YAW_LEAD_S * rate * sin);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Crab arc calculation failed", error);
        }
    }
}
