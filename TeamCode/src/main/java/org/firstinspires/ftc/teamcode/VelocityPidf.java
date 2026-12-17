package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;

/** One chain's encoder velocity loop. Positive speed and power mean forward. */
final class VelocityPidf {
    final VelocityGains gains;
    double goalTps, power, integral;
    boolean saturated;
    private double filteredSpeed, direction;

    VelocityPidf(VelocityGains gains) {
        try {
            if (!(gains.p >= 0 && gains.i >= 0 && gains.d >= 0 && gains.f >= 0
                    && Double.isFinite(gains.p + gains.i + gains.d + gains.f)
                    && (gains.p > 0 || gains.f > 0))) {
                throw new IllegalArgumentException("Use finite, nonnegative gains with positive P or F");
            }
            this.gains = gains;
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Software velocity PIDF: " + error.getMessage(), error);
        }
    }

    void update(double targetTps, double measuredTps, double dt) {
        try {
            if (!Double.isFinite(targetTps) || !Double.isFinite(measuredTps)
                    || !(dt > 0 && dt <= LOOP_GAP_S)) {
                throw new IllegalArgumentException("Invalid speed or sample interval");
            }
            if (targetTps == 0) {
                reset();
                return;
            }
            goalTps = targetTps;
            double target = goalTps / FREE_TICKS_PER_SEC;
            double measured = measuredTps / FREE_TICKS_PER_SEC;
            if (direction != Math.signum(target)) {
                direction = Math.signum(target);
                integral = 0;
                filteredSpeed = measured;
            }
            double error = target - measured;
            // Differentiate the filtered measurement so a gear change cannot kick D.
            double acceleration = (measured - filteredSpeed) / (SOFTWARE_D_FILTER_S + dt);
            filteredSpeed += acceleration * dt;
            // Keep the feedback able to reduce power when feedforward alone reaches full duty.
            double feedforward = Math.max(-1, Math.min(1, gains.f * target));
            double base = feedforward + gains.p * error - gains.d * acceleration;

            // Brake at zero rather than pulling the chain in the opposite direction.
            double low = direction > 0 ? 0 : -1;
            double high = direction > 0 ? 1 : 0;
            // Limit retained effort after a downshift. Only integrate into available
            // power headroom, allowing immediate unwinding after saturation.
            double limit = Math.min(SOFTWARE_I_LIMIT, Math.abs(target));
            integral = Math.max(-limit, Math.min(limit, integral));
            double sum = base + integral;
            double step = gains.i * error * Math.min(dt, MAX_RAMP_DT_S);
            if (step > 0) step = Math.min(step, Math.max(0, high - sum));
            else step = Math.max(step, Math.min(0, low - sum));
            integral = Math.max(-limit, Math.min(limit, integral + step));
            double requested = base + integral;
            if (!Double.isFinite(requested)) throw new IllegalStateException("Non-finite motor power");
            power = Math.max(low, Math.min(high, requested));
            saturated = Math.abs(power) >= 1;
        } catch (RuntimeException error) {
            reset();
            throw new IllegalStateException("Software velocity PIDF: " + error.getMessage(), error);
        }
    }

    void reset() {
        try {
            goalTps = power = integral = filteredSpeed = direction = 0;
            saturated = false;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not clear motor velocity state", error);
        }
    }
}
