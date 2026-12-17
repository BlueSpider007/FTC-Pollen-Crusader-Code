package org.firstinspires.ftc.teamcode;

/** Robot measurements and tuning. SI units unless the name specifies encoder ticks or RPM. */
final class DriveConstants {
    // First entry starts at INIT. Both physical builds use the same two rear motor ports.
    static final Drivetrain[] INIT_DRIVETRAINS = {Drivetrain.CHAIN_6WD, Drivetrain.REAR_GRIP};
    static final Drivetrain DEFAULT_DRIVETRAIN = INIT_DRIVETRAINS[0];

    // The port names, motor directions and drive polarity come from the working Super_OpMode.
    // See CALIBRATION.md for measurements, PID tuning and the test log.
    static final int FORWARD_SIGN = -1;  // SDK velocity sign for motion toward the robot's front

    // These are motor/encoder locations. One rear motor drives all three wheels on its chain.
    enum Wheel {
        //         hardware name   left   reverse
        BACK_LEFT ("CH_Motor_02", true,  true),
        BACK_RIGHT("CH_Motor_03", false, false);

        final String hardwareName;
        final boolean left, reverse;

        Wheel(String name, boolean left, boolean reverse) {
            try {
                this.hardwareName = name;
                this.left = left;
                this.reverse = reverse;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid wheel calibration for " + name, error);
            }
        }
    }

    // REV HD Hex -> two UltraPlanetary cartridges -> motor-driven shaft.
    static final double TICKS_PER_MOTOR_REV = 28.0;
    static final double MOTOR_FREE_RPM = 6000.0;
    static final double CARTRIDGE_4 = 76.0 / 21.0; // REV-41-1602, sold as 4:1
    static final double GEARBOX_RATIO = CARTRIDGE_4 * CARTRIDGE_4; // two identical stages per motor
    static final double EXTERNAL_RATIO = 1.0;       // TODO confirm gearbox turns / rear shaft turn
    static final double TICKS_PER_SHAFT_REV = TICKS_PER_MOTOR_REV * GEARBOX_RATIO * EXTERNAL_RATIO;
    static final double FREE_TICKS_PER_SEC = TICKS_PER_MOTOR_REV * MOTOR_FREE_RPM / 60.0;
    static final Wheel[] WHEELS = Wheel.values();

    // Rear and front omnis, narrow centre traction tyres. Both ratios are relative to the
    // rear shaft (driven / driving teeth). Equal sprockets on all three axles are confirmed.
    static final double CHAIN_CENTRE_RATIO = 1.0;
    static final double CHAIN_FRONT_RATIO = 1.0;
    static final double CHAIN_ROLLOUT_TOLERANCE = 0.01; // allowed relative mismatch in nominal travel
    static final double TRACTION_DIAMETER_M = 0.090; // 90 mm thin centre wheel, likely REV-41-1354
    static final double OMNI_DIAMETER_M = 0.090;     // REV-41-1190
    static final double GRIP_DIAMETER_M = 0.090;     // older REAR_GRIP build only
    // TODO measure loaded distance per centre tyre turn / nominal circumference for each chain.
    static final double LEFT_CHAIN_SCALE = 1.000;
    static final double RIGHT_CHAIN_SCALE = 1.000;

    // REV-41-1762 and REV-41-1767 as in the FTC starter kit. Count the large 9 mm holes.
    static final double SIDE_CHANNEL_M = 0.408;
    static final double FIRST_HOLE_M = 0.012;
    static final double HOLE_PITCH_M = 0.016;
    static final int SHAFT_HOLE = 4;
    static final double WHEELBASE_M = SIDE_CHANNEL_M - 2 * (FIRST_HOLE_M + (SHAFT_HOLE - 1) * HOLE_PITCH_M);
    // TODO confirm the centre axle hole counted from the REAR. Positive is ahead of mid-frame.
    static final int CENTRE_SHAFT_HOLE = 13;
    static final double CENTRE_AXLE_FORWARD_M = (CENTRE_SHAFT_HOLE - SHAFT_HOLE) * HOLE_PITCH_M - WHEELBASE_M / 2;
    static final double CROSS_CHANNEL_M = 0.248;
    // TODO measure from crossmember end to tread centre. Use the middle pair on CHAIN_6WD.
    static final double TRACTION_OFFSET_M = 0.035;
    static final double GRIP_OFFSET_M = 0.035;

    // Loaded chassis excluding the drive motors, then the installed motors as one group.
    // Origin is the centre of the contact rectangle on the floor. Positive forward, right, up.
    // The complete robot balances between the rear and middle axles. Use their
    // midpoint until measured. Set to Double.NaN to use the component masses for X.
    static final double LOADED_CG_FORWARD_M = (CENTRE_AXLE_FORWARD_M - WHEELBASE_M / 2) / 2;
    // TODO weigh the loaded robot and confirm CG height and lateral offset.
    static final double CHASSIS_KG = 10.0;
    static final double CHASSIS_CG_FORWARD_M = -0.066; // estimate excluding the two rear motors
    static final double CHASSIS_CG_RIGHT_M = 0.0;
    static final double CHASSIS_CG_HEIGHT_M = 0.155;
    static final double EACH_MOTOR_KG = 0.405;      // estimate for the two-stage assembly, verify on a scale
    // The two motors stay at the rear even when the centre axle provides lateral grip.
    static final double REAR_MOTORS_CG_FORWARD_M = -WHEELBASE_M / 2;
    static final double MOTORS_CG_RIGHT_M = 0.0;
    static final double MOTORS_CG_HEIGHT_M = 0.045;

    // Choose ONE velocity controller, then rebuild. See CALIBRATION.md for the two gain scales.
    // HUB_DEFAULT and HUB_PIDF use RUN_USING_ENCODER. SOFTWARE_PIDF reads the same
    // encoders and controls setPower directly in RUN_WITHOUT_ENCODER.
    enum VelocityMode { HUB_DEFAULT, HUB_PIDF, SOFTWARE_PIDF }
    static final VelocityMode VELOCITY_MODE = VelocityMode.SOFTWARE_PIDF;

    // HUB_PIDF only. Both ports use these REV firmware units.
    static final double VELOCITY_P = 10.0;
    static final double VELOCITY_I = 3.0;
    static final double VELOCITY_D = 0.0;
    static final double VELOCITY_F = 32767.0 / FREE_TICKS_PER_SEC;

    // SOFTWARE_PIDF only. Each chain has independent gains and controller state.
    // Speeds are fractions of FREE_TICKS_PER_SEC. Start with short Slow tests.
    //                                                               P     I/s  D(s)  F
    static final VelocityGains SOFTWARE_LEFT_PIDF  = new VelocityGains(0.90, 5.0, 0.0, 1.0);
    static final VelocityGains SOFTWARE_RIGHT_PIDF = new VelocityGains(0.90, 5.0, 0.0, 1.0);
    static final double SOFTWARE_I_LIMIT = 0.18;     // maximum integral contribution to power
    static final double SOFTWARE_I_ZONE = 0.09;      // integrate within this fraction of free speed
    static final double SOFTWARE_D_FILTER_S = 0.045; // low-pass filter for measured acceleration
    static final double SOFTWARE_MATCH_TOLERANCE_MPS = 0.015; // ignore small differences at full power
    static final double SOFTWARE_MATCH_RATE_MPS2 = 7.5; // smooth only the correction for a saturated partner
    // Extra power during a speed change only. Tune on the loaded drivetrain.
    static final double SOFTWARE_ACCEL_FF_S = 0.38;
    static final double SOFTWARE_BRAKE_FF_S = 0.30;

    static final class VelocityGains {
        final double p, i, d, f;

        VelocityGains(double p, double i, double d, double f) {
            try {
                this.p = p;
                this.i = i;
                this.d = d;
                this.f = f;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid software velocity gains", error);
            }
        }
    }

    // Control Hub mounted flat. Directions are relative to the robot facing forward.
    // Use the USB edge for "port side". If the IMU is unavailable, use encoder yaw.
    static final boolean USE_IMU = true;
    static final String IMU_NAME = "imu"; // FTC default, verify on the Driver Station
    static final String HUB_LOGO_FACING = "UP";
    static final String HUB_USB_FACING = "LEFT";
    static final double YAW_KP = 0.16;              // rate error -> corrective angular speed
    static final double YAW_KI = 0.18;              // per second
    static final double YAW_KD = 0.004;             // seconds, derivative on filtered measurement
    static final double YAW_FILTER_S = 0.045;
    static final double YAW_SETTLE_S = 0.35;       // let the wheels catch up before accumulating I
    static final double YAW_CHANGE_RAD_S = 0.08;   // reset I after a step in requested yaw
    static final double MAX_YAW_CORRECTION_RAD_S = 0.55;
    static final double MAX_YAW_INTEGRAL_RAD_S = 0.18;
    static final double MAX_CORRECTION_FRACTION = 0.35;

    // Slow through High use the motion limits below. Max keeps the reversal interlock.
    static final double MAX_YAW_RAD_S = 6.0;
    static final double MAX_ROLLER_MPS = 0.85;     // allowed lateral motion at a passive roller
    // Per-side rates. Forward and backward chassis acceleration also depend on loaded balance.
    static final double MAX_ACCEL_MPS2 = 7.5;
    static final double MAX_BRAKE_MPS2 = 10.0;
    // Take up slack briefly, then use the full rate. Verify with both chains under load.
    static final double CHAIN_TAKEUP_MPS = 0.070;
    static final double CHAIN_TAKEUP_ACCEL_MPS2 = 3.5;
    static final double CHAIN_REVERSAL_RATIO = 3.0;
    static final double CHAIN_REVERSAL_MAX_MPS = 0.30; // fastest opposing speed before re-engagement
    static final double BRAKE_PROGRESS_RATIO = 0.50;  // restart the stall timer after this much slowing
    static final double MAX_LATERAL_MPS2 = 3.5;
    static final double GRAVITY_MPS2 = 9.81;
    static final double TIP_MARGIN = 0.55;          // usable fraction of static tip estimate

    // Shift order. High and Max both reach full power. Max sends wheel goals directly.
    enum Gear {
        SLOW(0.35), MEDIUM(0.65), HIGH(1.00), MAX(1.00);

        private static final Gear[] ORDER = values();
        final double scale;

        Gear(double scale) {
            try {
                this.scale = scale;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid gear scale", error);
            }
        }

        Gear shift(boolean up) {
            try {
                int next = ordinal() + (up ? 1 : -1);
                return next < 0 || next >= ORDER.length ? this : ORDER[next];
            } catch (RuntimeException error) {
                throw new IllegalStateException("Cannot shift from " + this, error);
            }
        }
    }

    // Stick shaping and automatic pivot selection. Key assignments live in drivers-wish.properties.
    static final double STICK_DEADBAND = 0.06;
    static final double STICK_CUBIC_BLEND = 0.20;
    static final double TRIGGER_THRESHOLD = 0.50;
    static final double PRECISION_SCALE = 0.36;
    static final double AUTO_MIN_TURN = 0.08;
    static final double AUTO_CENTRE_BAND = 0.08;   // forward speed / differential speed
    static final double AUTO_SIDE_BAND = 0.12;     // relative deviation from a stopped side
    static final double AUTO_HYSTERESIS = 0.04;

    // L3 sideways travel. Each cycle combines a forward arc and a reverse arc.
    // Initial tuning estimates. Check actual swept space on the floor before close manoeuvres.
    static final double CRAB_MAX_ANGLE_RAD = Math.toRadians(45); // sweep either side of zero
    static final double CRAB_HALF_STROKE_M = 0.090; // desired fore/aft excursion of the axle midpoint
    static final double CRAB_CYCLE_S = 1.70;        // high gear, no steering
    static final double CRAB_START_S = 0.12;       // bring the cycle up to speed
    static final double CRAB_ZERO_RATE_RAD_S = Math.toRadians(120); // right stick at full throw
    static final double CRAB_YAW_FRACTION = 0.85;  // reserve the rest for feedback
    static final double CRAB_ZERO_FRACTION = 0.65; // maximum steering share while arcing
    static final double CRAB_HEADING_KP = 3.8;     // rad/s per radian of heading error
    static final double CRAB_HEADING_KD = 0.25;    // damping on yaw rate error
    static final double CRAB_YAW_LEAD_S = 0.070;  // anticipate the speed change near each turn
    static final double CRAB_SWEEP_LAG_RAD = Math.toRadians(9); // slow the arc if heading lags the sweep
    static final double CRAB_STEERING_LAG_RAD = Math.toRadians(20); // slow steering if it falls behind
    static final double CRAB_DRIFT_KP = 1.9;       // m/s per metre of fore/aft tracking error

    // Loop, watchdog and display
    static final int LOOP_MS = 10;
    static final int TELEMETRY_MS = 100;
    static final double MAX_RAMP_DT_S = 0.050;     // avoid a large step after a delayed sample
    static final double LOOP_GAP_S = 0.25;
    static final double FAULT_MIN_TICKS = 10.0;    // allow sparse pulses while creeping
    static final double FAULT_MIN_RATIO = 0.10;    // signed measured / commanded ticks per second
    static final double FAULT_TIME_S = 0.55;
    static final String DRIVER_FILE = "drivers-wish.properties";
    static final String LOG_TAG = "PollenDrive";
    static final boolean LOG_TUNING = false;  // short calibration runs only, see CALIBRATION.md

    // Rollout scales are measured travel / nominal travel, in motor order. On the chain
    // build, calibrate each entire side using the distance per centre wheel revolution.
    enum Drivetrain {
        CHAIN_6WD(CENTRE_AXLE_FORWARD_M, TRACTION_OFFSET_M, TRACTION_DIAMETER_M, CHAIN_CENTRE_RATIO,
                LEFT_CHAIN_SCALE, RIGHT_CHAIN_SCALE),
        REAR_GRIP(-WHEELBASE_M / 2, GRIP_OFFSET_M, GRIP_DIAMETER_M, 1.0, 1.000, 1.000);

        final double pivotForwardM, rollerArmM, ticksPerRev;
        final double trackM, cgForwardM, cgRightM, cgHeightM;
        final double[] ticksPerMetre = new double[Wheel.values().length];

        Drivetrain(double pivotForwardM, double offsetM, double diameterM, double axleRatio,
                   double leftScale, double rightScale) {
            try {
                this.pivotForwardM = pivotForwardM;
                rollerArmM = WHEELBASE_M / 2 + Math.abs(pivotForwardM);
                trackM = CROSS_CHANNEL_M + 2 * offsetM;
                ticksPerRev = TICKS_PER_SHAFT_REV * axleRatio;
                ticksPerMetre[Wheel.BACK_LEFT.ordinal()] = ticksPerRev / (Math.PI * diameterM * leftScale);
                ticksPerMetre[Wheel.BACK_RIGHT.ordinal()] = ticksPerRev / (Math.PI * diameterM * rightScale);
                double motorsKg = 2 * EACH_MOTOR_KG;
                double mass = CHASSIS_KG + motorsKg;
                cgForwardM = Double.isNaN(LOADED_CG_FORWARD_M)
                        ? (CHASSIS_KG * CHASSIS_CG_FORWARD_M + motorsKg * REAR_MOTORS_CG_FORWARD_M) / mass
                        : LOADED_CG_FORWARD_M;
                cgRightM = (CHASSIS_KG * CHASSIS_CG_RIGHT_M + motorsKg * MOTORS_CG_RIGHT_M) / mass;
                cgHeightM = (CHASSIS_KG * CHASSIS_CG_HEIGHT_M + motorsKg * MOTORS_CG_HEIGHT_M) / mass;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid drive geometry", error);
            }
        }
    }

    static void validate(Drivetrain build, VelocityMode velocityMode) {
        try {
            if (Math.abs(FORWARD_SIGN) != 1 || !(GEARBOX_RATIO > 0 && EXTERNAL_RATIO > 0
                    && TICKS_PER_MOTOR_REV > 0 && MOTOR_FREE_RPM > 0 && FREE_TICKS_PER_SEC <= 32767)) {
                throw new IllegalArgumentException("Check encoder, RPM, ratios and polarity");
            }
            if (build == Drivetrain.CHAIN_6WD) {
                if (!(Math.abs(CENTRE_AXLE_FORWARD_M) < WHEELBASE_M / 2
                        && CHAIN_TAKEUP_MPS > 0 && CHAIN_TAKEUP_ACCEL_MPS2 > 0
                        && CHAIN_REVERSAL_RATIO >= 1 && Double.isFinite(CHAIN_REVERSAL_RATIO)
                        && CHAIN_REVERSAL_MAX_MPS >= CHAIN_TAKEUP_MPS && Double.isFinite(CHAIN_REVERSAL_MAX_MPS)
                        && BRAKE_PROGRESS_RATIO > 0 && BRAKE_PROGRESS_RATIO < 1)) {
                    throw new IllegalArgumentException("Check centre axle location and chain acceleration");
                }
                // Each linked wheel must cover the same distance per rear shaft turn.
                double centreTravel = TRACTION_DIAMETER_M / CHAIN_CENTRE_RATIO / OMNI_DIAMETER_M;
                double frontTravel = 1.0 / CHAIN_FRONT_RATIO;
                if (!(OMNI_DIAMETER_M > 0 && CHAIN_CENTRE_RATIO > 0 && CHAIN_FRONT_RATIO > 0
                        && CHAIN_ROLLOUT_TOLERANCE >= 0 && CHAIN_ROLLOUT_TOLERANCE < 1
                        && Math.abs(centreTravel - 1) <= CHAIN_ROLLOUT_TOLERANCE
                        && Math.abs(frontTravel - 1) <= CHAIN_ROLLOUT_TOLERANCE)) {
                    throw new IllegalArgumentException("Chain ratios and wheel diameters disagree");
                }
            }
            for (Wheel wheel : WHEELS) {
                double ticks = build.ticksPerMetre[wheel.ordinal()];
                if (!(ticks > 0 && Double.isFinite(ticks))) {
                    throw new IllegalArgumentException("Check circumference for " + wheel);
                }
            }
            if (!(CHASSIS_KG > 0 && EACH_MOTOR_KG >= 0 && build.cgHeightM > 0
                    && Math.abs(build.cgForwardM) < WHEELBASE_M / 2 && Math.abs(build.cgRightM) < build.trackM / 2
                    && TIP_MARGIN > 0 && TIP_MARGIN < 1)) {
                throw new IllegalArgumentException("Check mass, centre of gravity, track and wheelbase");
            }
            if (!(MAX_YAW_RAD_S > 0 && MAX_ROLLER_MPS > 0
                    && MAX_ACCEL_MPS2 > 0 && MAX_BRAKE_MPS2 > 0 && MAX_LATERAL_MPS2 > 0
                    && Double.isFinite(MAX_ACCEL_MPS2 + MAX_BRAKE_MPS2 + MAX_LATERAL_MPS2)
                    && LOOP_MS > 0 && LOOP_MS <= MAX_RAMP_DT_S * 1000 && MAX_RAMP_DT_S <= LOOP_GAP_S
                    && TELEMETRY_MS > 0 && FAULT_MIN_TICKS > 0 && FAULT_TIME_S > 0
                    && FAULT_MIN_RATIO > 0 && FAULT_MIN_RATIO < 1)) {
                throw new IllegalArgumentException("Check speed, acceleration and watchdog settings");
            }
            if (!(YAW_KP >= 0 && YAW_KI >= 0 && YAW_KD >= 0 && YAW_FILTER_S > 0
                    && YAW_SETTLE_S >= 0 && YAW_CHANGE_RAD_S > 0 && MAX_YAW_INTEGRAL_RAD_S >= 0
                    && MAX_YAW_CORRECTION_RAD_S >= 0 && MAX_CORRECTION_FRACTION >= 0
                    && MAX_CORRECTION_FRACTION < 1)) {
                throw new IllegalArgumentException("Check yaw gains");
            }
            if (velocityMode == null || (velocityMode == VelocityMode.HUB_PIDF
                    && !(VELOCITY_P >= 0 && VELOCITY_I >= 0 && VELOCITY_D >= 0 && VELOCITY_F >= 0
                    && Double.isFinite(VELOCITY_P + VELOCITY_I + VELOCITY_D + VELOCITY_F)))) {
                throw new IllegalArgumentException("Check velocity mode and hub PIDF gains");
            }
            if (velocityMode == VelocityMode.SOFTWARE_PIDF
                    && !(SOFTWARE_I_LIMIT >= 0 && SOFTWARE_I_LIMIT <= 1
                    && SOFTWARE_I_ZONE > 0 && SOFTWARE_I_ZONE <= 1
                    && SOFTWARE_D_FILTER_S > 0 && Double.isFinite(SOFTWARE_D_FILTER_S)
                    && SOFTWARE_MATCH_TOLERANCE_MPS >= 0 && Double.isFinite(SOFTWARE_MATCH_TOLERANCE_MPS)
                    && SOFTWARE_MATCH_RATE_MPS2 > 0 && Double.isFinite(SOFTWARE_MATCH_RATE_MPS2)
                    && SOFTWARE_ACCEL_FF_S >= 0 && SOFTWARE_BRAKE_FF_S >= 0
                    && Double.isFinite(SOFTWARE_ACCEL_FF_S + SOFTWARE_BRAKE_FF_S))) {
                throw new IllegalArgumentException("Check software velocity limits and filter");
            }
            if (!(CRAB_MAX_ANGLE_RAD > 0 && CRAB_MAX_ANGLE_RAD < Math.PI / 2
                    && CRAB_HALF_STROKE_M > 0 && CRAB_CYCLE_S > 0 && CRAB_START_S > 0
                    && CRAB_ZERO_RATE_RAD_S > 0 && CRAB_YAW_FRACTION > 0 && CRAB_YAW_FRACTION < 1
                    && CRAB_ZERO_FRACTION > 0 && CRAB_ZERO_FRACTION < 1
                    && CRAB_HEADING_KP > 0 && CRAB_HEADING_KD >= 0 && CRAB_DRIFT_KP >= 0
                    && CRAB_YAW_LEAD_S >= 0 && CRAB_YAW_LEAD_S < CRAB_CYCLE_S / 4
                    && CRAB_SWEEP_LAG_RAD > 0 && CRAB_SWEEP_LAG_RAD < Math.PI / 2
                    && CRAB_STEERING_LAG_RAD > 0 && CRAB_STEERING_LAG_RAD < Math.PI / 2)) {
                throw new IllegalArgumentException("Check crab arc geometry, timing and gains");
            }
            if (!(Gear.SLOW.scale > 0 && Gear.SLOW.scale < Gear.MEDIUM.scale
                    && Gear.MEDIUM.scale < Gear.HIGH.scale && Gear.HIGH.scale == 1 && Gear.MAX.scale == 1)) {
                throw new IllegalArgumentException("Gears must increase to 100% in High and Max");
            }
            if (!(STICK_DEADBAND >= 0 && STICK_DEADBAND < 1 && STICK_CUBIC_BLEND >= 0
                    && STICK_CUBIC_BLEND <= 1 && TRIGGER_THRESHOLD > 0 && TRIGGER_THRESHOLD <= 1
                    && PRECISION_SCALE > 0 && PRECISION_SCALE <= 1
                    && AUTO_MIN_TURN > 0 && AUTO_MIN_TURN <= 1
                    && AUTO_CENTRE_BAND >= 0 && AUTO_SIDE_BAND >= 0 && AUTO_HYSTERESIS >= 0
                    && AUTO_CENTRE_BAND + AUTO_SIDE_BAND + 2 * AUTO_HYSTERESIS < 1)) {
                throw new IllegalArgumentException("Check driver input settings");
            }
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("DriveConstants: " + error.getMessage(), error);
        }
    }
}
