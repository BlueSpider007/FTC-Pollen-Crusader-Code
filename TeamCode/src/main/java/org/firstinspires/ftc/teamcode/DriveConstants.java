package org.firstinspires.ftc.teamcode;

/** Robot measurements and tuning. SI units unless the name specifies encoder ticks or RPM. */
final class DriveConstants {
    // First entry starts at INIT. X cycles this list. Add Drivetrain.FOUR_OMNI only when
    // the front ports really are independent drive motors. The chain needs only 02 and 03.
    static final Drivetrain[] INIT_DRIVETRAINS = {Drivetrain.CHAIN_6WD, Drivetrain.REAR_GRIP};
    static final Drivetrain DEFAULT_DRIVETRAIN = INIT_DRIVETRAINS[0];

    // The port names, motor directions and drive polarity come from the working Super_OpMode.
    // REV part references and the measurement checklist are in doc/drive.md and TODO.md.
    static final int FORWARD_SIGN = -1;  // SDK velocity sign for motion toward the robot's front

    // These are motor/encoder locations. One rear motor drives all three wheels on its chain.
    enum Wheel {
        //          hardware name   left   front  reverse
        FRONT_LEFT ("CH_Motor_00", true,  true,  true),
        FRONT_RIGHT("CH_Motor_01", false, true,  false),
        BACK_LEFT  ("CH_Motor_02", true,  false, true),
        BACK_RIGHT ("CH_Motor_03", false, false, false);

        final String hardwareName;
        final boolean left, front, reverse;

        Wheel(String name, boolean left, boolean front, boolean reverse) {
            try {
                this.hardwareName = name;
                this.left = left;
                this.front = front;
                this.reverse = reverse;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid wheel calibration for " + name, error);
            }
        }
    }

    // REV HD Hex -> two UltraPlanetary cartridges -> motor-driven shaft.
    static final double TICKS_PER_MOTOR_REV = 28.0;
    static final double MOTOR_FREE_RPM = 6000.0;
    static final double CARTRIDGE_4 = 76.0 / 21.0; // REV-41-1602
    static final double CARTRIDGE_5 = 68.0 / 13.0; // REV-41-1603
    static final double GEARBOX_RATIO = CARTRIDGE_4 * CARTRIDGE_5;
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
    static final double OMNI_OFFSET_M = 0.035;

    // Loaded chassis excluding the drive motors, then the installed motors as one group.
    // Origin is the centre of the contact rectangle on the floor. Positive forward, right, up.
    // TODO weigh the loaded robot and measure its balance point. Only the rear bias is known.
    static final double CHASSIS_KG = 10.0;
    static final double CHASSIS_CG_FORWARD_M = -0.025;
    static final double CHASSIS_CG_RIGHT_M = 0.0;
    static final double CHASSIS_CG_HEIGHT_M = 0.155;
    static final double EACH_MOTOR_KG = 0.405;      // REV nominal two-stage motor assembly
    // The two motors stay at the rear even when the centre axle provides lateral grip.
    static final double REAR_MOTORS_CG_FORWARD_M = -WHEELBASE_M / 2;
    static final double FOUR_MOTORS_CG_FORWARD_M = 0.0;
    static final double MOTORS_CG_RIGHT_M = 0.0;
    static final double MOTORS_CG_HEIGHT_M = 0.045;

    // Velocity PIDF runs separately on each hub port. Keep the configured motor's defaults
    // until you have measured its response. The example override uses REV firmware units.
    static final boolean OVERRIDE_HUB_PIDF = false;
    static final double VELOCITY_P = 10.0;
    static final double VELOCITY_I = 3.0;
    static final double VELOCITY_D = 0.0;
    static final double VELOCITY_F = 32767.0 / FREE_TICKS_PER_SEC;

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

    // TODO tune gains and limits on actual tiles. The slowest wheel bounds the drivetrain.
    static final double USABLE_RPM_FRACTION = 0.80;
    static final double MAX_WHEEL_MPS = 1.20;
    static final double MAX_YAW_RAD_S = 5.0;
    static final double MAX_ROLLER_MPS = 0.85;     // allowed lateral motion at a passive roller
    static final double MAX_ACCEL_MPS2 = 2.8;
    static final double MAX_BRAKE_MPS2 = 4.0;
    // TODO tune on the chain drive. Ease into load at launch and after each reversal.
    static final double CHAIN_TAKEUP_MPS = 0.10;
    static final double CHAIN_TAKEUP_ACCEL_MPS2 = 1.5;
    static final double MAX_LATERAL_MPS2 = 2.2;
    static final double GRAVITY_MPS2 = 9.81;
    static final double TIP_MARGIN = 0.55;          // usable fraction of static tip estimate

    // Software gears scale the driver's speed range. The gearbox and encoder ratios stay fixed.
    enum Gear {
        SLOW(0.35), MEDIUM(0.65), HIGH(1.00);

        final double scale;

        Gear(double scale) {
            try {
                this.scale = scale;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid gear scale", error);
            }
        }
    }

    // Stick shaping and automatic pivot selection. Key assignments live in drivers-wish.properties.
    static final double STICK_DEADBAND = 0.06;
    static final double STICK_CUBIC_BLEND = 0.35;
    static final double TRIGGER_THRESHOLD = 0.50;
    static final double PRECISION_SCALE = 0.36;
    static final double PRACTICE_SCALE = 0.35;
    static final double AUTO_MIN_TURN = 0.08;
    static final double AUTO_CENTRE_BAND = 0.08;   // forward speed / differential speed
    static final double AUTO_SIDE_BAND = 0.12;     // relative deviation from a stopped side
    static final double AUTO_HYSTERESIS = 0.04;
    static final double AUTO_CORNER_MAX_MPS = 0.24;

    // Loop, watchdog and display
    static final int LOOP_MS = 15;
    static final int TELEMETRY_MS = 100;
    static final double MAX_RAMP_DT_S = 0.050;     // avoid a large step after a delayed sample
    static final double LOOP_GAP_S = 0.25;
    static final double FAULT_MIN_TICKS = 10.0;    // allow sparse pulses while creeping
    static final double FAULT_MIN_RATIO = 0.10;    // signed measured / commanded ticks per second
    static final double FAULT_TIME_S = 0.55;
    static final String DRIVER_FILE = "drivers-wish.properties";
    static final String PRACTICE_FILE = "drivers-wish.example.properties";
    static final String LOG_TAG = "PollenDrive";

    // Rollout scales are measured travel / nominal travel, in motor order. On the chain
    // build, calibrate each entire side using the distance per centre wheel revolution.
    enum Drivetrain {
        CHAIN_6WD(CENTRE_AXLE_FORWARD_M, TRACTION_OFFSET_M, TRACTION_DIAMETER_M, CHAIN_CENTRE_RATIO,
                new Wheel[]{Wheel.BACK_LEFT, Wheel.BACK_RIGHT}, LEFT_CHAIN_SCALE, RIGHT_CHAIN_SCALE),
        REAR_GRIP(-WHEELBASE_M / 2, GRIP_OFFSET_M, GRIP_DIAMETER_M, 1.0,
                new Wheel[]{Wheel.BACK_LEFT, Wheel.BACK_RIGHT}, 1.000, 1.000),
        FOUR_OMNI(0, OMNI_OFFSET_M, OMNI_DIAMETER_M, 1.0,
                Wheel.values(), 1.000, 1.000, 1.000, 1.000);

        final Wheel[] motors;
        final double pivotForwardM, rollerArmM, ticksPerRev;
        final double trackM, cgForwardM, cgRightM, cgHeightM;
        final double[] ticksPerMetre = new double[Wheel.values().length];

        Drivetrain(double pivotForwardM, double offsetM, double diameterM, double axleRatio,
                   Wheel[] motors, double... rollout) {
            try {
                this.motors = motors;
                this.pivotForwardM = pivotForwardM;
                rollerArmM = WHEELBASE_M / 2 + Math.abs(pivotForwardM);
                trackM = CROSS_CHANNEL_M + 2 * offsetM;
                ticksPerRev = TICKS_PER_SHAFT_REV * axleRatio;
                for (int i = 0; i < motors.length; i++) {
                    ticksPerMetre[motors[i].ordinal()] = ticksPerRev / (Math.PI * diameterM * rollout[i]);
                }
                double motorsKg = motors.length * EACH_MOTOR_KG;
                double mass = CHASSIS_KG + motorsKg;
                double motorForward = motors.length == 2 ? REAR_MOTORS_CG_FORWARD_M : FOUR_MOTORS_CG_FORWARD_M;
                cgForwardM = (CHASSIS_KG * CHASSIS_CG_FORWARD_M + motorsKg * motorForward) / mass;
                cgRightM = (CHASSIS_KG * CHASSIS_CG_RIGHT_M + motorsKg * MOTORS_CG_RIGHT_M) / mass;
                cgHeightM = (CHASSIS_KG * CHASSIS_CG_HEIGHT_M + motorsKg * MOTORS_CG_HEIGHT_M) / mass;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid drive geometry", error);
            }
        }
    }

    static void validate(Drivetrain build) {
        try {
            if (Math.abs(FORWARD_SIGN) != 1 || !(GEARBOX_RATIO > 0 && EXTERNAL_RATIO > 0
                    && TICKS_PER_MOTOR_REV > 0 && MOTOR_FREE_RPM > 0 && FREE_TICKS_PER_SEC <= 32767
                    && USABLE_RPM_FRACTION > 0 && USABLE_RPM_FRACTION <= 1)) {
                throw new IllegalArgumentException("Check encoder, RPM, ratios and polarity");
            }
            if (build == Drivetrain.CHAIN_6WD) {
                if (!(Math.abs(CENTRE_AXLE_FORWARD_M) < WHEELBASE_M / 2
                        && CHAIN_TAKEUP_MPS > 0 && CHAIN_TAKEUP_ACCEL_MPS2 > 0)) {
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
            for (Wheel wheel : build.motors) {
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
            if (!(MAX_WHEEL_MPS > 0 && MAX_YAW_RAD_S > 0 && MAX_ROLLER_MPS > 0
                    && MAX_ACCEL_MPS2 > 0 && MAX_BRAKE_MPS2 > 0 && MAX_LATERAL_MPS2 > 0
                    && LOOP_MS > 0 && LOOP_MS <= MAX_RAMP_DT_S * 1000 && MAX_RAMP_DT_S <= LOOP_GAP_S
                    && TELEMETRY_MS > 0 && FAULT_MIN_TICKS > 0 && FAULT_TIME_S > 0
                    && FAULT_MIN_RATIO > 0 && FAULT_MIN_RATIO < 1)) {
                throw new IllegalArgumentException("Check speed, acceleration and watchdog settings");
            }
            if (!(YAW_KP >= 0 && YAW_KI >= 0 && YAW_KD >= 0 && YAW_FILTER_S > 0
                    && YAW_SETTLE_S >= 0 && YAW_CHANGE_RAD_S > 0 && MAX_YAW_INTEGRAL_RAD_S >= 0
                    && MAX_YAW_CORRECTION_RAD_S >= 0 && MAX_CORRECTION_FRACTION >= 0
                    && MAX_CORRECTION_FRACTION < 1 && (!OVERRIDE_HUB_PIDF
                    || (VELOCITY_P >= 0 && VELOCITY_I >= 0 && VELOCITY_D >= 0 && VELOCITY_F >= 0)))) {
                throw new IllegalArgumentException("Check yaw and velocity gains");
            }
            if (!(Gear.SLOW.scale > 0 && Gear.SLOW.scale < Gear.MEDIUM.scale
                    && Gear.MEDIUM.scale < Gear.HIGH.scale && Gear.HIGH.scale == 1)) {
                throw new IllegalArgumentException("Gears must increase from slow to 100% in high");
            }
            if (!(STICK_DEADBAND >= 0 && STICK_DEADBAND < 1 && STICK_CUBIC_BLEND >= 0
                    && STICK_CUBIC_BLEND <= 1 && TRIGGER_THRESHOLD > 0 && TRIGGER_THRESHOLD <= 1
                    && PRECISION_SCALE > 0 && PRECISION_SCALE <= 1 && PRACTICE_SCALE > 0 && PRACTICE_SCALE <= 1
                    && AUTO_MIN_TURN > 0 && AUTO_MIN_TURN <= 1 && AUTO_CORNER_MAX_MPS >= 0
                    && AUTO_CENTRE_BAND >= 0 && AUTO_SIDE_BAND >= 0 && AUTO_HYSTERESIS >= 0
                    && AUTO_CENTRE_BAND + AUTO_SIDE_BAND + 2 * AUTO_HYSTERESIS < 1)) {
                throw new IllegalArgumentException("Check driver input settings");
            }
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("DriveConstants: " + error.getMessage(), error);
        }
    }
}
