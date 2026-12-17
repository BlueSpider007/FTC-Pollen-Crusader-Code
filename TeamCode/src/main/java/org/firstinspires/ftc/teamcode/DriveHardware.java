package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.LinkedHashMap;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;

/** Owns the motors from first lookup through shutdown, including partly completed INIT. */
final class DriveHardware implements AutoCloseable {
    private final DcMotorEx[] motors = new DcMotorEx[WHEELS.length];
    private final VelocityMode velocityMode;
    private final Map<LynxModule, LynxModule.BulkCachingMode> caches = new LinkedHashMap<>();
    private Drivetrain build;
    private IMU imu;

    final double[] measuredTps = new double[WHEELS.length];
    final int[] position = new int[WHEELS.length];
    final PIDFCoefficients[] velocityPidf = new PIDFCoefficients[WHEELS.length];
    double imuYaw = Double.NaN;
    double imuHeading = Double.NaN;
    String yawSource = "encoders";

    DriveHardware(VelocityMode velocityMode) {
        try {
            if (velocityMode == null) throw new IllegalArgumentException("Select a motor velocity mode");
            this.velocityMode = velocityMode;
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Drive hardware: " + error.getMessage(), error);
        }
    }

    void initialize(HardwareMap map, Drivetrain initial) {
        try {
            String problem = select(map, initial);
            if (problem != null) throw new IllegalStateException(problem);
            for (LynxModule hub : map.getAll(LynxModule.class)) {
                caches.put(hub, hub.getBulkCachingMode());
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            }
            if (USE_IMU) initializeImu(map);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Drive hardware: " + error.getMessage(), error);
        }
    }

    /** INIT only. Check every required name before changing anything on the current build. */
    String select(HardwareMap map, Drivetrain requested) {
        try {
            DcMotorEx[] next = new DcMotorEx[WHEELS.length];
            for (Wheel wheel : WHEELS) {
                DcMotorEx motor = map.tryGet(DcMotorEx.class, wheel.hardwareName);
                if (motor == null) return "Missing " + wheel.hardwareName + " for " + requested;
                for (DcMotorEx other : next) {
                    if (motor == other) return "Duplicate motor for " + wheel;
                }
                next[wheel.ordinal()] = motor;
            }
            for (Wheel wheel : WHEELS) {
                int i = wheel.ordinal();
                if (motors[i] == next[i]) continue;
                if (motors[i] != null) stopMotor(motors[i]);
                DcMotorEx motor = motors[i] = next[i];
                motor.setPower(0);
                motor.setDirection(wheel.reverse ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                if (velocityMode == VelocityMode.SOFTWARE_PIDF) {
                    // Encoder reads stay available. Calling setVelocity here would
                    // put the REV controller back into RUN_USING_ENCODER.
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    motor.setPower(0);
                    continue;
                }
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                if (velocityMode == VelocityMode.HUB_PIDF) {
                    motor.setVelocityPIDFCoefficients(VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F);
                }
                motor.setVelocity(0);
                // Optional INIT diagnostics. Some controllers cannot report coefficients.
                try {
                    velocityPidf[i] = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
                } catch (RuntimeException unavailable) {
                    velocityPidf[i] = null;
                }
            }
            build = requested;
            return null;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Selecting " + requested + ": " + error.getMessage(), error);
        }
    }

    private void initializeImu(HardwareMap map) {
        try {
            RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.valueOf(HUB_LOGO_FACING),
                    RevHubOrientationOnRobot.UsbFacingDirection.valueOf(HUB_USB_FACING));
            imu = map.get(IMU.class, IMU_NAME);
            if (!imu.initialize(new IMU.Parameters(orientation))) {
                throw new IllegalStateException("IMU initialization failed");
            }
            yawSource = "IMU";
        } catch (RuntimeException error) {
            imu = null;
            yawSource = "encoders (IMU init failed)";
            RobotLog.ww(LOG_TAG, error, yawSource);
        }
    }

    void sample(boolean readHeading) {
        try {
            // Velocities and positions come from the same bulk sample on each hub.
            for (LynxModule hub : caches.keySet()) hub.clearBulkCache();
            for (Wheel wheel : WHEELS) {
                int i = wheel.ordinal();
                measuredTps[i] = FORWARD_SIGN * motors[i].getVelocity();
                position[i] = FORWARD_SIGN * motors[i].getCurrentPosition();
            }
        } catch (RuntimeException error) {
            throw new IllegalStateException("Encoder read: " + error.getMessage(), error);
        }
        if (imu != null) sampleImu(imu, readHeading);
    }

    // IMU failure is recoverable. Encoder failure above is fatal.
    void sampleImu(IMU sensor, boolean readHeading) {
        try {
            // SDK +Z points up, so positive zRotationRate is counterclockwise.
            imuYaw = -sensor.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
            if (!Double.isFinite(imuYaw)) throw new IllegalStateException("Invalid IMU rate");
            imuHeading = Double.NaN;
            if (readHeading) {
                imuHeading = -sensor.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                if (!Double.isFinite(imuHeading)) throw new IllegalStateException("Invalid IMU heading");
            }
        } catch (RuntimeException error) {
            imu = null;
            imuYaw = Double.NaN;
            imuHeading = Double.NaN;
            yawSource = "encoders (IMU lost)";
            RobotLog.ww(LOG_TAG, error, yawSource);
        }
    }

    void apply(DriveController controller) {
        try {
            if (controller.build != build) throw new IllegalStateException("Wrong drivetrain selected");
            if (controller.velocityMode != velocityMode) throw new IllegalStateException("Wrong velocity mode");
            for (Wheel wheel : WHEELS) {
                int i = wheel.ordinal();
                if (velocityMode == VelocityMode.SOFTWARE_PIDF) {
                    motors[i].setPower(FORWARD_SIGN * controller.software[i].power);
                } else {
                    motors[i].setVelocity(FORWARD_SIGN * controller.targetTps[i]);
                }
            }
        } catch (RuntimeException error) {
            throw new IllegalStateException("Motor command: " + error.getMessage(), error);
        }
    }

    private void stopMotor(DcMotorEx motor) {
        try {
            if (velocityMode == VelocityMode.SOFTWARE_PIDF) motor.setPower(0);
            else motor.setVelocity(0);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Could not stop motor in " + velocityMode, error);
        }
    }

    /** A failure on one port must never prevent attempting to stop the others. */
    @Override public void close() {
        for (Wheel wheel : WHEELS) {
            DcMotorEx motor = motors[wheel.ordinal()];
            if (motor == null) continue;
            try {
                stopMotor(motor);
            } catch (RuntimeException error) {
                RobotLog.ee(LOG_TAG, error, "Zero command failed on " + wheel);
                try {
                    motor.setMotorDisable();
                } catch (RuntimeException disableError) {
                    RobotLog.ee(LOG_TAG, disableError, "Disable failed on " + wheel);
                }
            }
            try {
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            } catch (RuntimeException error) {
                RobotLog.ee(LOG_TAG, error, "Brake failed on " + wheel);
            }
        }
        for (LynxModule hub : caches.keySet()) {
            try {
                hub.clearBulkCache();
                hub.setBulkCachingMode(caches.get(hub));
            } catch (RuntimeException error) {
                RobotLog.ee(LOG_TAG, error, "Could not restore hub caching");
            }
        }
    }
}
