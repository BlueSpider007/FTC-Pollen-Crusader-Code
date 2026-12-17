package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.io.IOException;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;

/** Test the production hardware adapter with the real FTC API and in-memory ports. */
public final class HardwareChecks {
    private static final class Motor implements InvocationHandler {
        final DcMotorEx port = (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, this);
        DcMotor.Direction direction;
        DcMotor.ZeroPowerBehavior zero;
        DcMotor.RunMode mode;
        double velocity, power;
        int reads, writes, gainReads, gainWrites;
        boolean failNextWrite, noReadback;

        @Override public Object invoke(Object proxy, Method method, Object[] args) {
            try {
                switch (method.getName()) {
                    case "getVelocity": reads++; return velocity;
                    case "getCurrentPosition": return 123;
                    case "setDirection": direction = (DcMotor.Direction) args[0]; break;
                    case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                    case "setZeroPowerBehavior":
                        zero = (DcMotor.ZeroPowerBehavior) args[0];
                        assert zero == DcMotor.ZeroPowerBehavior.BRAKE : "Released a drive motor";
                        break;
                    case "setVelocityPIDFCoefficients":
                        gainWrites++;
                        assert mode == DcMotor.RunMode.RUN_USING_ENCODER;
                        assert (double) args[0] == VELOCITY_P && (double) args[1] == VELOCITY_I;
                        assert (double) args[2] == VELOCITY_D && (double) args[3] == VELOCITY_F;
                        break;
                    case "getPIDFCoefficients":
                        gainReads++;
                        assert args[0] == DcMotor.RunMode.RUN_USING_ENCODER;
                        if (noReadback) throw new UnsupportedOperationException();
                        return new PIDFCoefficients(10, 3, 0, 11.7);
                    case "setPower":
                        if (failNextWrite) {
                            failNextWrite = false;
                            throw new IllegalStateException("Simulated power error");
                        }
                        power = (double) args[0];
                        assert Math.abs(power) <= 1;
                        assert power == 0 || mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER;
                        break;
                    case "setVelocity":
                        assert mode == DcMotor.RunMode.RUN_USING_ENCODER : "Velocity command re-enabled hub PIDF";
                        if (failNextWrite) {
                            failNextWrite = false;
                            throw new IllegalStateException("Simulated port error");
                        }
                        velocity = (double) args[0];
                        writes++;
                        break;
                    default: throw new AssertionError("Unexpected motor call " + method);
                }
                return null;
            } catch (RuntimeException error) {
                throw new IllegalStateException(method.getName() + " failed", error);
            }
        }
    }

    private static final class Ports extends HardwareMap {
        final Map<String, DcMotorEx> devices = new HashMap<>();
        final Set<String> lookups = new HashSet<>();
        int headingReads;

        Ports() {
            super(null, null);
        }

        // The REV orientation initializer uses Android OpenGL. Here the proxy
        // supplies readings in robot coordinates after the SDK transformation.
        final IMU imu = (IMU) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{IMU.class},
                    (proxy, method, args) -> {
                        switch (method.getName()) {
                            case "getRobotAngularVelocity":
                                assert args[0] == AngleUnit.RADIANS;
                                return new AngularVelocity(AngleUnit.RADIANS, 0, 0, -0.75f, 1);
                            case "getRobotYawPitchRollAngles":
                                headingReads++;
                                return new YawPitchRollAngles(AngleUnit.RADIANS, -1.5, 0, 0, 1);
                            default: throw new AssertionError("Unexpected IMU call " + method);
                        }
                    });

        @Override public <T> T tryGet(Class<? extends T> type, String name) {
            try {
                lookups.add(name);
                return type.cast(devices.get(name));
            } catch (RuntimeException error) {
                throw new AssertionError("Lookup failed on " + name, error);
            }
        }
    }

    public static void main(String[] args) throws IOException {
        if (!HardwareChecks.class.desiredAssertionStatus()) throw new IllegalStateException("Use java -ea");
        hub(VelocityMode.HUB_DEFAULT);
        hub(VelocityMode.HUB_PIDF);
        software();
        System.out.println("FTC motor mapping, all velocity modes, IMU, signs, braking and fault shutdown passed.");
    }

    private static void hub(VelocityMode velocityMode) {
        Ports ports = new Ports();
        Motor bl = new Motor(), br = new Motor();
        br.noReadback = true;
        ports.devices.put(Wheel.BACK_LEFT.hardwareName, bl.port);
        ports.devices.put(Wheel.BACK_RIGHT.hardwareName, br.port);
        DriveController chain = new DriveController(Drivetrain.CHAIN_6WD, velocityMode);
        DriveController rear = new DriveController(Drivetrain.REAR_GRIP, velocityMode);
        try (DriveHardware robot = new DriveHardware(velocityMode)) {
            assert robot.select(ports, chain.build) == null;
            assert ports.lookups.size() == 2 && ports.lookups.equals(ports.devices.keySet());
            assert bl.mode == DcMotor.RunMode.RUN_USING_ENCODER && br.mode == bl.mode;
            assert bl.direction == DcMotor.Direction.REVERSE && br.direction == DcMotor.Direction.FORWARD;
            assert bl.zero == DcMotor.ZeroPowerBehavior.BRAKE && br.zero == bl.zero;
            int left = Wheel.BACK_LEFT.ordinal(), right = Wheel.BACK_RIGHT.ordinal();
            assert robot.velocityPidf[left].f == 11.7 && robot.velocityPidf[right] == null;
            chain.targetTps[left] = 500;
            chain.targetTps[right] = -600;
            robot.apply(chain);
            robot.sample(false);
            robot.sampleImu(ports.imu, false);
            assert ports.headingReads == 0 && Double.isNaN(robot.imuHeading);
            assert robot.imuYaw == 0.75;
            assert bl.velocity == FORWARD_SIGN * 500 && br.velocity == -FORWARD_SIGN * 600;
            assert robot.measuredTps[left] == 500 && robot.measuredTps[right] == -600;
            assert robot.position[left] == FORWARD_SIGN * 123;
            Arrays.fill(chain.targetTps, 0);
            robot.apply(chain);
            // An invalid map must leave the active hardware untouched.
            int writes = bl.writes + br.writes;
            ports.devices.remove(Wheel.BACK_RIGHT.hardwareName);
            assert robot.select(ports, rear.build).contains(Wheel.BACK_RIGHT.hardwareName);
            ports.devices.put(Wheel.BACK_RIGHT.hardwareName, bl.port);
            assert robot.select(ports, rear.build).contains("Duplicate");
            assert bl.writes + br.writes == writes;
            robot.apply(chain);
            ports.devices.put(Wheel.BACK_RIGHT.hardwareName, br.port);

            assert robot.select(ports, rear.build) == null;
            rear.targetTps[left] = 320;
            robot.apply(rear);
            robot.sample(false);
            assert bl.velocity == FORWARD_SIGN * 320 && br.velocity == 0;
            assert robot.measuredTps[left] == 320 && robot.measuredTps[right] == 0;
            Arrays.fill(rear.targetTps, 0);
            robot.apply(rear);
            assert robot.select(ports, chain.build) == null;
            assert ports.lookups.equals(ports.devices.keySet()) : "Looked up a non-drive motor";
            chain.targetTps[left] = chain.targetTps[right] = 450;
            robot.apply(chain);
            robot.sample(true);
            robot.sampleImu(ports.imu, true);
            assert ports.headingReads == 1 && robot.imuHeading == 1.5;
            robot.sampleImu(ports.imu, false);
            assert ports.headingReads == 1 && Double.isNaN(robot.imuHeading);
            assert bl.reads == 3 && br.reads == 3;
            assert bl.gainReads == 1 && br.gainReads == 1 : "PIDF should only be read at setup";
            assert bl.gainWrites == (velocityMode == VelocityMode.HUB_PIDF ? 1 : 0) && br.gainWrites == bl.gainWrites;
            assert bl.velocity == FORWARD_SIGN * 450 && br.velocity == bl.velocity;
            br.failNextWrite = true;
            robot.apply(chain);
            throw new AssertionError("Motor write failure was swallowed");
        } catch (IllegalStateException expected) {
            assert expected.getMessage().contains("setVelocity failed") : expected;
        }
        assert bl.velocity == 0 && br.velocity == 0;
    }

    private static void software() throws IOException {
        Ports ports = new Ports();
        Motor bl = new Motor(), br = new Motor();
        ports.devices.put(Wheel.BACK_LEFT.hardwareName, bl.port);
        ports.devices.put(Wheel.BACK_RIGHT.hardwareName, br.port);
        int left = Wheel.BACK_LEFT.ordinal(), right = Wheel.BACK_RIGHT.ordinal();
        double dt = LOOP_MS / 1000.0;
        DriveController drive = new DriveController(DEFAULT_DRIVETRAIN, VelocityMode.SOFTWARE_PIDF);
        DriversWish wish = DriveChecks.fixture(DriversWish.Layout.ARCADE);
        try (DriveHardware robot = new DriveHardware(drive.velocityMode)) {
            assert robot.select(ports, drive.build) == null;
            assert bl.mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER && br.mode == bl.mode;
            assert bl.power == 0 && br.power == 0;
            assert bl.zero == DcMotor.ZeroPowerBehavior.BRAKE && br.zero == bl.zero;
            drive.update(wish, robot.measuredTps, 0, Double.NaN, dt);
            wish.mode = DriversWish.Mode.CENTER;
            wish.turn = 1;
            drive.update(wish, robot.measuredTps, 0, Double.NaN, dt);
            robot.apply(drive);
            assert bl.power == FORWARD_SIGN * drive.software[left].power && bl.power * FORWARD_SIGN > 0;
            assert br.power == FORWARD_SIGN * drive.software[right].power && br.power * FORWARD_SIGN < 0;
            bl.velocity = FORWARD_SIGN * 125;
            br.velocity = FORWARD_SIGN * -110;
            robot.sample(false);
            assert robot.measuredTps[left] == 125 && robot.measuredTps[right] == -110;
            assert robot.position[right] == FORWARD_SIGN * 123;
            wish.stopped = true;
            drive.update(wish, robot.measuredTps, 0, Double.NaN, dt);
            robot.apply(drive);
            assert bl.power == 0 && br.power == 0;

            wish.stopped = false;
            wish.turn = 0;
            bl.velocity = br.velocity = 0;
            robot.sample(false);
            drive.update(wish, robot.measuredTps, 0, Double.NaN, dt);
            wish.read(new double[]{0, -1, 0, 0}, EnumSet.of(wish.gearUp));
            drive.update(wish, robot.measuredTps, 0, Double.NaN, dt);
            robot.apply(drive);
            assert wish.gear == Gear.MAX;
            assert bl.power * FORWARD_SIGN > 0 && br.power * FORWARD_SIGN > 0;
            assert bl.power == FORWARD_SIGN * drive.software[left].power;
            assert br.power == FORWARD_SIGN * drive.software[right].power;
            drive.update(wish, robot.measuredTps, 0, Double.NaN, LOOP_GAP_S + dt);
            robot.apply(drive);
            assert drive.state == DriveController.State.LOOP_GAP && bl.power == 0 && br.power == 0;
            wish.read(new double[4], EnumSet.noneOf(DriversWish.Button.class));
            drive.update(wish, robot.measuredTps, 0, Double.NaN, dt);
            wish.turn = 1;
            drive.update(wish, robot.measuredTps, 0, Double.NaN, dt);
            br.failNextWrite = true;
            robot.apply(drive);
            throw new AssertionError("Power write failure was swallowed");
        } catch (IllegalStateException expected) {
            assert expected.getMessage().contains("setPower failed") : expected;
        }
        assert bl.power == 0 && br.power == 0;
        for (Motor motor : new Motor[]{bl, br}) {
            assert motor.mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER;
            assert motor.gainWrites == 0 && motor.gainReads == 0 && motor.writes == 0;
        }
    }
}
