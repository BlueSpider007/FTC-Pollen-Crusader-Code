package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.Arrays;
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
        double velocity;
        int reads, writes;
        boolean failNextWrite;

        @Override public Object invoke(Object proxy, Method method, Object[] args) {
            try {
                switch (method.getName()) {
                    case "getVelocity": reads++; return velocity;
                    case "getCurrentPosition": return 123;
                    case "setDirection": direction = (DcMotor.Direction) args[0]; break;
                    case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                    case "setZeroPowerBehavior": zero = (DcMotor.ZeroPowerBehavior) args[0]; break;
                    case "setVelocityPIDFCoefficients": break;
                    case "setPower": assert (double) args[0] == 0; break;
                    case "setVelocity":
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

        Ports() {
            super(null, null);
        }

        @Override public <T> T tryGet(Class<? extends T> type, String name) {
            try {
                lookups.add(name);
                return type.cast(devices.get(name));
            } catch (RuntimeException error) {
                throw new AssertionError("Lookup failed on " + name, error);
            }
        }
    }

    public static void main(String[] args) {
        if (!HardwareChecks.class.desiredAssertionStatus()) throw new IllegalStateException("Use java -ea");
        Ports ports = new Ports();
        Motor bl = new Motor(), br = new Motor(), fl = new Motor(), fr = new Motor();
        ports.devices.put(Wheel.BACK_LEFT.hardwareName, bl.port);
        ports.devices.put(Wheel.BACK_RIGHT.hardwareName, br.port);
        DriveController chain = new DriveController(Drivetrain.CHAIN_6WD);
        DriveController rear = new DriveController(Drivetrain.REAR_GRIP);
        DriveController four = new DriveController(Drivetrain.FOUR_OMNI);
        try (DriveHardware robot = new DriveHardware()) {
            assert robot.select(ports, chain.build) == null;
            assert ports.lookups.size() == 2 && ports.lookups.equals(ports.devices.keySet());
            assert bl.mode == DcMotor.RunMode.RUN_USING_ENCODER && br.mode == bl.mode;
            assert bl.direction == DcMotor.Direction.REVERSE && br.direction == DcMotor.Direction.FORWARD;
            assert bl.zero == DcMotor.ZeroPowerBehavior.BRAKE && br.zero == bl.zero;
            int left = Wheel.BACK_LEFT.ordinal(), right = Wheel.BACK_RIGHT.ordinal();
            chain.targetTps[left] = 500;
            chain.targetTps[right] = -600;
            robot.apply(chain);
            robot.sample();
            assert bl.velocity == FORWARD_SIGN * 500 && br.velocity == -FORWARD_SIGN * 600;
            assert robot.measuredTps[left] == 500 && robot.measuredTps[right] == -600;
            assert robot.position[left] == FORWARD_SIGN * 123;
            Arrays.fill(chain.targetTps, 0);
            robot.apply(chain);
            assert robot.select(ports, rear.build) == null;
            robot.apply(rear);
            assert robot.select(ports, chain.build) == null;
            assert ports.lookups.equals(ports.devices.keySet()) : "Looked up a front motor";

            ports.devices.put(Wheel.FRONT_LEFT.hardwareName, fl.port);
            assert robot.select(ports, four.build).contains(Wheel.FRONT_RIGHT.hardwareName);
            ports.devices.put(Wheel.FRONT_RIGHT.hardwareName, fl.port);
            assert robot.select(ports, four.build).contains("Duplicate");
            robot.sample();
            robot.apply(chain);
            assert fl.writes == 0 && fl.reads == 0;
            ports.devices.put(Wheel.FRONT_RIGHT.hardwareName, fr.port);
            assert robot.select(ports, four.build) == null;
            four.coast = Wheel.FRONT_LEFT;
            four.targetTps[Wheel.FRONT_RIGHT.ordinal()] = four.targetTps[right] = 320;
            robot.apply(four);
            robot.sample();
            assert fl.zero == DcMotor.ZeroPowerBehavior.FLOAT && bl.zero == DcMotor.ZeroPowerBehavior.BRAKE;
            assert fr.velocity == FORWARD_SIGN * 320 && br.velocity == fr.velocity;
            four.coast = null;
            robot.apply(four);
            assert fl.zero == DcMotor.ZeroPowerBehavior.BRAKE;
            assert robot.select(ports, chain.build) == null;
            assert fl.velocity == 0 && fr.velocity == 0;
            int frontWrites = fl.writes + fr.writes;
            chain.targetTps[left] = chain.targetTps[right] = 450;
            robot.apply(chain);
            robot.sample();
            assert fl.writes + fr.writes == frontWrites && fl.reads == 1 && fr.reads == 1;
            br.failNextWrite = true;
            robot.apply(chain);
            throw new AssertionError("Motor write failure was swallowed");
        } catch (IllegalStateException expected) {
            assert expected.getMessage().contains("setVelocity failed") : expected;
        }
        assert bl.velocity == 0 && br.velocity == 0;
        System.out.println("FTC motor mapping, hardware selection, signs, braking and fault shutdown passed.");
    }
}
