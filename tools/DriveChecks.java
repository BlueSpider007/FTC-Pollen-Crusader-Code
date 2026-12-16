package org.firstinspires.ftc.teamcode;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.Properties;
import java.util.Random;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;
import static org.firstinspires.ftc.teamcode.DriversWish.Button;
import static org.firstinspires.ftc.teamcode.DriversWish.Mode;

/** Dependency-free host tests. Run with tools/test-drive.sh, which enables Java assertions. */
public final class DriveChecks {
    private static final Path ASSETS = Paths.get("TeamCode/src/main/assets");
    private static final double DT = LOOP_MS / 1000.0;
    private final DriveController drive;
    private final Drivetrain build;
    private final int left = Wheel.BACK_LEFT.ordinal();
    private final int right = Wheel.BACK_RIGHT.ordinal();
    private final double[] measured = new double[WHEELS.length];
    private final DriversWish main, practice;

    private DriveChecks(Drivetrain build) throws IOException {
        try {
            this.build = build;
            drive = new DriveController(build);
            // Use known axes for the motion tests even if a driver changes their layout.
            main = fixture(false);
            practice = fixture(true);
        } catch (IOException error) {
            throw new IOException("Could not read the packaged profiles", error);
        }
    }

    private static DriversWish fixture(boolean practice) throws IOException {
        try (InputStream file = Files.newInputStream(ASSETS.resolve(practice ? PRACTICE_FILE : DRIVER_FILE))) {
            Properties values = new Properties();
            values.load(file);
            values.setProperty("layout", practice ? "TANK" : "ARCADE");
            values.setProperty("defaultTurn", practice ? "ARC" : "AUTO");
            values.setProperty("axis1", "-LEFT_Y");
            values.setProperty("axis2", practice ? "-RIGHT_Y" : "RIGHT_X");
            // Exercise the full envelope even if the driver starts in a lower gear.
            // Actual bindings are checked separately. Motion tests set pivot modes directly.
            values.setProperty("startGear", "HIGH");
            values.setProperty("gearDown", "X");
            values.setProperty("gearUp", "Y");
            values.setProperty("precision", "A");
            values.setProperty("stop", "B");
            for (Mode mode : Mode.values()) {
                if (mode != Mode.AUTO) values.setProperty(mode.name(), "NONE");
            }
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            values.store(out, null);
            return new DriversWish(new ByteArrayInputStream(out.toByteArray()), practice);
        } catch (IOException error) {
            throw new IOException("Cannot create test controls", error);
        }
    }

    public static void main(String[] args) throws IOException {
        try {
            if (!DriveChecks.class.desiredAssertionStatus()) throw new IllegalStateException("Use java -ea");
            checkBindings(DRIVER_FILE, false);
            checkBindings(PRACTICE_FILE, true);
            new DriveChecks(DEFAULT_DRIVETRAIN).profiles();
            new DriveChecks(Drivetrain.CHAIN_6WD).chainDrive();
            for (Drivetrain build : Drivetrain.values()) {
                new DriveChecks(build).interlocks();
                new DriveChecks(build).gears();
                new DriveChecks(build).wheelSpeeds();
                new DriveChecks(build).manualPivots();
                new DriveChecks(build).autoPivots();
                new DriveChecks(build).feedback();
                new DriveChecks(build).faults();
                new DriveChecks(build).stress();
                System.out.println(build + " passed (including 30,000 simulated control samples).");
            }
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Drive check failed", error);
        }
    }

    private static void checkBindings(String name, boolean practice) throws IOException {
        try {
            byte[] data = Files.readAllBytes(ASSETS.resolve(name));
            DriversWish wish = new DriversWish(new ByteArrayInputStream(data), practice);
            Properties values = new Properties();
            values.load(new ByteArrayInputStream(data));
            assert wish.gear == Gear.valueOf(values.getProperty("startGear").trim());
            assert wish.gearUp == Button.valueOf(values.getProperty("gearUp").trim());
            assert wish.gearDown == Button.valueOf(values.getProperty("gearDown").trim());
            double[] axes = new double[4];
            for (String key : new String[]{"axis1", "axis2"}) {
                String value = values.getProperty(key).trim();
                axes[DriversWish.Axis.valueOf(value.replace("-", "")).ordinal()] = value.startsWith("-") ? -1 : 1;
            }
            wish.read(axes, EnumSet.of(wish.stop));
            assert wish.stopped && wish.drive == 1;
            assert wish.turn == (wish.layout == DriversWish.Layout.ARCADE ? 1 : 0);
            EnumSet<Button> simultaneous = EnumSet.noneOf(Button.class);
            for (Mode mode : Mode.values()) {
                if (mode == Mode.AUTO) continue;
                Button key = Button.valueOf(values.getProperty(mode.name()).trim());
                if (key == Button.NONE) continue;
                simultaneous.add(key);
                EnumSet<Button> held = EnumSet.of(key);
                if (wish.precision != Button.NONE) held.add(wish.precision);
                wish.read(axes, held);
                assert wish.mode == mode && !wish.conflict && !wish.stopped;
                assert wish.precisionHeld == (wish.precision != Button.NONE);
            }
            wish.read(axes, simultaneous);
            assert wish.conflict == (simultaneous.size() > 1);
            for (String invalid : new String[]{"stop=NONE", "precision=" + wish.stop,
                    "startGear=INVALID", "gearUp=" + wish.stop, "gearDown=" + wish.stop,
                    "axis2=" + values.getProperty("axis1"), "misspelled=A", "ARC=BAD_KEY"}) {
                Properties broken = (Properties) values.clone();
                String[] pair = invalid.split("=");
                broken.setProperty(pair[0], pair[1]);
                ByteArrayOutputStream out = new ByteArrayOutputStream();
                broken.store(out, null);
                try {
                    new DriversWish(new ByteArrayInputStream(out.toByteArray()), practice);
                    throw new AssertionError("Invalid setting accepted: " + invalid);
                } catch (IllegalArgumentException expected) {
                    assert expected.getMessage().contains(name);
                }
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Check " + name, error);
        }
    }

    private void profiles() {
        try {
            main.read(new double[]{0, -1, 1, 0}, EnumSet.noneOf(Button.class));
            assert main.drive == 1 && main.turn == 1;
            main.read(new double[]{0, STICK_DEADBAND, 0.001, 0}, EnumSet.noneOf(Button.class));
            assert main.drive == 0 && main.turn == 0 && !main.precisionHeld && main.mode == Mode.AUTO;
            practice.read(new double[]{0, -1, 0, 1}, EnumSet.noneOf(Button.class));
            assert practice.drive == 0 && practice.turn == 1;
            practice.read(new double[]{0, -1, 0, 0}, EnumSet.noneOf(Button.class));
            assert practice.drive == 0.5 && practice.turn == 0.5 && practice.mode == Mode.ARC;
        } catch (RuntimeException error) {
            throw new AssertionError("Profile loading and key assignments", error);
        }
    }

    private void neutral(DriversWish wish) {
        try {
            wish.read(new double[4], EnumSet.noneOf(Button.class));
            Arrays.fill(measured, 0);
            if (build != Drivetrain.FOUR_OMNI) {
                measured[Wheel.FRONT_LEFT.ordinal()] = Double.NaN;
                measured[Wheel.FRONT_RIGHT.ordinal()] = Double.NaN;
            }
            drive.update(wish, measured, Double.NaN, DT);
            assert drive.state == DriveController.State.READY;
            assert drive.coast == null && Arrays.equals(drive.targetTps, new double[4]);
        } catch (RuntimeException error) {
            throw new AssertionError("Failed to arm at neutral", error);
        }
    }

    private void interlocks() {
        try {
            double[] forward = {0, -1, 0, 0};
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, DT);
            assert drive.state == DriveController.State.CENTRE_STICKS;
            neutral(main);
            main.read(forward, EnumSet.noneOf(Button.class));
            main.conflict = true;
            drive.update(main, measured, Double.NaN, DT);
            assert drive.state == DriveController.State.CONFLICT;
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, DT);
            assert drive.state == DriveController.State.CENTRE_STICKS;
            neutral(main);
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, DT);
            assert drive.targetTps[left] > 0;
            main.read(forward, EnumSet.of(main.stop));
            drive.update(main, measured, Double.NaN, DT);
            assert drive.state == DriveController.State.STOP_HELD;
            assert Arrays.equals(drive.targetTps, new double[4]);
            neutral(main);
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, LOOP_GAP_S + DT);
            assert drive.state == DriveController.State.LOOP_GAP;
            drive.update(main, measured, Double.NaN, DT);
            assert drive.state == DriveController.State.CENTRE_STICKS;
            assert Arrays.equals(drive.targetTps, new double[4]);
            neutral(main);
            main.drive = 1;
            drive.update(main, measured, Double.NaN, LOOP_GAP_S);
            assert drive.targetTps[left] / build.ticksPerMetre[left] <= MAX_ACCEL_MPS2 * MAX_RAMP_DT_S + 1e-8;
        } catch (RuntimeException error) {
            throw new AssertionError("Stop, conflict and timing interlocks", error);
        }
    }

    // Measured speed follows each hub setpoint with a simple first-order lag.
    private void run(DriversWish wish, int samples) {
        try {
            for (int step = 0; step < samples; step++) {
                drive.update(wish, measured, Double.NaN, DT);
                for (int i = 0; i < WHEELS.length; i++) {
                    measured[i] += (drive.targetTps[i] - measured[i]) * DT / (0.055 + DT);
                }
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Simulating " + wish.mode, error);
        }
    }

    private void gears() {
        try {
            for (DriversWish wish : new DriversWish[]{main, practice}) {
                double[] forward = {0, -1, 0, wish.practice ? -1 : 0};
                double top = drive.maxWheelMps * (wish.practice ? PRACTICE_SCALE : 1);
                // Holding an INIT button across START must not shift, even with neutral sticks.
                wish.read(new double[4], EnumSet.of(wish.gearDown));
                run(wish, 10);
                assert wish.gear == Gear.HIGH && drive.targetTps[left] == 0;
                neutral(wish);
                wish.read(forward, EnumSet.noneOf(Button.class));
                run(wish, 100);
                Button[] taps = {wish.gearDown, wish.gearDown, wish.gearDown, wish.gearUp, wish.gearUp, wish.gearUp};
                Gear[] expected = {Gear.MEDIUM, Gear.SLOW, Gear.SLOW, Gear.MEDIUM, Gear.HIGH, Gear.HIGH};
                for (int i = 0; i < taps.length; i++) {
                    double before = drive.targetTps[left] / build.ticksPerMetre[left];
                    wish.read(forward, EnumSet.of(taps[i]));
                    run(wish, 1);
                    double after = drive.targetTps[left] / build.ticksPerMetre[left];
                    assert after - before <= MAX_ACCEL_MPS2 * DT + 1e-8;
                    assert before - after <= MAX_BRAKE_MPS2 * DT + 1e-8;
                    run(wish, 100);
                    assert wish.gear == expected[i] : "Held key repeated or gear wrapped";
                    for (Wheel motor : build.motors) {
                        int j = motor.ordinal();
                        assert Math.abs(drive.targetTps[j] / build.ticksPerMetre[j] - top * expected[i].scale) < 1e-7;
                    }
                    wish.read(forward, EnumSet.noneOf(Button.class));
                    run(wish, 1);
                }
                wish.read(forward, EnumSet.of(wish.gearDown, wish.gearUp));
                run(wish, 1);
                wish.read(forward, EnumSet.of(wish.gearDown));
                run(wish, 1);
                assert wish.gear == Gear.HIGH && drive.state == DriveController.State.DRIVING;
                neutral(wish);
                wish.read(new double[4], EnumSet.of(wish.gearDown));
                run(wish, 1);
                assert wish.gear == Gear.MEDIUM && drive.targetTps[left] == 0;
                wish.read(forward, EnumSet.of(wish.precision));
                run(wish, 100);
                assert Math.abs(drive.targetTps[left] / build.ticksPerMetre[left]
                        - top * Gear.MEDIUM.scale * PRECISION_SCALE) < 1e-7;
                wish.read(forward, EnumSet.of(wish.stop, wish.gearUp));
                run(wish, 1);
                assert drive.state == DriveController.State.STOP_HELD && drive.targetTps[left] == 0;
                wish.read(new double[4], EnumSet.of(wish.gearUp));
                run(wish, 2);
                assert wish.gear == Gear.MEDIUM : "Shift leaked through stop";
                neutral(wish);
                wish.turn = 1;
                wish.mode = Mode.CENTER;
                run(wish, 100);
                assert Math.abs(drive.commandedYaw - drive.maxYaw * Gear.MEDIUM.scale
                        * (wish.practice ? PRACTICE_SCALE : 1)) < 1e-6;
                neutral(wish);
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Gear shifts, limits and stop priority", error);
        }
    }

    private void chainDrive() {
        try {
            assert Arrays.equals(build.motors, new Wheel[]{Wheel.BACK_LEFT, Wheel.BACK_RIGHT});
            assert build.cgForwardM == Drivetrain.REAR_GRIP.cgForwardM : "Motor mass moved to the centre";
            assert Math.abs(build.ticksPerRev - TICKS_PER_SHAFT_REV * CHAIN_CENTRE_RATIO) < 1e-8;
            double nominal = build.ticksPerRev / (Math.PI * TRACTION_DIAMETER_M);
            assert Math.abs(build.ticksPerMetre[left] * LEFT_CHAIN_SCALE - nominal) < 1e-8;
            assert Math.abs(build.ticksPerMetre[right] * RIGHT_CHAIN_SCALE - nominal) < 1e-8;
            double rearToCentre = CENTRE_AXLE_FORWARD_M + WHEELBASE_M / 2;
            assert build.pivotForwardM == CENTRE_AXLE_FORWARD_M;
            assert Math.abs(build.rollerArmM - Math.max(rearToCentre, WHEELBASE_M - rearToCentre)) < 1e-9;
            assert Math.abs(drive.maxYaw - Math.min(MAX_YAW_RAD_S,
                    Math.min(2 * drive.maxWheelMps / build.trackM, MAX_ROLLER_MPS / build.rollerArmM))) < 1e-8;

            neutral(main);
            main.drive = 1;
            run(main, 1);
            assert drive.targetTps[left] > 0;
            assert drive.targetTps[left] / build.ticksPerMetre[left] <= CHAIN_TAKEUP_ACCEL_MPS2 * DT + 1e-9;
            run(main, 100);
            // Reverse both chains, then just one. Each must see zero before changing sign.
            for (int pass = 0; pass < 2; pass++) {
                main.drive = pass == 0 ? -1 : 0;
                main.turn = pass;
                boolean leftZero = false, rightZero = false;
                for (int step = 0; step < 140; step++) {
                    run(main, 1);
                    leftZero |= drive.targetTps[left] == 0;
                    rightZero |= drive.targetTps[right] == 0;
                    if (pass == 0) {
                        assert drive.targetTps[left] >= 0 || leftZero;
                        assert drive.targetTps[right] >= 0 || rightZero;
                    } else {
                        assert drive.targetTps[left] <= 0 || leftZero;
                        assert drive.targetTps[right] < 0 : "Unchanged chain stopped";
                    }
                    assert drive.coast == null;
                }
                assert leftZero && (pass == 1 || rightZero);
                assert Math.signum(drive.targetTps[left]) == (pass == 0 ? -1 : 1);
                assert drive.targetTps[right] < 0;
            }
            // Transition directly from a full spin to a side pivot, including the ramp.
            main.mode = Mode.RIGHT_SIDE;
            for (int step = 0; step < 100; step++) {
                run(main, 1);
                checkChainTargets();
            }
            neutral(main);
        } catch (RuntimeException error) {
            throw new AssertionError("Chain geometry and direction changes", error);
        }
    }

    private void checkChainTargets() {
        try {
            double l = drive.targetTps[left] / build.ticksPerMetre[left];
            double r = drive.targetTps[right] / build.ticksPerMetre[right];
            double yaw = (l - r) / build.trackM;
            double cgSpeed = Math.hypot((l + r) / 2 - yaw * build.cgRightM,
                    yaw * (build.cgForwardM - build.pivotForwardM));
            assert Math.abs(yaw - drive.commandedYaw) < 1e-8;
            assert Math.abs(yaw) * cgSpeed <= MAX_LATERAL_MPS2 + 1e-8 : "Lateral acceleration during ramp";
            assert drive.coast == null && drive.mode.corner == null;
        } catch (RuntimeException error) {
            throw new AssertionError("Chain speed limits", error);
        }
    }

    private void wheelSpeeds() {
        try {
            assert Math.abs(GEARBOX_RATIO - 18.9304029304) < 1e-8;
            assert Math.abs(TICKS_PER_SHAFT_REV / EXTERNAL_RATIO - 530.051282) < 1e-5;
            assert WHEELBASE_M > 0 && WHEELBASE_M <= SIDE_CHANNEL_M;
            neutral(main);
            main.drive = 1;
            run(main, 1);
            assert drive.targetTps[left] / build.ticksPerMetre[left] <= MAX_ACCEL_MPS2 * DT + 1e-10;
            run(main, 100);
            for (Wheel wheel : build.motors) {
                double expected = drive.maxWheelMps * build.ticksPerMetre[wheel.ordinal()];
                assert Math.abs(drive.targetTps[wheel.ordinal()] - expected) < 1e-6;
                assert expected <= FREE_TICKS_PER_SEC * USABLE_RPM_FRACTION + 1e-6;
            }
            main.drive = -1;
            run(main, 100);
            assert drive.targetTps[left] < 0 && Math.abs(drive.commandedYaw) < 1e-8;
            neutral(practice);
            practice.read(new double[]{0, -1, 0, 0}, EnumSet.noneOf(Button.class));
            run(practice, 200);
            assert Math.abs(drive.targetTps[left] / build.ticksPerMetre[left]
                    - drive.maxWheelMps * PRACTICE_SCALE) < 0.005;
            assert drive.targetTps[right] == 0 : "Stationary tank stick crept";
            neutral(practice);
        } catch (RuntimeException error) {
            throw new AssertionError("Speed conversion and tank response", error);
        }
    }

    private void manualPivots() {
        try {
            Mode[] modes = {Mode.CENTER, Mode.LEFT_SIDE, Mode.RIGHT_SIDE, Mode.FRONT_LEFT,
                    Mode.FRONT_RIGHT, Mode.BACK_LEFT, Mode.BACK_RIGHT};
            Wheel[] partners = {null, null, null, Wheel.BACK_LEFT, Wheel.BACK_RIGHT,
                    Wheel.FRONT_LEFT, Wheel.FRONT_RIGHT};
            for (int i = 0; i < modes.length; i++) {
                for (int sign : new int[]{-1, 1}) {
                    neutral(main);
                    main.mode = modes[i];
                    main.drive = 1;
                    run(main, 1);
                    assert Arrays.equals(drive.targetTps, new double[4]);
                    main.turn = sign;
                    run(main, 100);
                    Mode expected = modes[i];
                    if (build == Drivetrain.REAR_GRIP && expected.side != 0) {
                        expected = expected.side < 0 ? Mode.BACK_LEFT : Mode.BACK_RIGHT;
                    } else if (build == Drivetrain.CHAIN_6WD && expected.side != 0) {
                        expected = expected.side < 0 ? Mode.LEFT_SIDE : Mode.RIGHT_SIDE;
                    }
                    assert drive.mode == expected && drive.coast == (build == Drivetrain.FOUR_OMNI ? partners[i] : null) : modes[i];
                    assert Math.signum(drive.commandedYaw) == sign;
                    double rollerArm = expected.corner == null ? build.rollerArmM : WHEELBASE_M;
                    assert Math.abs(drive.commandedYaw) * rollerArm <= MAX_ROLLER_MPS + 1e-8;
                    for (Wheel wheel : build.motors) {
                        double arm = (modes[i].side + (wheel.left ? 1 : -1)) * build.trackM / 2;
                        double mps = drive.targetTps[wheel.ordinal()] / build.ticksPerMetre[wheel.ordinal()];
                        assert Math.abs(mps - drive.commandedYaw * arm) < 1e-8 : wheel;
                    }
                }
            }
            neutral(main);
        } catch (RuntimeException error) {
            throw new AssertionError("Manual pivots", error);
        }
    }

    private void autoPivots() {
        try {
            neutral(main);
            main.turn = 0.5;
            run(main, 1);
            assert drive.mode == Mode.CENTER;
            main.drive = main.turn * drive.maxYaw * build.trackM / (2 * drive.maxWheelMps);
            run(main, 1);
            Mode rightPivot = build == Drivetrain.REAR_GRIP ? Mode.BACK_RIGHT : Mode.RIGHT_SIDE;
            assert drive.mode == rightPivot;
            main.drive *= 1 + AUTO_SIDE_BAND + AUTO_HYSTERESIS / 2;
            run(main, 1);
            assert drive.mode == rightPivot : "Hysteresis";
            main.drive /= 1 + AUTO_SIDE_BAND + AUTO_HYSTERESIS / 2;
            main.precisionHeld = true;
            run(main, 100);
            assert drive.mode == (build == Drivetrain.FOUR_OMNI ? Mode.FRONT_RIGHT : rightPivot);
            main.drive = -main.drive;
            run(main, 100);
            assert drive.mode == (build == Drivetrain.CHAIN_6WD ? Mode.LEFT_SIDE : Mode.BACK_LEFT);
            main.mode = Mode.ARC;
            run(main, 1);
            assert drive.mode == Mode.ARC && drive.coast == null;
            main.mode = Mode.AUTO;
            main.drive = 1;
            run(main, 100);
            assert drive.mode == Mode.ARC && drive.targetTps[left] > drive.targetTps[right];
        } catch (RuntimeException error) {
            throw new AssertionError("Automatic pivot selection", error);
        }
    }

    private void feedback() {
        try {
            neutral(main);
            main.drive = 0.5;
            run(main, 60);
            drive.update(main, measured, 0.6, DT);
            assert drive.commandedYaw < 0 : "Clockwise drift must produce a counterclockwise correction";
            assert Math.abs(drive.commandedYaw) <= MAX_YAW_CORRECTION_RAD_S;
            neutral(main);
            main.drive = 0.5;
            run(main, 60);
            measured[Wheel.BACK_RIGHT.ordinal()] *= 0.5;
            drive.update(main, measured, Double.NaN, DT);
            assert drive.measuredYaw > 0 && drive.commandedYaw < 0;
            neutral(main);
            main.turn = 0.4;
            run(main, 100);
            drive.update(main, measured, 0, DT);
            assert drive.commandedYaw > drive.targetYaw;
            neutral(main);
            main.drive = 0.5;
            main.turn = -1;
            run(main, 100);
            main.turn = 0;
            run(main, 100);
            assert Math.abs(drive.commandedYaw) < 0.001 : "Residual steering after turn";
            neutral(main);
            drive.update(main, measured, 3.0, DT);
            assert Arrays.equals(drive.targetTps, new double[4]) : "Feedback caused neutral creep";
        } catch (RuntimeException error) {
            throw new AssertionError("IMU and encoder feedback", error);
        }
    }

    private void faults() {
        for (double bad : new double[]{0, -1, Double.NaN}) {
            neutral(main);
            main.drive = 1;
            try {
                for (int step = 0; step < 100; step++) {
                    drive.update(main, measured, Double.NaN, DT);
                    System.arraycopy(drive.targetTps, 0, measured, 0, measured.length);
                    measured[right] *= bad;
                }
                throw new AssertionError("Encoder fault ignored");
            } catch (IllegalStateException expected) {
                assert expected.getMessage().contains("BACK_RIGHT");
                assert Arrays.equals(drive.targetTps, new double[4]);
            }
        }
        neutral(main);
        main.drive = 10 / (drive.maxWheelMps * build.ticksPerMetre[left]);
        int samples = 0;
        try {
            // Hold measured yaw at zero so correction cannot change the 10 ticks/s command.
            for (; samples < 2 / DT; samples++) {
                drive.update(main, measured, 0, DT);
                assert Math.abs(drive.targetTps[left] - 10) < 1e-8;
                System.arraycopy(drive.targetTps, 0, measured, 0, measured.length);
                measured[left] = 0;
            }
            throw new AssertionError("Low-speed stall ignored");
        } catch (IllegalStateException expected) {
            assert samples * DT >= FAULT_TIME_S && samples * DT * 10 >= FAULT_MIN_TICKS - 1e-6;
            assert expected.getMessage().contains("BACK_LEFT");
        }
    }

    private void stress() {
        try {
            neutral(main);
            Random random = new Random(2026);
            Mode[] modes = Mode.values();
            Gear[] gears = Gear.values();
            for (int step = 0; step < 30000; step++) {
                if (step % 37 == 0) {
                    main.mode = modes[random.nextInt(modes.length)];
                    main.drive = 2 * random.nextDouble() - 1;
                    main.turn = 2 * random.nextDouble() - 1;
                    main.precisionHeld = random.nextBoolean();
                    main.gear = gears[random.nextInt(gears.length)];
                }
                double dt = 0.005 + 0.035 * random.nextDouble();
                drive.update(main, measured, Double.NaN, dt);
                if (build == Drivetrain.CHAIN_6WD) checkChainTargets();
                for (Wheel wheel : WHEELS) {
                    int i = wheel.ordinal();
                    if (build != Drivetrain.FOUR_OMNI && wheel.front) {
                        assert drive.targetTps[i] == 0 && drive.coast == null;
                        continue;
                    }
                    double speed = drive.targetTps[i] / build.ticksPerMetre[i];
                    assert Double.isFinite(speed) && Math.abs(speed) <= drive.maxWheelMps + 1e-8;
                    if (drive.coast == wheel) assert speed == 0;
                    double lag = 0.04 + 0.02 * i;
                    measured[i] += (drive.targetTps[i] - measured[i]) * dt / (lag + dt);
                }
                assert Math.abs(drive.commandedYaw) <= drive.maxYaw + 1e-8;
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Variable loop timing and unequal wheel responses", error);
        }
    }
}
