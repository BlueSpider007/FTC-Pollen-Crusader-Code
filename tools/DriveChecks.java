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
import static org.firstinspires.ftc.teamcode.DriversWish.Layout;
import static org.firstinspires.ftc.teamcode.DriversWish.Mode;

/** Dependency-free host tests. Run with tools/test-drive.sh, which enables Java assertions. */
public final class DriveChecks {
    private static final Path DRIVER = Paths.get("TeamCode/src/main/assets", DRIVER_FILE);
    private static final double DT = LOOP_MS / 1000.0;
    private final DriveController drive;
    private final Drivetrain build;
    private final int left = Wheel.BACK_LEFT.ordinal();
    private final int right = Wheel.BACK_RIGHT.ordinal();
    private final double[] measured = new double[WHEELS.length];
    private final DriversWish main, tank;

    private DriveChecks(Drivetrain build) throws IOException {
        try {
            this.build = build;
            drive = new DriveController(build, VELOCITY_MODE);
            // Use known axes for the motion tests even if a driver changes their layout.
            main = fixture(Layout.ARCADE);
            tank = fixture(Layout.TANK);
        } catch (IOException error) {
            throw new IOException("Could not read the driver settings", error);
        }
    }

    static DriversWish fixture(Layout layout) throws IOException {
        try (InputStream file = Files.newInputStream(DRIVER)) {
            Properties values = new Properties();
            values.load(file);
            values.setProperty("layout", layout.name());
            values.setProperty("defaultTurn", layout == Layout.TANK ? "ARC" : "AUTO");
            values.setProperty("axis1", "-LEFT_Y");
            values.setProperty("axis2", layout == Layout.TANK ? "-RIGHT_Y" : "RIGHT_X");
            // Exercise the full envelope even if the driver starts in a lower gear.
            // Actual bindings are checked separately. Use known keys for the crab and conflict tests.
            values.setProperty("startGear", "HIGH");
            values.setProperty("gearDown", "X");
            values.setProperty("gearUp", "Y");
            values.setProperty("precision", "A");
            values.setProperty("stop", "B");
            for (Mode mode : Mode.values()) {
                if (mode != Mode.AUTO) values.setProperty(mode.name(), "NONE");
            }
            values.setProperty("CRAB", "LEFT_STICK");
            values.setProperty("CENTER", "LEFT_TRIGGER");
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            values.store(out, null);
            return new DriversWish(new ByteArrayInputStream(out.toByteArray()));
        } catch (IOException error) {
            throw new IOException("Cannot create test controls", error);
        }
    }

    public static void main(String[] args) throws IOException {
        try {
            if (!DriveChecks.class.desiredAssertionStatus()) throw new IllegalStateException("Use java -ea");
            checkBindings(DRIVER);
            checkBindings(Paths.get("doc/drivers-wish.example.properties"));
            new DriveChecks(DEFAULT_DRIVETRAIN).layouts();
            new DriveChecks(DEFAULT_DRIVETRAIN).trace();
            new DriveChecks(Drivetrain.CHAIN_6WD).chainDrive();
            new DriveChecks(Drivetrain.CHAIN_6WD).chainBrake();
            for (Drivetrain build : Drivetrain.values()) {
                new DriveChecks(build).interlocks();
                new DriveChecks(build).gears();
                new DriveChecks(build).maxGear();
                new DriveChecks(build).wheelSpeeds();
                new DriveChecks(build).manualPivots();
                new DriveChecks(build).autoPivots();
                new DriveChecks(build).crabControls();
                new DriveChecks(build).crabTransitions();
                new DriveChecks(build).crabMotion();
                new DriveChecks(build).feedback();
                new DriveChecks(build).faults();
                new DriveChecks(build).stress();
                System.out.println(build + " passed (including 30,000 simulated control samples).");
            }
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Drive check failed", error);
        }
    }

    private static void checkBindings(Path file) throws IOException {
        try {
            byte[] data = Files.readAllBytes(file);
            DriversWish wish = new DriversWish(new ByteArrayInputStream(data));
            Properties values = new Properties();
            values.load(new ByteArrayInputStream(data));
            assert wish.hardware == Button.valueOf(values.getProperty("hardware").trim());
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
            assert wish.turn == (wish.layout == Layout.ARCADE ? 1 : 0);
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
            // Buttons left free by the driver must not select a pivot, stop, change gear or slow down.
            EnumSet<Button> unused = EnumSet.allOf(Button.class);
            unused.removeAll(simultaneous);
            unused.removeAll(EnumSet.of(Button.NONE, wish.stop, wish.precision, wish.gearDown, wish.gearUp));
            wish.read(axes, EnumSet.noneOf(Button.class));
            wish.updateGear(true);
            wish.read(axes, unused);
            assert wish.mode == wish.defaultTurn && !wish.conflict && !wish.stopped && !wish.precisionHeld;
            assert !wish.updateGear(true);

            Properties max = (Properties) values.clone();
            max.setProperty("startGear", "MAX");
            ByteArrayOutputStream settings = new ByteArrayOutputStream();
            max.store(settings, null);
            assert new DriversWish(new ByteArrayInputStream(settings.toByteArray())).gear == Gear.MAX;

            for (String invalid : new String[]{"stop=NONE", "precision=" + wish.stop,
                    "startGear=INVALID", "gearUp=" + wish.stop, "gearDown=" + wish.stop,
                    "CRAB=" + wish.stop, "profile=Y", "FRONT_LEFT=DPAD_UP",
                    "axis2=" + values.getProperty("axis1"), "CENTER=" + wish.stop, "misspelled=A", "ARC=BAD_KEY"}) {
                Properties broken = (Properties) values.clone();
                String[] pair = invalid.split("=");
                broken.setProperty(pair[0], pair[1]);
                ByteArrayOutputStream out = new ByteArrayOutputStream();
                broken.store(out, null);
                try {
                    new DriversWish(new ByteArrayInputStream(out.toByteArray()));
                    throw new AssertionError("Invalid setting accepted: " + invalid);
                } catch (IllegalArgumentException expected) {
                    assert expected.getMessage().contains(DRIVER_FILE);
                }
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Check " + file, error);
        }
    }

    private void layouts() {
        try {
            main.read(new double[]{0, -1, 1, 0}, EnumSet.noneOf(Button.class));
            assert main.drive == 1 && main.turn == 1;
            main.read(new double[]{0, STICK_DEADBAND, 0.001, 0}, EnumSet.noneOf(Button.class));
            assert main.drive == 0 && main.turn == 0 && !main.precisionHeld && main.mode == Mode.AUTO;
            tank.read(new double[]{0, -1, 0, 1}, EnumSet.noneOf(Button.class));
            assert tank.drive == 0 && tank.turn == 1;
            tank.read(new double[]{0, -1, 0, 0}, EnumSet.noneOf(Button.class));
            assert tank.drive == 0.5 && tank.turn == 0.5 && tank.mode == Mode.ARC;
        } catch (RuntimeException error) {
            throw new AssertionError("Arcade and tank layouts", error);
        }
    }

    private void trace() {
        try {
            neutral(main);
            String[] columns = DriveTrace.HEADER.split(",");
            String[] row = DriveTrace.row(0, DT, drive, main, measured).split(",", -1);
            assert row.length == columns.length && row[2].equals("READY") && row[15].isEmpty();
            main.read(new double[]{1, 0, -0.5, 0}, EnumSet.of(Button.LEFT_STICK));
            run(main, 10);
            row = DriveTrace.row(10 * DT, DT, drive, main, measured).split(",", -1);
            assert row.length == columns.length && row[3].equals("CRAB");
            assert Double.parseDouble(row[7]) == drive.motorGoalTps(left) && Double.parseDouble(row[10]) == measured[right];
            assert Double.parseDouble(row[15]) < 0 && Double.parseDouble(row[18]) > 0;
        } catch (RuntimeException error) {
            throw new AssertionError("Tuning log format", error);
        }
    }

    private void neutral(DriversWish wish) {
        try {
            wish.read(new double[4], EnumSet.noneOf(Button.class));
            Arrays.fill(measured, 0);
            drive.update(wish, measured, Double.NaN, Double.NaN, DT);
            assert drive.state == DriveController.State.READY;
            assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
        } catch (RuntimeException error) {
            throw new AssertionError("Failed to arm at neutral", error);
        }
    }

    private void interlocks() {
        try {
            double[] forward = {0, -1, 0, 0};
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, Double.NaN, DT);
            assert drive.state == DriveController.State.CENTRE_STICKS;
            neutral(main);
            main.read(forward, EnumSet.noneOf(Button.class));
            main.conflict = true;
            drive.update(main, measured, Double.NaN, Double.NaN, DT);
            assert drive.state == DriveController.State.CONFLICT;
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, Double.NaN, DT);
            assert drive.state == DriveController.State.CENTRE_STICKS;
            neutral(main);
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, Double.NaN, DT);
            assert drive.targetTps[left] > 0;
            main.read(forward, EnumSet.of(main.stop));
            drive.update(main, measured, Double.NaN, Double.NaN, DT);
            assert drive.state == DriveController.State.STOP_HELD;
            assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
            neutral(main);
            main.read(forward, EnumSet.noneOf(Button.class));
            drive.update(main, measured, Double.NaN, Double.NaN, LOOP_GAP_S + DT);
            assert drive.state == DriveController.State.LOOP_GAP;
            drive.update(main, measured, Double.NaN, Double.NaN, DT);
            assert drive.state == DriveController.State.CENTRE_STICKS;
            assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
            neutral(main);
            main.drive = 1;
            drive.update(main, measured, Double.NaN, Double.NaN, LOOP_GAP_S);
            assert drive.targetTps[left] / build.ticksPerMetre[left] <= MAX_ACCEL_MPS2 * MAX_RAMP_DT_S + 1e-8;
        } catch (RuntimeException error) {
            throw new AssertionError("Stop, conflict and timing interlocks", error);
        }
    }

    // A loaded motor has a finite speed even when the controller requests more.
    // VelocityChecks exercises the actual power response above and below rated speed.
    private void run(DriversWish wish, int samples) {
        try {
            for (int step = 0; step < samples; step++) {
                drive.update(wish, measured, Double.NaN, Double.NaN, DT);
                for (int i = 0; i < WHEELS.length; i++) {
                    double speed = 0.9 * drive.nominalWheelMps * build.ticksPerMetre[i];
                    double reachable = Math.max(-speed, Math.min(speed, drive.targetTps[i]));
                    measured[i] += (reachable - measured[i]) * DT / (0.055 + DT);
                }
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Simulating " + wish.mode, error);
        }
    }

    private void gears() {
        try {
            for (DriversWish wish : new DriversWish[]{main, tank}) {
                double[] forward = {0, -1, 0, wish.layout == Layout.TANK ? -1 : 0};
                double top = drive.nominalWheelMps;
                // Holding an INIT button across START must not shift, even with neutral sticks.
                wish.read(new double[4], EnumSet.of(wish.gearDown));
                run(wish, 10);
                assert wish.gear == Gear.HIGH && drive.targetTps[left] == 0;
                neutral(wish);
                wish.read(forward, EnumSet.noneOf(Button.class));
                run(wish, 100);
                Button[] taps = {wish.gearDown, wish.gearDown, wish.gearDown, wish.gearUp,
                        wish.gearUp, wish.gearUp, wish.gearUp, wish.gearDown};
                Gear[] expected = {Gear.MEDIUM, Gear.SLOW, Gear.SLOW, Gear.MEDIUM,
                        Gear.HIGH, Gear.MAX, Gear.MAX, Gear.HIGH};
                for (int i = 0; i < taps.length; i++) {
                    double before = drive.targetTps[left] / build.ticksPerMetre[left];
                    wish.read(forward, EnumSet.of(taps[i]));
                    run(wish, 1);
                    double after = drive.targetTps[left] / build.ticksPerMetre[left];
                    assert after - before <= MAX_ACCEL_MPS2 * DT + 1e-8;
                    assert before - after <= MAX_BRAKE_MPS2 * DT + 1e-8;
                    run(wish, 100);
                    assert wish.gear == expected[i] : "Held key repeated or gear wrapped";
                    for (Wheel motor : WHEELS) {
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
                assert Math.abs(drive.commandedYaw - drive.maxYaw * Gear.MEDIUM.scale) < 1e-6;
                neutral(wish);
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Gear shifts, limits and stop priority", error);
        }
    }

    private void maxGear() {
        try {
            double top = drive.nominalWheelMps;
            for (DriversWish wish : new DriversWish[]{main, tank}) {
                for (int sign : new int[]{1, -1}) {
                    neutral(wish);
                    wish.gear = Gear.HIGH;
                    double[] forward = {0, -sign, 0, wish.layout == Layout.TANK ? -sign : 0};
                    wish.read(forward, EnumSet.of(wish.gearUp));
                    run(wish, 1);
                    assert wish.gear == Gear.MAX && drive.state == DriveController.State.DRIVING;
                    for (int i = 0; i < measured.length; i++) {
                        assert Math.abs(drive.targetTps[i] / build.ticksPerMetre[i] - sign * top) < 1e-8
                                : "Max launch ramped";
                    }
                    assert DriveTrace.row(DT, DT, drive, wish, measured).split(",")[4].equals("MAX");
                    wish.read(forward, EnumSet.of(wish.precision));
                    run(wish, 1);
                    assert Math.abs(drive.targetTps[left] / build.ticksPerMetre[left]
                            - sign * top * PRECISION_SCALE) < 1e-8 : "Max down-step ramped";
                    wish.read(forward, EnumSet.of(wish.gearDown));
                    run(wish, 1);
                    assert wish.gear == Gear.HIGH;
                    assert Math.abs(drive.targetTps[left]) / build.ticksPerMetre[left]
                            <= top * PRECISION_SCALE + MAX_ACCEL_MPS2 * DT + 1e-8 : "High lost ramp";
                }
            }
            main.gear = Gear.MAX;
            for (Mode pivot : new Mode[]{Mode.CENTER, Mode.LEFT_SIDE, Mode.RIGHT_SIDE}) {
                neutral(main);
                main.mode = pivot;
                main.turn = 1;
                run(main, 1);
                double l = drive.targetTps[left] / build.ticksPerMetre[left];
                double r = drive.targetTps[right] / build.ticksPerMetre[right];
                assert Math.abs(l - (pivot == Mode.LEFT_SIDE ? 0 : top)) < 1e-8;
                assert Math.abs(r - (pivot == Mode.RIGHT_SIDE ? 0 : -top)) < 1e-8;
                assert drive.commandedYaw > drive.maxYaw : "Normal yaw cap in Max";
                main.read(new double[]{0, 0, 1, 0}, EnumSet.of(Button.LEFT_TRIGGER, Button.X));
                run(main, 1);
                assert main.gear == Gear.HIGH && Math.abs(drive.commandedYaw) <= drive.maxYaw + 1e-8;
                main.gear = Gear.MAX;
            }
            neutral(main);
            main.mode = Mode.ARC;
            main.drive = 1;
            main.turn = 0.5;
            run(main, 1);
            double l = drive.targetTps[left] / build.ticksPerMetre[left];
            double r = drive.targetTps[right] / build.ticksPerMetre[right];
            assert Math.abs(l - top) < 1e-8 && r > 0;
            assert drive.commandedYaw * (l + r) / 2 > MAX_LATERAL_MPS2 : "Max held the cornering limit";
            main.read(new double[]{0, -1, 0, 0}, EnumSet.of(main.stop, main.gearDown));
            run(main, 1);
            assert drive.state == DriveController.State.STOP_HELD && main.gear == Gear.MAX;
            assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
            main.read(new double[]{0, -1, 0, 0}, EnumSet.noneOf(Button.class));
            run(main, 1);
            assert drive.state == DriveController.State.CENTRE_STICKS;
            neutral(main);
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Max drive on " + build, error);
        }
    }

    private void chainDrive() {
        try {
            assert Arrays.equals(WHEELS, new Wheel[]{Wheel.BACK_LEFT, Wheel.BACK_RIGHT});
            assert build.cgForwardM == Drivetrain.REAR_GRIP.cgForwardM : "Motor mass moved to the centre";
            assert Math.abs(build.ticksPerRev - TICKS_PER_SHAFT_REV * CHAIN_CENTRE_RATIO) < 1e-8;
            double nominal = build.ticksPerRev / (Math.PI * TRACTION_DIAMETER_M);
            assert Math.abs(build.ticksPerMetre[left] * LEFT_CHAIN_SCALE - nominal) < 1e-8;
            assert Math.abs(build.ticksPerMetre[right] * RIGHT_CHAIN_SCALE - nominal) < 1e-8;
            double rearToCentre = CENTRE_AXLE_FORWARD_M + WHEELBASE_M / 2;
            assert build.pivotForwardM == CENTRE_AXLE_FORWARD_M;
            assert Math.abs(build.rollerArmM - Math.max(rearToCentre, WHEELBASE_M - rearToCentre)) < 1e-9;
            assert Math.abs(drive.maxYaw - Math.min(MAX_YAW_RAD_S,
                    Math.min(2 * drive.nominalWheelMps / build.trackM, MAX_ROLLER_MPS / build.rollerArmM))) < 1e-8;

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

    private void chainBrake() {
        try {
            double reversing = CHAIN_TAKEUP_MPS / CHAIN_REVERSAL_RATIO;
            neutral(main);
            main.drive = -reversing / drive.nominalWheelMps;
            for (Wheel wheel : WHEELS) {
                int i = wheel.ordinal();
                measured[i] = 2 * CHAIN_TAKEUP_MPS * build.ticksPerMetre[i];
            }
            drive.update(main, measured, 0, Double.NaN, DT);
            assert drive.limited && drive.targetTps[left] == 0 && drive.targetTps[right] == 0;
            measured[left] *= 0.25;
            drive.update(main, measured, 0, Double.NaN, DT);
            assert drive.targetTps[left] < 0 && drive.targetTps[right] == 0;
            measured[right] *= 0.25;
            drive.update(main, measured, 0, Double.NaN, DT);
            assert drive.targetTps[right] < 0 : "Chain did not resume after braking";

            neutral(main);
            main.drive = -reversing / drive.nominalWheelMps;
            measured[right] = 2 * CHAIN_TAKEUP_MPS * build.ticksPerMetre[right];
            try {
                for (int step = 0; step < FAULT_TIME_S / DT + 2; step++) {
                    drive.update(main, measured, 0, Double.NaN, DT);
                    measured[left] = drive.targetTps[left];
                }
                throw new AssertionError("Reversal waited indefinitely");
            } catch (IllegalStateException expected) {
                assert expected.getMessage().contains("BACK_RIGHT did not slow");
                assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Measured braking on chain reversal", error);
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
            if (main.gear != Gear.MAX) {
                assert Math.abs(yaw) * cgSpeed <= MAX_LATERAL_MPS2 + 1e-8 : "Lateral acceleration during ramp";
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Chain speed limits", error);
        }
    }

    private void wheelSpeeds() {
        try {
            double twoFours = (76.0 / 21) * (76.0 / 21);
            assert Math.abs(GEARBOX_RATIO - twoFours) < 1e-8;
            assert Math.abs(TICKS_PER_SHAFT_REV / EXTERNAL_RATIO - 28 * twoFours) < 1e-5;
            assert WHEELBASE_M > 0 && WHEELBASE_M <= SIDE_CHANNEL_M;
            neutral(main);
            main.drive = 1;
            run(main, 1);
            assert drive.targetTps[left] / build.ticksPerMetre[left] <= MAX_ACCEL_MPS2 * DT + 1e-10;
            run(main, 100);
            for (Wheel wheel : WHEELS) {
                double expected = drive.nominalWheelMps * build.ticksPerMetre[wheel.ordinal()];
                assert Math.abs(drive.targetTps[wheel.ordinal()] - expected) < 1e-6;
                assert expected <= FREE_TICKS_PER_SEC + 1e-6;
            }
            assert Math.abs(Math.max(drive.targetTps[left], drive.targetTps[right]) - FREE_TICKS_PER_SEC) < 1e-6
                    : "High must use the full motor speed range";
            main.drive = -1;
            run(main, 100);
            assert drive.targetTps[left] < 0 && Math.abs(drive.commandedYaw) < 1e-8;
            // A full single-stick pivot can be limited by yaw or lateral acceleration.
            for (int moving : new int[]{left, right}) {
                int stopped = moving == left ? right : left;
                neutral(tank);
                double[] axes = moving == left ? new double[]{0, -1, 0, 0} : new double[]{0, 0, 0, -1};
                tank.read(axes, EnumSet.noneOf(Button.class));
                run(tank, 200);
                double speed = drive.targetTps[moving] / build.ticksPerMetre[moving];
                assert speed > 0 && speed <= Math.min(drive.nominalWheelMps, drive.maxYaw * build.trackM) + 1e-8;
                assert Math.abs(speed - Math.abs(drive.targetYaw) * build.trackM) < 0.005;
                assert drive.targetTps[stopped] == 0 : "Stationary tank stick crept";
            }
            neutral(tank);
        } catch (RuntimeException error) {
            throw new AssertionError("Speed conversion and tank response", error);
        }
    }

    private void manualPivots() {
        try {
            for (Mode mode : new Mode[]{Mode.CENTER, Mode.LEFT_SIDE, Mode.RIGHT_SIDE}) {
                for (int sign : new int[]{-1, 1}) {
                    neutral(main);
                    main.mode = mode;
                    main.drive = 1;
                    run(main, 1);
                    assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
                    main.turn = sign;
                    run(main, 100);
                    assert drive.mode == mode;
                    assert Math.signum(drive.commandedYaw) == sign;
                    assert Math.abs(drive.commandedYaw) * build.rollerArmM <= MAX_ROLLER_MPS + 1e-8;
                    for (Wheel wheel : WHEELS) {
                        double arm = (mode.side + (wheel.left ? 1 : -1)) * build.trackM / 2;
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
            main.drive = main.turn * drive.maxYaw * build.trackM / (2 * drive.nominalWheelMps);
            run(main, 1);
            assert drive.mode == Mode.RIGHT_SIDE;
            main.drive *= 1 + AUTO_SIDE_BAND + AUTO_HYSTERESIS / 2;
            run(main, 1);
            assert drive.mode == Mode.RIGHT_SIDE : "Hysteresis";
            main.drive /= 1 + AUTO_SIDE_BAND + AUTO_HYSTERESIS / 2;
            main.precisionHeld = true;
            run(main, 100);
            assert drive.mode == Mode.RIGHT_SIDE;
            main.drive = -main.drive;
            run(main, 100);
            assert drive.mode == Mode.LEFT_SIDE;
            main.mode = Mode.ARC;
            run(main, 1);
            assert drive.mode == Mode.ARC;
            main.mode = Mode.AUTO;
            main.drive = 1;
            run(main, 100);
            assert drive.mode == Mode.ARC && drive.targetTps[left] > drive.targetTps[right];
        } catch (RuntimeException error) {
            throw new AssertionError("Automatic pivot selection", error);
        }
    }

    private void crabControls() {
        try {
            EnumSet<Button> held = EnumSet.of(Button.LEFT_STICK);
            double start = Math.toRadians(175), wrapped = Math.toRadians(-165);
            CrabDrive crab = drive.crab;
            for (DriversWish wish : new DriversWish[]{main, tank}) {
                neutral(wish);
                wish.read(new double[]{0.5, 0, 0, 1}, held);
                drive.update(wish, measured, 0, start, DT);
                assert drive.mode == Mode.CRAB && drive.commandedYaw > 0;
                assert crab.target > 0 && crab.target < CRAB_MAX_ANGLE_RAD && crab.zero == 0;
                // The IMU crossed +180 degrees. A neutral stop keeps the L3 reference.
                wish.read(new double[]{0, 0, 0, -1}, held);
                drive.update(wish, measured, 0, wrapped, DT);
                assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
                assert Math.abs(Math.toDegrees(crab.heading) - 20) < 1e-8 && crab.error == 0;
                wish.read(new double[]{1, 0, 1, 0}, held);
                drive.update(wish, measured, 0, wrapped, DT);
                assert crab.zero > 0 && crab.target > crab.zero;
                double beforeLoss = crab.heading;
                drive.update(wish, measured, 1, Double.NaN, DT);
                assert Math.abs(crab.heading - beforeLoss - DT) < 1e-8 : "Lost heading on rate fallback";
                drive.update(wish, measured, 0, 0, DT);
                assert Math.abs(crab.heading - beforeLoss - DT) < 1e-8 : "Snapped to a new IMU reference";

                neutral(wish);
                assert drive.mode == wish.defaultTurn;
                wish.read(new double[]{-1, 0, 0, -1}, held);
                drive.update(wish, measured, 0, wrapped, DT);
                assert crab.heading == 0 && crab.zero == 0 : "New L3 press kept the old reference";
                assert crab.target < 0 && drive.commandedYaw < 0;

                for (Button other : new Button[]{wish.stop, Button.LEFT_TRIGGER}) {
                    neutral(wish);
                    wish.read(new double[]{1, 0, 0, 0}, held);
                    run(wish, 3);
                    wish.read(new double[]{1, 0, 1, 0}, EnumSet.of(Button.LEFT_STICK, other));
                    run(wish, 1);
                    assert drive.state == (other == wish.stop ? DriveController.State.STOP_HELD
                            : DriveController.State.CONFLICT);
                    assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
                    // Right Y is ignored in crab but must still be centred to rearm.
                    double[] offCentre = {0, 0, 0, -1};
                    wish.read(offCentre, held);
                    run(wish, 1);
                    wish.read(offCentre, EnumSet.noneOf(Button.class));
                    run(wish, 1);
                    assert drive.state == DriveController.State.CENTRE_STICKS;
                    assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
                }
                for (int sign : new int[]{1, -1}) {
                    neutral(wish);
                    wish.read(new double[]{0, -sign, 0, sign}, held);
                    run(wish, 80);
                    assert crab.target == 0 && Math.abs(drive.commandedYaw) < 0.01;
                    assert sign * drive.targetTps[left] > 0 && sign * drive.targetTps[right] > 0;

                    neutral(wish);
                    wish.read(new double[]{1, 0, 0, 0}, held);
                    run(wish, 15);
                    double phase = crab.phase;
                    wish.read(new double[]{1, 0, sign, 0}, held);
                    run(wish, 25);
                    assert sign * crab.zero > Math.toRadians(5) && crab.phase > phase : "Steering reset the arc";
                    double reference = crab.zero;
                    wish.read(new double[]{0.5, 0, 0, 0}, held);
                    run(wish, 20);
                    assert crab.zero == reference && crab.phase > phase : "Letting go of steering reset zero";
                    wish.read(new double[4], held);
                    run(wish, 1);
                    assert crab.zero == reference && Arrays.equals(drive.targetTps, new double[WHEELS.length]);
                    wish.read(new double[]{0, 0, sign, 0}, held);
                    run(wish, 60);
                    assert sign * (crab.zero - reference) > 0 && sign * drive.commandedYaw > 0;
                    assert Math.abs(drive.measuredForward) < 0.001;
                }
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Crab input, heading and interlocks", error);
        }
    }

    private void crabTransitions() {
        try {
            neutral(main);
            EnumSet<Button> held = EnumSet.of(Button.LEFT_STICK);
            CrabDrive crab = drive.crab;
            main.read(new double[]{1, 0, 0, 0}, held);
            run(main, (int) ((CRAB_START_S / 2 + CRAB_CYCLE_S / 4) / DT));
            double target = crab.target;
            assert target > CRAB_MAX_ANGLE_RAD * 0.8;
            // A direct reversal swaps passes. The nose should not have to snap back to zero.
            main.read(new double[]{-1, 0, 0, 0}, held);
            run(main, 1);
            assert crab.phase > Math.PI && Math.abs(crab.target - target) < drive.maxYaw * DT;
            assert crab.forwardMps < 0;
            main.read(new double[4], held);
            run(main, 40);
            double stoppedAt = crab.heading;
            main.read(new double[]{-1, 0, 0, 0}, held);
            run(main, 1);
            assert crab.phase >= Math.PI && crab.target > 0;
            assert Math.abs(crab.target - Math.min(stoppedAt, CRAB_MAX_ANGLE_RAD)) < drive.maxYaw * DT;

            double phase = crab.phase;
            main.read(new double[]{-1, 0, 0, 0}, EnumSet.of(Button.LEFT_STICK, Button.X, Button.A));
            run(main, 5);
            assert main.gear == Gear.MEDIUM && main.precisionHeld && crab.phase > phase;
            assert main.speedScale() == Gear.MEDIUM.scale * PRECISION_SCALE;
            main.read(new double[]{-1, 0, 0, 0}, held);
            run(main, 1);
            main.read(new double[]{-1, 0, 0, 0}, EnumSet.of(Button.LEFT_STICK, Button.Y));
            run(main, 1);
            assert main.gear == Gear.HIGH && !main.precisionHeld && crab.zero == 0;

            // Long steering inputs pass through the IMU wrap without spinning the goal backward.
            main.read(new double[]{-1, 0, 1, 0}, held);
            double totalSteering = 0;
            for (int step = 0; step < 8 / DT; step++) {
                double previous = crab.zero;
                run(main, 1);
                double change = Math.IEEEremainder(crab.zero - previous, 2 * Math.PI);
                assert change >= -1e-8 && change <= CRAB_ZERO_RATE_RAD_S * DT + 1e-8;
                assert Math.abs(Math.IEEEremainder(crab.target - crab.zero, 2 * Math.PI))
                        <= CRAB_MAX_ANGLE_RAD + 1e-8;
                totalSteering += change;
            }
            assert totalSteering > Math.PI : "Zero angle stopped at the wrap";
            main.read(new double[]{-1, 0, 0, 0}, EnumSet.noneOf(Button.class));
            run(main, 1);
            assert drive.mode == main.defaultTurn && Arrays.equals(drive.targetTps, new double[WHEELS.length]);

            // Shift while one chain is spinning quickly into a small reverse request.
            if (build == Drivetrain.CHAIN_6WD) {
                neutral(main);
                for (int step = 0; step < 6 / DT; step++) {
                    main.read(new double[]{1, 0, 0, 0}, step * DT < 3.2 ? held
                            : EnumSet.of(Button.LEFT_STICK, Button.X, Button.A));
                    drive.update(main, measured, Double.NaN, Double.NaN, DT);
                    checkChainTargets();
                    measured[left] += (drive.targetTps[left] - measured[left]) * DT / (0.175 + DT);
                    measured[right] += (drive.targetTps[right] - measured[right]) * DT / (0.245 + DT);
                }
                assert main.gear == Gear.MEDIUM && main.precisionHeld && drive.state == DriveController.State.DRIVING;
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Crab reversal, resuming, shifting and zero wrap", error);
        }
    }

    private void crabMotion() {
        try {
            for (DriversWish wish : new DriversWish[]{main, tank}) {
                double previous = Double.POSITIVE_INFINITY;
                for (Gear gear : new Gear[]{Gear.MAX, Gear.HIGH, Gear.MEDIUM, Gear.SLOW}) {
                    wish.gear = gear;
                    double speed = crabRun(wish, 1, 0, false, 0.055, false);
                    double slower = crabRun(wish, 1, 0, true, 0.055, false);
                    assert speed > slower && speed < previous : "Crab speed did not follow gear/precision";
                    if (gear != Gear.MAX) previous = speed;
                    if (gear == Gear.HIGH) {
                        assert Math.abs(speed + crabRun(wish, -1, 0, false, 0.055, false)) < 1e-8;
                        assert crabRun(wish, 0.5, 0, false, 0.055, false) < speed;
                        crabRun(wish, 1, 1, false, 0.055, false);
                        crabRun(wish, -1, -1, false, 0.055, false);
                        crabRun(wish, 1, 0, false, 0.168, false); // Unequal response times
                    }
                    if (drive.velocityMode == VelocityMode.SOFTWARE_PIDF) {
                        double loaded = crabRun(wish, 1, 0, false, 0.055, true);
                        assert loaded > crabRun(wish, 1, 0, true, 0.055, true);
                        assert crabRun(wish, -1, 0, false, 0.055, true) < 0;
                    }
                }
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Crab motion, gears and precision", error);
        }
    }

    // Integrate an independent differential-drive pose from simulated measured wheel speeds.
    // Test four complete cycles using IMU feedback for arcade and encoder fallback for tank.
    private double crabRun(DriversWish wish, double side, double forward, boolean precision,
                           double rightLag, boolean usePower) {
        try {
            neutral(wish);
            EnumSet<Button> held = EnumSet.of(Button.LEFT_STICK);
            if (precision) held.add(wish.precision);
            wish.read(new double[]{side, -forward, 0, 0}, held);
            double x = 0, y = 0, angle = 0, peak = 0, maxY = 0, phase = 0, distance = 0, curved = 0;
            double sweep = CRAB_MAX_ANGLE_RAD * Math.sqrt(Math.abs(wish.crabSide));
            boolean imu = wish.layout == Layout.ARCADE;
            int samples = 0, cycles = 0, changes = 0;
            double lastSpeed = 0;
            while (cycles < 4) {
                samples++;
                assert samples * DT < 120 : "Crab cycle did not finish";
                double l = measured[left] / build.ticksPerMetre[left], r = measured[right] / build.ticksPerMetre[right];
                double v = (l + r) / 2, yaw = (l - r) / build.trackM;
                drive.update(wish, measured, imu ? yaw : Double.NaN, imu ? angle : Double.NaN, DT);
                double ds = v * DT;
                x += ds * Math.sin(angle + yaw * DT / 2);
                y += ds * Math.cos(angle + yaw * DT / 2);
                angle += yaw * DT;
                maxY = Math.max(maxY, Math.abs(y));
                distance += Math.abs(ds);
                if (Math.abs(yaw) > 0.05) curved += Math.abs(ds);
                if (v * lastSpeed < 0) changes++;
                lastSpeed = v;
                if (drive.crab.phase < phase) cycles++;
                phase = drive.crab.phase;
                peak = Math.max(peak, Math.abs(drive.crab.target));
                assert drive.crab.zero == 0 && peak <= sweep + 1e-8;
                assert Math.abs(angle) < Math.PI / 2 : "Turned fully sideways";
                double range = wish.gear == Gear.MAX ? drive.wheelYaw : drive.maxYaw;
                assert Math.abs(drive.commandedYaw) <= range * wish.speedScale() + 1e-8;
                for (Wheel wheel : WHEELS) {
                    int i = wheel.ordinal();
                    assert Math.abs(drive.targetTps[i] / build.ticksPerMetre[i])
                            <= drive.nominalWheelMps * wish.speedScale() + 1e-8;
                    double lag = wheel.left ? Math.min(rightLag, 0.120) : rightLag;
                    double reachable = drive.targetTps[i];
                    if (usePower) {
                        double power = drive.software[i].power;
                        assert Math.abs(power) <= 1 && power * drive.motorGoalTps(i) >= 0;
                        if (drive.motorGoalTps(i) == 0) assert power == 0;
                        reachable = power * (wheel.left ? 0.85 : 0.91) * FREE_TICKS_PER_SEC;
                    }
                    measured[i] += (reachable - measured[i]) * DT / (lag + DT);
                }
            }
            assert peak > 0.99 * sweep && x * side > 0 && distance > 0;
            assert curved > distance / 2 : "Most travel was straight";
            if (forward == 0) {
                assert changes >= 6 : "Missing alternating forward and reverse passes";
                assert maxY < 1.5 * CRAB_HALF_STROKE_M : "Excessive fore/aft travel";
                assert Math.abs(x) > 2 * maxY : "Insufficient net lateral progress";
            } else {
                assert y * forward > 0 : "Lost diagonal request";
            }
            return x / (samples * DT);
        } catch (RuntimeException | AssertionError error) {
            throw new AssertionError("Crab path " + build + " " + wish.layout + " " + wish.gear
                    + " precision=" + precision + " x=" + side + " forward=" + forward + " lag=" + rightLag
                    + " power=" + usePower, error);
        }
    }

    private void feedback() {
        try {
            neutral(main);
            main.drive = 0.5;
            run(main, 60);
            drive.update(main, measured, 0.6, Double.NaN, DT);
            if ((YAW_KP == 0 && YAW_KI == 0 && YAW_KD == 0)
                    || MAX_YAW_CORRECTION_RAD_S == 0 || MAX_CORRECTION_FRACTION == 0) {
                assert drive.commandedYaw == 0 : "Yaw correction disabled for motor tuning";
                return;
            }
            assert drive.commandedYaw < 0 : "Clockwise drift must produce a counterclockwise correction";
            assert Math.abs(drive.commandedYaw) <= MAX_YAW_CORRECTION_RAD_S;
            neutral(main);
            main.drive = 0.5;
            run(main, 60);
            measured[Wheel.BACK_RIGHT.ordinal()] *= 0.5;
            drive.update(main, measured, Double.NaN, Double.NaN, DT);
            assert drive.measuredYaw > 0 && drive.commandedYaw < 0;
            neutral(main);
            main.turn = 0.4;
            run(main, 100);
            drive.update(main, measured, 0, Double.NaN, DT);
            assert drive.commandedYaw > drive.targetYaw;
            neutral(main);
            main.drive = 0.5;
            main.turn = -1;
            run(main, 100);
            main.turn = 0;
            run(main, 100);
            assert Math.abs(drive.commandedYaw) < 0.001 : "Residual steering after turn";
            neutral(main);
            drive.update(main, measured, 3.0, Double.NaN, DT);
            assert Arrays.equals(drive.targetTps, new double[WHEELS.length]) : "Feedback caused neutral creep";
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
                    drive.update(main, measured, Double.NaN, Double.NaN, DT);
                    System.arraycopy(drive.targetTps, 0, measured, 0, measured.length);
                    measured[right] *= bad;
                }
                throw new AssertionError("Encoder fault ignored");
            } catch (IllegalStateException expected) {
                assert expected.getMessage().contains("BACK_RIGHT");
                assert Arrays.equals(drive.targetTps, new double[WHEELS.length]);
            }
        }
        neutral(main);
        main.drive = 10 / (drive.nominalWheelMps * build.ticksPerMetre[left]);
        int samples = 0;
        try {
            // Hold measured yaw at zero so correction cannot change the 10 ticks/s command.
            for (; samples < 2 / DT; samples++) {
                drive.update(main, measured, 0, Double.NaN, DT);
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
                    if (main.mode == Mode.CRAB) {
                        main.read(new double[]{2 * random.nextDouble() - 1, -main.drive, main.turn, 0},
                                EnumSet.of(Button.LEFT_STICK));
                    } else {
                        main.crabSide = 0;
                    }
                    main.precisionHeld = random.nextBoolean();
                    main.gear = gears[random.nextInt(gears.length)];
                }
                double dt = 0.005 + 0.035 * random.nextDouble();
                drive.update(main, measured, Double.NaN, Double.NaN, dt);
                if (build == Drivetrain.CHAIN_6WD) checkChainTargets();
                for (Wheel wheel : WHEELS) {
                    int i = wheel.ordinal();
                    double speed = drive.targetTps[i] / build.ticksPerMetre[i];
                    assert Double.isFinite(speed) && Math.abs(speed) <= drive.nominalWheelMps + 1e-8;
                    double lag = 0.04 + 0.02 * i;
                    measured[i] += (drive.targetTps[i] - measured[i]) * dt / (lag + dt);
                }
                double range = main.gear == Gear.MAX ? drive.wheelYaw : drive.maxYaw;
                assert Math.abs(drive.commandedYaw) <= range + 1e-8;
            }
        } catch (RuntimeException error) {
            throw new AssertionError("Variable loop timing and unequal wheel responses", error);
        }
    }
}
