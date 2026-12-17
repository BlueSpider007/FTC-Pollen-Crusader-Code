package org.firstinspires.ftc.teamcode;

import java.io.IOException;
import java.io.InputStream;
import java.util.EnumMap;
import java.util.EnumSet;
import java.util.Properties;

import static org.firstinspires.ftc.teamcode.DriveConstants.*;

/** Loaded once in INIT. Converts gamepad state into a signed, normalized driver request. */
final class DriversWish {
    enum Layout { ARCADE, TANK }
    enum Axis { LEFT_X, LEFT_Y, RIGHT_X, RIGHT_Y }
    enum Button {
        A, B, X, Y, DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT,
        LEFT_BUMPER, RIGHT_BUMPER, LEFT_TRIGGER, RIGHT_TRIGGER, LEFT_STICK, RIGHT_STICK, NONE
    }
    enum Mode {
        AUTO(0, false), ARC(0, false), CENTER(0, true),
        LEFT_SIDE(-1, true), RIGHT_SIDE(1, true), CRAB(0, false);

        final int side; // -1 left, 0 centre or free arc, +1 right
        final boolean pivot;

        Mode(int side, boolean pivot) {
            try {
                this.side = side;
                this.pivot = pivot;
            } catch (RuntimeException error) {
                throw new IllegalArgumentException("Invalid pivot side " + side, error);
            }
        }
    }

    final Layout layout;
    final Button hardware, stop, precision, gearUp, gearDown;
    final Mode defaultTurn;
    private final Axis first, second;
    private final boolean invertFirst, invertSecond;
    private final EnumMap<Button, Mode> overrides = new EnumMap<>(Button.class);
    private final EnumSet<Button> assigned = EnumSet.noneOf(Button.class);

    // Positive drive is forward. Positive turn is clockwise. Positive crabSide moves right.
    double drive, turn, crabSide;
    boolean sticksNeutral = true;
    boolean precisionHeld, stopped, conflict;
    Gear gear;
    private boolean upHeld, downHeld, shiftReady;
    Mode mode;

    DriversWish(InputStream stream) throws IOException {
        try {
            Properties values = new Properties();
            values.load(stream);
            layout = Layout.valueOf(setting(values, "layout"));
            String axis1 = setting(values, "axis1");
            String axis2 = setting(values, "axis2");
            invertFirst = axis1.startsWith("-");
            invertSecond = axis2.startsWith("-");
            first = Axis.valueOf(invertFirst ? axis1.substring(1) : axis1);
            second = Axis.valueOf(invertSecond ? axis2.substring(1) : axis2);
            if (first == second) throw new IllegalArgumentException("Use two different axes");
            defaultTurn = Mode.valueOf(setting(values, "defaultTurn"));
            if (defaultTurn != Mode.AUTO && defaultTurn != Mode.ARC) {
                throw new IllegalArgumentException("defaultTurn must be AUTO or ARC");
            }
            mode = defaultTurn;
            // Hardware selection is only available in INIT. Its key is free after START.
            hardware = Button.valueOf(setting(values, "hardware"));
            gear = Gear.valueOf(setting(values, "startGear"));
            gearUp = binding(values, "gearUp");
            gearDown = binding(values, "gearDown");
            stop = binding(values, "stop");
            precision = binding(values, "precision");
            if (stop == Button.NONE) throw new IllegalArgumentException("Choose a stop button");
            for (Mode override : Mode.values()) {
                if (override == Mode.AUTO) continue;
                Button button = binding(values, override.name());
                if (button != Button.NONE) overrides.put(button, override);
            }
            if (!values.isEmpty()) throw new IllegalArgumentException("Unknown keys " + values.keySet());
        } catch (RuntimeException error) {
            throw new IllegalArgumentException(DRIVER_FILE + ": " + error.getMessage(), error);
        }
    }

    private static String setting(Properties values, String name) {
        try {
            String value = (String) values.remove(name);
            if (value == null || value.trim().isEmpty()) throw new IllegalArgumentException("Missing " + name);
            return value.trim();
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Setting " + name + ": " + error.getMessage(), error);
        }
    }

    private Button binding(Properties values, String name) {
        try {
            Button button = Button.valueOf(setting(values, name));
            if (button != Button.NONE && !assigned.add(button)) {
                throw new IllegalArgumentException(button + " is assigned twice");
            }
            return button;
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Binding " + name + ": " + error.getMessage(), error);
        }
    }

    void read(double[] axes, EnumSet<Button> held) {
        try {
            // A mode that ignores a stick must not bypass the neutral start/stop interlock.
            sticksNeutral = true;
            for (double axis : axes) {
                if (!Double.isFinite(axis)) throw new IllegalArgumentException("Non-finite stick input");
                if (Math.abs(axis) > STICK_DEADBAND) sticksNeutral = false;
            }
            upHeld = held.contains(gearUp);
            downHeld = held.contains(gearDown);
            precisionHeld = held.contains(precision);
            stopped = held.contains(stop);
            conflict = false;
            Mode requested = null;
            for (Button button : held) {
                Mode override = overrides.get(button);
                if (override == null) continue;
                if (requested != null) conflict = true;
                requested = override;
            }
            mode = requested == null ? defaultTurn : requested;
            if (mode == Mode.CRAB) {
                crabSide = shape(axes[Axis.LEFT_X.ordinal()]);
                drive = shape(-axes[Axis.LEFT_Y.ordinal()]);
                turn = shape(axes[Axis.RIGHT_X.ordinal()]);
            } else {
                crabSide = 0;
                double a = shape(axes[first.ordinal()] * (invertFirst ? -1 : 1));
                double b = shape(axes[second.ordinal()] * (invertSecond ? -1 : 1));
                drive = layout == Layout.TANK ? (a + b) / 2 : a;
                turn = layout == Layout.TANK ? (a - b) / 2 : b;
            }
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Could not read " + layout + " controls", error);
        }
    }

    // Called only during active driving. Require a release after START, a stop or a double press.
    boolean updateGear(boolean armed) {
        try {
            Gear previous = gear;
            if (armed && shiftReady && upHeld != downHeld) {
                if (upHeld) gear = gear == Gear.SLOW ? Gear.MEDIUM : Gear.HIGH;
                else gear = gear == Gear.HIGH ? Gear.MEDIUM : Gear.SLOW;
            }
            shiftReady = armed && !upHeld && !downHeld;
            return gear != previous;
        } catch (RuntimeException error) {
            throw new IllegalStateException("Gear selection failed", error);
        }
    }

    double speedScale() {
        try {
            return gear.scale * (precisionHeld ? PRECISION_SCALE : 1);
        } catch (RuntimeException error) {
            throw new IllegalStateException("Invalid speed selection", error);
        }
    }

    private static double shape(double input) {
        try {
            if (!Double.isFinite(input)) throw new IllegalArgumentException("Non-finite stick input");
            double magnitude = Math.min(1, Math.abs(input));
            if (magnitude <= STICK_DEADBAND) return 0;
            double x = (magnitude - STICK_DEADBAND) / (1 - STICK_DEADBAND);
            return Math.copySign(x * (1 - STICK_CUBIC_BLEND + STICK_CUBIC_BLEND * x * x), input);
        } catch (RuntimeException error) {
            throw new IllegalArgumentException("Invalid stick value " + input, error);
        }
    }
}
