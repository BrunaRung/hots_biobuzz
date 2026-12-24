package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Every number you may need to change on the field, in one place.
 *
 * Two ways to change one:
 *   1. On the robot: run "Aim Tuning" (or "Drive Calibration"). Changes are saved on the Control Hub
 *      straight away, survive a restart, and are used by the TeleOp too.
 *   2. Here: edit the default and deploy. A value saved on the robot WINS over the default here.
 *      To go back to the default, select it in "Aim Tuning" and press the right stick button.
 */
public final class Tuning {

    private static final String FILE_NAME = "hots_tuning.txt";
    private static final List<Value> ALL = new ArrayList<>();

    // ---- Aiming (feel) ----
    /** + aims further LEFT. Use it if shots always miss to the same side. */
    static final Value AIM_OFFSET = add("Aim offset (deg, + = left)", 0, 0.5, -45, 45);
    static final Value AIM_KP = add("Aim kP (power per deg)", 0.020, 0.001, 0, 0.2);
    static final Value AIM_KD = add("Aim kD (brakes the turn)", 0.0020, 0.0002, 0, 0.05);
    /** Smallest power that really turns the robot. Too low: it stops short. Too high: it shakes. */
    static final Value AIM_MIN_POWER = add("Aim min power", 0.08, 0.01, 0, 0.5);
    static final Value AIM_MAX_POWER = add("Aim max power", 0.50, 0.05, 0.05, 1);
    static final Value AIM_TOLERANCE = add("Aim tolerance (deg)", 1.5, 0.25, 0.25, 15);

    // ---- Flywheel speed by distance, only while aiming. 0 per inch = off, speed never changes. ----
    static final Value FLYWHEEL_PER_INCH = add("Flywheel +ticks/s per inch", 0, 0.5, -50, 50);
    static final Value FLYWHEEL_REF_DISTANCE = add("Flywheel ref distance (in)", 48, 1, 0, 150);

    // ---- Where the Limelight is on the robot. MEASURE THESE. ----
    static final Value CAMERA_HEIGHT = add("Camera height (in, tiles to lens)", 10, 0.25, 0, 30);
    static final Value CAMERA_PITCH = add("Camera pitch (deg, + = up)", 30, 0.25, 0, 80);
    /** 0 = looks out of the intake side, 180 = looks out of the launcher side, 90 = left. */
    static final Value CAMERA_YAW = add("Camera yaw (deg, 180 = launcher)", 180, 0.5, -180, 180);
    static final Value CAMERA_FORWARD = add("Camera forward of centre (in)", 0, 0.25, -12, 12);
    static final Value CAMERA_LEFT = add("Camera left of centre (in)", 0, 0.25, -12, 12);

    // ---- How hard the tags pull the pose back, per camera frame. 0 = ignore tags, 1 = trust fully. ----
    static final Value POSITION_GAIN = add("Tag position gain", 0.15, 0.01, 0, 1);
    static final Value HEADING_GAIN = add("Tag heading gain", 0.05, 0.01, 0, 1);

    // ---- Wheel encoders. Set these with "Drive Calibration", not by hand. ----
    // The defaults are only a guess for 75 mm mecanum wheels on a 20:1 gearbox.
    static final Value TICKS_PER_INCH_FORWARD = add("Ticks per inch forward", 57, 0.1, 1, 2000);
    static final Value TICKS_PER_INCH_STRAFE = add("Ticks per inch strafe", 63, 0.1, 1, 2000);
    static final Value TICKS_PER_TURN = add("Ticks per full turn", 5400, 5, 50, 200000);

    /** One tunable number. */
    static final class Value {
        final String name;
        final double defaultValue;
        final double step;
        private final double min;
        private final double max;
        private double value;
        private boolean saved = false;

        private Value(String name, double defaultValue, double step, double min, double max) {
            this.name = name;
            this.defaultValue = defaultValue;
            this.step = step;
            this.min = min;
            this.max = max;
            this.value = defaultValue;
        }

        double get() {
            return value;
        }

        /** True if this value was changed on the robot, instead of coming from the code. */
        boolean isSaved() {
            return saved;
        }

        void set(double newValue) {
            if (Double.isNaN(newValue) || Double.isInfinite(newValue)) return;
            value = Math.max(min, Math.min(max, newValue));
            saved = true;
        }

        void reset() {
            value = defaultValue;
            saved = false;
        }
    }

    private Tuning() {
    }

    private static Value add(String name, double defaultValue, double step, double min, double max) {
        Value value = new Value(name, defaultValue, step, min, max);
        ALL.add(value);
        return value;
    }

    static List<Value> all() {
        return Collections.unmodifiableList(ALL);
    }

    static int savedCount() {
        int count = 0;
        for (Value value : ALL) if (value.isSaved()) count++;
        return count;
    }

    /** Field-centric driving and aiming both need this: a guessed encoder scale gives a wrong heading. */
    static boolean driveCalibrated() {
        return TICKS_PER_INCH_FORWARD.isSaved() && TICKS_PER_INCH_STRAFE.isSaved() && TICKS_PER_TURN.isSaved();
    }

    // ---- Saving on the Control Hub ----

    static void load() {
        for (Value value : ALL) value.reset();
        File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
        if (file.exists()) fromText(ReadWriteFile.readFile(file));
    }

    static void save() {
        ReadWriteFile.writeFile(AppUtil.getInstance().getSettingsFile(FILE_NAME), toText());
    }

    static String toText() {
        StringBuilder text = new StringBuilder();
        for (Value value : ALL) {
            if (value.isSaved()) text.append(value.name).append('=').append(value.get()).append('\n');
        }
        return text.toString();
    }

    static void fromText(String text) {
        for (String line : text.split("\n")) {
            // The last '=' is the separator: some names contain one.
            int split = line.lastIndexOf('=');
            if (split < 0) continue;
            for (Value value : ALL) {
                if (!value.name.equals(line.substring(0, split))) continue;
                try {
                    value.set(Double.parseDouble(line.substring(split + 1).trim()));
                } catch (NumberFormatException ignored) {
                    // A damaged line keeps its default.
                }
            }
        }
    }
}
