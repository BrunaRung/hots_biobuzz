package org.firstinspires.ftc.teamcode;

/**
 * Turns the robot so its launcher points at the opening of our HIVE's upward CELL.
 *
 * It aims from the robot's pose, which the tags keep correcting, so it does not stop working when the
 * tags are hidden for a moment. All the numbers are in Tuning. No hardware in here.
 */
public final class AutoAim {

    /** The launcher shoots out of the back: "forward" is the intake side. */
    static final double LAUNCHER_YAW = Math.PI;
    /** Below this turning speed (deg/s) the robot counts as steady. */
    private static final double STEADY_RATE = 10;

    private double errorDegrees = 0;
    private double distance = 0;
    private boolean aimed = false;

    /** Call every loop. Returns the turn power for Robot.drive() (positive = clockwise). */
    double update(Localizer localizer, boolean red) {
        double[] target = HiveField.opening(red, localizer.isAudienceUp(red));
        double dx = target[0] - localizer.getX();
        double dy = target[1] - localizer.getY();
        distance = Math.hypot(dx, dy);

        // Positive: the robot must turn left (counter-clockwise).
        errorDegrees = Math.toDegrees(Localizer.wrap(
                Math.atan2(dy, dx) + Math.toRadians(Tuning.AIM_OFFSET.get())
                        - LAUNCHER_YAW - localizer.getHeading()));
        double rate = Math.toDegrees(localizer.getTurnRate());

        boolean inside = Math.abs(errorDegrees) <= Tuning.AIM_TOLERANCE.get();
        aimed = localizer.isPositionKnown() && inside && Math.abs(rate) < STEADY_RATE;
        if (inside) return 0;

        double left = Tuning.AIM_KP.get() * errorDegrees - Tuning.AIM_KD.get() * rate;
        // Too little power does not move the robot at all, so add enough to overcome friction.
        left += Math.signum(errorDegrees) * Tuning.AIM_MIN_POWER.get();
        double max = Tuning.AIM_MAX_POWER.get();
        return -Math.max(-max, Math.min(max, left));
    }

    boolean isAimed() {
        return aimed;
    }

    double getErrorDegrees() {
        return errorDegrees;
    }

    /** Floor distance from the middle of the robot to the CELL opening, in inches. */
    double getDistance() {
        return distance;
    }

    /** Ticks/s to add to the flywheel target at this distance. */
    double flywheelAdjust() {
        return Tuning.FLYWHEEL_PER_INCH.get() * (distance - Tuning.FLYWHEEL_REF_DISTANCE.get());
    }
}
