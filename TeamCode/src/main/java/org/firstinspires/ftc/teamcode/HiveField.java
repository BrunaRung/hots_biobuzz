package org.firstinspires.ftc.teamcode;

/**
 * Where the BIOBUZZ AprilTags are. They are on the HIVES, and the HIVES tip, so a tag has two possible
 * places: one with its CELL up and one with its CELL down. Once we know which way a HIVE is tipped,
 * its tags are at a known place and can correct the robot's position.
 *
 * Field coordinates, in inches: origin at the centre of the field, +X toward the audience, +Y from the
 * red wall toward the blue wall, Z up from the tiles. Headings are counter-clockwise from +X, so facing
 * the blue wall is +90 degrees.
 *
 * Numbers: Competition Manual 9.6 and 9.9 (Figures 9-10, 9-15, 9-17). The tilt and the distance between
 * the HIVES are read from its figures, so check them on a real field.
 */
public final class HiveField {

    static final double PIVOT_HEIGHT = 43.95;
    /** Each HIVE's pivot is this far from the centre of the field, toward its own alliance's wall. */
    static final double PIVOT_FROM_CENTRE = 12.75;
    static final double TILT = Math.toRadians(30);

    // Seen along the HIVE's arm: distance out from the pivot, and distance above the arm.
    private static final double TAGS_ALONG = 14.27;
    private static final double TAGS_ABOVE = -1.5;
    private static final double OPENING_ALONG = 21.46;
    private static final double OPENING_ABOVE = 5.64;

    /** Tag centres across the CELL, lowest ID first (Figure 9-15). */
    private static final double[] ACROSS = {-6.5, -2.75, 2.75, 6.5};

    private HiveField() {
    }

    static boolean isHiveTag(int id) {
        return id >= 30 && id <= 45;
    }

    static boolean isRed(int id) {
        return id <= 37;
    }

    /** Tags 34-41 are on the two CELLS on the audience side. */
    static boolean isAudienceSide(int id) {
        return id >= 34 && id <= 41;
    }

    /** {x, y, z} of a tag, given which CELL of its HIVE is up. */
    static double[] tag(int id, boolean audienceUp) {
        boolean up = isAudienceSide(id) == audienceUp;
        double[] point = onArm(up ? TAGS_ALONG : -TAGS_ALONG, TAGS_ABOVE, audienceUp);
        double across = ACROSS[(id - 30) % 4];
        // IDs run from red to blue on the audience side and from blue to red on the far side (Figure 9-17).
        double y = pivotY(isRed(id)) + (isAudienceSide(id) ? across : -across);
        return new double[]{point[0], y, point[1]};
    }

    /** {x, y, z} of the middle of the opening of the CELL that is up. This is what we shoot at. */
    static double[] opening(boolean red, boolean audienceUp) {
        double[] point = onArm(OPENING_ALONG, OPENING_ABOVE, audienceUp);
        return new double[]{point[0], pivotY(red), point[1]};
    }

    /** Which CELL is up at the start of a match: red's audience side, blue's far side. */
    static boolean audienceUpAtStart(boolean red) {
        return red;
    }

    private static double pivotY(boolean red) {
        return red ? -PIVOT_FROM_CENTRE : PIVOT_FROM_CENTRE;
    }

    /** {x, z} of a point on the arm. "along" is positive toward the CELL that is up. */
    private static double[] onArm(double along, double above, boolean audienceUp) {
        double out = along * Math.cos(TILT) - above * Math.sin(TILT);
        double z = PIVOT_HEIGHT + along * Math.sin(TILT) + above * Math.cos(TILT);
        return new double[]{audienceUp ? out : -out, z};
    }
}
