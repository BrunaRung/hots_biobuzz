package org.firstinspires.ftc.teamcode;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/**
 * Works out where the robot is and which way it points.
 *
 *   Every loop:         the four drive encoders say how far the robot moved and turned. Smooth, but
 *                       every wheel slip leaves an error behind that never goes away by itself.
 *   Every camera frame: the HIVE tags say where the robot really was when the picture was taken, and
 *                       the pose is pulled part of the way there (see the gains in Tuning).
 *
 * No hardware in here, so it can be tested on a computer. Coordinates are explained in HiveField.
 * Inches and radians. Robot frame: x forward (intake side), y left.
 */
public final class Localizer {

    /** One tag seen by the Limelight, in inches from the lens: x right, y down, z away from the lens. */
    static final class Tag {
        final int id;
        final double x;
        final double y;
        final double z;

        Tag(int id, double x, double y, double z) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.z = z;
        }
    }

    /** A tag used for a correction: where it is from the robot, and where it is on the field. */
    private static final class Match {
        final double robotX;
        final double robotY;
        final double fieldX;
        final double fieldY;

        Match(double robotX, double robotY, double fieldX, double fieldY) {
            this.robotX = robotX;
            this.robotY = robotY;
            this.fieldX = fieldX;
            this.fieldY = fieldY;
        }
    }

    private static final class Pose {
        long time;
        double x;
        double y;
        double heading;

        Pose(long time, double x, double y, double heading) {
            this.time = time;
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    // ---- When a camera frame is not believed ----
    /** A tag's measured height must be this close to a CELL-up or CELL-down height. */
    private static final double HEIGHT_TOLERANCE = 5;
    private static final int FRAMES_TO_CHANGE_HIVE = 3;
    private static final double MAX_TAG_DISTANCE = 120;
    /** Below this angle the distance to a tag is too uncertain. */
    private static final double MIN_ELEVATION = Math.toRadians(12);
    private static final double MAX_RANGE_MISMATCH = 0.2;
    private static final double MAX_TAG_MISFIT = 3;
    private static final double MAX_TURN_RATE = Math.toRadians(150);
    /** The tags must be spread out at least this much to say anything about the heading. */
    private static final double MIN_SPREAD_FOR_HEADING = 5;
    private static final double MAX_JUMP = 18;
    private static final double MAX_HEADING_JUMP = Math.toRadians(20);
    /** After this many frames in a row that agree, while standing still, the tags are right and we are wrong. */
    private static final int FRAMES_TO_FORCE = 15;

    private static final long HISTORY_NANOS = 500_000_000L;

    private final ArrayDeque<Pose> history = new ArrayDeque<>();
    private double x = 0;
    private double y = 0;
    private double heading = 0;
    private boolean positionKnown = false;

    private boolean haveTicks = false;
    private double lastLf;
    private double lastRf;
    private double lastLb;
    private double lastRb;
    private long lastTime;
    private double turnRate = 0;
    private double speed = 0;

    private final boolean[] audienceUp = new boolean[2];   // 0 = red HIVE, 1 = blue HIVE
    private final boolean[] hiveSeen = new boolean[2];
    private final int[] hiveChangeFrames = new int[2];

    private int rejectedInARow = 0;
    private double[] lastRejected = null;
    private long lastFixTime = 0;
    private boolean everFixed = false;
    private String status = "no tags yet";
    private double lastTagHeight = Double.NaN;
    private double lastError = 0;

    Localizer() {
        audienceUp[0] = HiveField.audienceUpAtStart(true);
        audienceUp[1] = HiveField.audienceUpAtStart(false);
    }

    /** Tells the robot which way it points. Its position is unknown until it sees a tag. */
    void setHeading(double newHeading) {
        heading = wrap(newHeading);
        positionKnown = false;
        history.clear();
        rejectedInARow = 0;
        lastRejected = null;
    }

    // ---- Wheel encoders ----

    /** Call once per loop with the four drive encoder positions, in ticks. */
    void updateWheels(long time, double lf, double rf, double lb, double rb) {
        if (haveTicks) {
            double dLf = lf - lastLf;
            double dRf = rf - lastRf;
            double dLb = lb - lastLb;
            double dRb = rb - lastRb;

            // Exactly the reverse of Robot.drive().
            double forward = (dLf + dRf + dLb + dRb) / 4 / Tuning.TICKS_PER_INCH_FORWARD.get();
            double left = -(dLf - dRf - dLb + dRb) / 4 / Tuning.TICKS_PER_INCH_STRAFE.get();
            double turn = -(dLf - dRf + dLb - dRb) / 4 / Tuning.TICKS_PER_TURN.get() * 2 * Math.PI;

            // The robot drove a small arc, not a straight line: use its heading half way.
            double middle = heading + turn / 2;
            x += forward * Math.cos(middle) - left * Math.sin(middle);
            y += forward * Math.sin(middle) + left * Math.cos(middle);
            heading = wrap(heading + turn);

            double seconds = (time - lastTime) / 1e9;
            if (seconds > 1e-4) {
                turnRate += 0.4 * (turn / seconds - turnRate);
                speed += 0.4 * (Math.hypot(forward, left) / seconds - speed);
            }
        }
        lastLf = lf;
        lastRf = rf;
        lastLb = lb;
        lastRb = rb;
        lastTime = time;
        haveTicks = true;

        history.addLast(new Pose(time, x, y, heading));
        while (time - history.peekFirst().time > HISTORY_NANOS) history.removeFirst();
    }

    // ---- AprilTags ----

    /** Call once per new camera frame. Returns true if it corrected the pose. */
    boolean addFrame(long captureTime, List<Tag> tags) {
        if (tags.isEmpty()) {
            status = "no tags in view";
            return false;
        }
        List<Match> matches = matchTags(tags);
        if (matches.isEmpty()) return false;   // matchTags set the status
        if (Math.abs(turnRate) > MAX_TURN_RATE) {
            status = "turning too fast";
            return false;
        }
        Pose then = poseAt(captureTime);
        if (then == null) {
            status = "frame too old";
            return false;
        }

        // Centre of the tags, seen from the robot and on the field.
        double robotX = 0;
        double robotY = 0;
        double fieldX = 0;
        double fieldY = 0;
        for (Match m : matches) {
            robotX += m.robotX / matches.size();
            robotY += m.robotY / matches.size();
            fieldX += m.fieldX / matches.size();
            fieldY += m.fieldY / matches.size();
        }

        // The heading that lines the seen tags up with the real ones.
        double dot = 0;
        double cross = 0;
        double spread = 0;
        for (Match m : matches) {
            double rx = m.robotX - robotX;
            double ry = m.robotY - robotY;
            double fx = m.fieldX - fieldX;
            double fy = m.fieldY - fieldY;
            dot += rx * fx + ry * fy;
            cross += rx * fy - ry * fx;
            spread += fx * fx + fy * fy;
        }
        boolean headingSeen = Math.sqrt(spread) >= MIN_SPREAD_FOR_HEADING;
        double tagHeading = headingSeen ? Math.atan2(cross, dot) : then.heading;

        // Do the tags fit together? A misread tag shows up here.
        double misfit = 0;
        for (Match m : matches) {
            double[] p = robotPosition(m.robotX, m.robotY, m.fieldX, m.fieldY, tagHeading);
            double[] centre = robotPosition(robotX, robotY, fieldX, fieldY, tagHeading);
            misfit = Math.max(misfit, Math.hypot(p[0] - centre[0], p[1] - centre[1]));
        }
        if (misfit > MAX_TAG_MISFIT) {
            status = "tags do not fit together (check camera pitch / height)";
            return false;
        }

        double headingError = wrap(tagHeading - then.heading);
        double[] full = robotPosition(robotX, robotY, fieldX, fieldY, tagHeading);
        boolean headingJump = Math.abs(headingError) > MAX_HEADING_JUMP;
        boolean force = false;
        double[] tagPosition = robotPosition(robotX, robotY, fieldX, fieldY,
                then.heading + Tuning.HEADING_GAIN.get() * headingError);
        double positionError = Math.hypot(tagPosition[0] - then.x, tagPosition[1] - then.y);

        if (headingJump || (positionKnown && positionError > MAX_JUMP)) {
            force = agreesWithLastRejected(full[0], full[1], tagHeading);
            if (!force) {
                status = headingJump ? "heading jump ignored" : "position jump ignored";
                return false;
            }
        }
        rejectedInARow = 0;
        lastRejected = null;

        double newHeading;
        double newX;
        double newY;
        if (force) {
            newHeading = tagHeading;
            newX = full[0];
            newY = full[1];
        } else {
            double gain = positionKnown ? Tuning.POSITION_GAIN.get() : 1;
            newHeading = then.heading + Tuning.HEADING_GAIN.get() * headingError;
            newX = then.x + gain * (tagPosition[0] - then.x);
            newY = then.y + gain * (tagPosition[1] - then.y);
        }
        lastError = positionKnown ? positionError : 0;
        correct(then, newX, newY, newHeading);
        positionKnown = true;
        everFixed = true;
        lastFixTime = captureTime;
        status = "using " + matches.size() + (matches.size() == 1 ? " tag" : " tags");
        return true;
    }

    /** Keeps the tags that can be trusted and works out where each is from the robot. */
    private List<Match> matchTags(List<Tag> tags) {
        double cameraHeight = Tuning.CAMERA_HEIGHT.get();
        double pitch = Math.toRadians(Tuning.CAMERA_PITCH.get());
        double yaw = Math.toRadians(Tuning.CAMERA_YAW.get());
        status = "tags not usable";

        // 1. Which CELL is up? The ID says which CELL a tag is on, its height says if that CELL is up.
        List<Tag> good = new ArrayList<>();
        int[] votesAudience = new int[2];
        int[] votesFar = new int[2];
        for (Tag tag : tags) {
            if (!HiveField.isHiveTag(tag.id) || tag.z <= 0) continue;
            double height = cameraHeight + upFromCamera(tag, pitch);
            lastTagHeight = height;
            boolean audienceTag = HiveField.isAudienceSide(tag.id);
            double ifUp = Math.abs(height - HiveField.tag(tag.id, audienceTag)[2]);
            double ifDown = Math.abs(height - HiveField.tag(tag.id, !audienceTag)[2]);
            if (Math.min(ifUp, ifDown) > HEIGHT_TOLERANCE) {
                status = "tag height wrong (HIVE moving? camera height / pitch?)";
                continue;
            }
            boolean audience = (ifUp < ifDown) == audienceTag;
            int hive = HiveField.isRed(tag.id) ? 0 : 1;
            if (audience) votesAudience[hive]++;
            else votesFar[hive]++;
            good.add(tag);
        }
        boolean[] usable = new boolean[2];
        for (int hive = 0; hive < 2; hive++) {
            usable[hive] = updateHive(hive, votesAudience[hive], votesFar[hive]);
        }

        // 2. Direction to the tag from the camera + its known height = its distance. This is far
        //    steadier than the distance the camera guesses from how big the tag looks.
        List<Match> matches = new ArrayList<>();
        for (Tag tag : good) {
            int hive = HiveField.isRed(tag.id) ? 0 : 1;
            if (!usable[hive]) continue;
            double[] field = HiveField.tag(tag.id, audienceUp[hive]);

            double forward = tag.z * Math.cos(pitch) + tag.y * Math.sin(pitch);
            double left = -tag.x;
            double up = upFromCamera(tag, pitch);
            double flat = Math.hypot(forward, left);
            if (Math.atan2(up, flat) < MIN_ELEVATION) {
                status = "tag too far / too low";
                continue;
            }
            double scale = (field[2] - cameraHeight) / up;
            if (Math.abs(scale - 1) > MAX_RANGE_MISMATCH || flat * scale > MAX_TAG_DISTANCE) {
                status = "tag distance not believable";
                continue;
            }
            forward *= scale;
            left *= scale;
            matches.add(new Match(
                    Tuning.CAMERA_FORWARD.get() + forward * Math.cos(yaw) - left * Math.sin(yaw),
                    Tuning.CAMERA_LEFT.get() + forward * Math.sin(yaw) + left * Math.cos(yaw),
                    field[0], field[1]));
        }
        return matches;
    }

    private static double upFromCamera(Tag tag, double pitch) {
        return tag.z * Math.sin(pitch) - tag.y * Math.cos(pitch);
    }

    /** Changes which CELL is up only after a few frames agree. Returns true if this HIVE's tags can be used. */
    private boolean updateHive(int hive, int audience, int far) {
        if (audience == 0 && far == 0) return false;
        if (audience > 0 && far > 0) {
            status = "tags disagree about the HIVE";
            return false;
        }
        if ((audience > 0) == audienceUp[hive]) {
            hiveChangeFrames[hive] = 0;
            hiveSeen[hive] = true;
            return true;
        }
        if (++hiveChangeFrames[hive] < FRAMES_TO_CHANGE_HIVE) {
            status = "HIVE tipped? checking";
            return false;
        }
        audienceUp[hive] = audience > 0;
        hiveChangeFrames[hive] = 0;
        hiveSeen[hive] = true;
        return true;
    }

    /** Where the robot is if it sees a point at (robotX, robotY) that is really at (fieldX, fieldY). */
    private static double[] robotPosition(double robotX, double robotY, double fieldX, double fieldY, double h) {
        return new double[]{
                fieldX - (robotX * Math.cos(h) - robotY * Math.sin(h)),
                fieldY - (robotX * Math.sin(h) + robotY * Math.cos(h))};
    }

    private boolean agreesWithLastRejected(double fx, double fy, double fh) {
        boolean still = speed < 3 && Math.abs(turnRate) < Math.toRadians(10);
        boolean agrees = still && lastRejected != null
                && Math.hypot(fx - lastRejected[0], fy - lastRejected[1]) < 6
                && Math.abs(wrap(fh - lastRejected[2])) < Math.toRadians(10);
        rejectedInARow = agrees ? rejectedInARow + 1 : 0;
        lastRejected = new double[]{fx, fy, fh};
        return rejectedInARow >= FRAMES_TO_FORCE;
    }

    /** The pose when a picture was taken, from the history. */
    private Pose poseAt(long time) {
        Pose before = null;
        for (Pose pose : history) {
            if (pose.time > time) {
                if (before == null) return null;
                double part = (double) (time - before.time) / (pose.time - before.time);
                return new Pose(time,
                        before.x + part * (pose.x - before.x),
                        before.y + part * (pose.y - before.y),
                        before.heading + part * wrap(pose.heading - before.heading));
            }
            before = pose;
        }
        return before == null ? null : new Pose(time, before.x, before.y, before.heading);
    }

    /** Moves the pose at the time of the picture, and everything that happened since, by the same amount. */
    private void correct(Pose then, double newX, double newY, double newHeading) {
        double turn = wrap(newHeading - then.heading);
        double cos = Math.cos(turn);
        double sin = Math.sin(turn);
        for (Pose pose : history) {
            double dx = pose.x - then.x;
            double dy = pose.y - then.y;
            pose.x = newX + dx * cos - dy * sin;
            pose.y = newY + dx * sin + dy * cos;
            pose.heading = wrap(pose.heading + turn);
        }
        Pose now = history.peekLast();
        x = now.x;
        y = now.y;
        heading = now.heading;
    }

    // ---- Reading the result ----

    double getX() {
        return x;
    }

    double getY() {
        return y;
    }

    /** Radians, counter-clockwise from +X. */
    double getHeading() {
        return heading;
    }

    /** Radians per second, counter-clockwise. */
    double getTurnRate() {
        return turnRate;
    }

    /** False until the first tag is seen (and after setHeading). */
    boolean isPositionKnown() {
        return positionKnown;
    }

    /** Seconds since a tag last corrected the pose, or -1 if that never happened. */
    double secondsSinceFix(long now) {
        return everFixed ? (now - lastFixTime) / 1e9 : -1;
    }

    boolean isAudienceUp(boolean red) {
        return audienceUp[red ? 0 : 1];
    }

    /** False while we are only assuming the CELL that is up at the start of a match. */
    boolean isHiveSeen(boolean red) {
        return hiveSeen[red ? 0 : 1];
    }

    /** For the driver: our HIVE tipped and the camera can not see it. The tags can still overrule this. */
    void flipHive(boolean red) {
        int hive = red ? 0 : 1;
        audienceUp[hive] = !audienceUp[hive];
        hiveChangeFrames[hive] = 0;
        hiveSeen[hive] = true;
    }

    /** What happened to the last camera frame, in words. */
    String getStatus() {
        return status;
    }

    /** Measured height of the last tag: about 49.8 in for a CELL that is up, 35.5 in for one that is down. */
    double getLastTagHeight() {
        return lastTagHeight;
    }

    /** How far the encoders had drifted from the tags at the last correction, in inches. */
    double getLastError() {
        return lastError;
    }

    static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}
