package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Connects the wheel encoders and the Limelight to the Localizer, and drives field-centric. */
public final class Navigator {

    final Localizer localizer = new Localizer();
    final AutoAim aim = new AutoAim();
    final TagCamera camera;
    private final Robot robot;
    private boolean red = true;

    Navigator(Robot robot, HardwareMap hardwareMap) {
        this.robot = robot;
        Tuning.load();
        camera = new TagCamera(hardwareMap);
    }

    /** Sets the alliance and assumes the intake faces our own wall, as at the start of BIOBUZZ Auto. */
    void setAlliance(boolean red) {
        this.red = red;
        localizer.setHeading(driverHeading() + Math.PI);
    }

    boolean isRed() {
        return red;
    }

    /** The way our drivers look: red toward the blue wall, blue toward the red wall. */
    private double driverHeading() {
        return red ? Math.PI / 2 : -Math.PI / 2;
    }

    /** The robot is standing with its intake pointing straight away from the drivers. */
    void resetHeading() {
        localizer.setHeading(driverHeading());
    }

    /** Call once per loop, before driving. */
    void update() {
        localizer.updateWheels(System.nanoTime(),
                robot.leftFront.getCurrentPosition(),
                robot.rightFront.getCurrentPosition(),
                robot.leftBack.getCurrentPosition(),
                robot.rightBack.getCurrentPosition());
        if (camera.poll()) localizer.addFrame(camera.getCaptureTime(), camera.getTags());
    }

    /** Positive: away from our drivers, to our drivers' right, clockwise. Whatever way the robot points. */
    void driveFieldCentric(double away, double right, double turn) {
        double[] command = toRobot(away, right, driverHeading() - localizer.getHeading());
        // Mecanum wheels move the robot less per turn when strafing. Without this, diagonals bend.
        double strafeBoost = Tuning.TICKS_PER_INCH_STRAFE.get() / Tuning.TICKS_PER_INCH_FORWARD.get();
        robot.drive(command[0], command[1] * strafeBoost, turn);
    }

    /** {forward, strafe right} for the robot, when the drivers look "angle" to the left of the robot's front. */
    static double[] toRobot(double away, double right, double angle) {
        return new double[]{
                away * Math.cos(angle) + right * Math.sin(angle),
                -away * Math.sin(angle) + right * Math.cos(angle)};
    }

    /** True if aiming can work now. */
    boolean canAim() {
        return Tuning.driveCalibrated() && localizer.isPositionKnown();
    }

    void showTelemetry(Telemetry telemetry) {
        double age = localizer.secondsSinceFix(System.nanoTime());
        if (localizer.isPositionKnown()) {
            telemetry.addData("Pose", "x %.1f  y %.1f in   heading %.0f deg",
                    localizer.getX(), localizer.getY(), Math.toDegrees(localizer.getHeading()));
        } else {
            telemetry.addData("Pose", "position unknown until a tag is seen   heading %.0f deg",
                    Math.toDegrees(localizer.getHeading()));
        }
        String problem = camera.getProblem();
        telemetry.addData("Limelight", problem != null ? problem : localizer.getStatus());
        if (age < 0) {
            telemetry.addData("Last correction", "never");
        } else {
            telemetry.addData("Last correction", "%.1f s ago, encoders were %.1f in off",
                    age, localizer.getLastError());
        }
        telemetry.addData("Our HIVE", "%s CELL up%s",
                localizer.isAudienceUp(red) ? "AUDIENCE" : "FAR",
                localizer.isHiveSeen(red) ? "" : " (assumed, not seen yet)");
        if (!Tuning.driveCalibrated()) {
            telemetry.addLine("WARNING: run \"Drive Calibration\" first. Field-centric and aiming are off.");
        }
    }
}
