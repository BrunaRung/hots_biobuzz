package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Measures how many encoder ticks the robot needs per inch and per turn. Field-centric driving gets its
 * heading from these numbers, so do this once on field tiles, and again after changing wheels or gears.
 *
 * Drive slowly with the sticks (robot-centric). For each of the three moves:
 *   A = start here (sets the counters to zero), make the move, then press its button to save.
 *
 *   X   drove straight FORWARD (intake side first) exactly 48 in = 2 tiles
 *   Y   strafed straight RIGHT exactly 48 in = 2 tiles
 *   B   turned exactly 5 full turns to the LEFT (counter-clockwise) on the spot
 */
@TeleOp(name = "Drive Calibration", group = "Test")
public class DriveCalibration extends LinearOpMode {

    static final double DISTANCE = 48;
    static final double TURNS = 5;
    static final double SPEED = 0.35;

    private DcMotorEx[] wheels;
    private final String[] names = {"left_front", "right_front", "left_back", "right_back"};
    private final int[] start = new int[4];
    private String message = "Press A, then make a move.";

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        Tuning.load();
        wheels = new DcMotorEx[]{robot.leftFront, robot.rightFront, robot.leftBack, robot.rightBack};
        zero();
        telemetry.addLine("Drive Calibration. Put the robot on field tiles and press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            robot.drive(-gamepad1.left_stick_y * SPEED, gamepad1.left_stick_x * SPEED, gamepad1.right_stick_x * SPEED);

            double[] t = new double[4];
            for (int i = 0; i < 4; i++) t[i] = wheels[i].getCurrentPosition() - start[i];
            // Same signs as Robot.drive(): forward, right and clockwise are positive.
            double forward = (t[0] + t[1] + t[2] + t[3]) / 4;
            double right = (t[0] - t[1] - t[2] + t[3]) / 4;
            double clockwise = (t[0] - t[1] + t[2] - t[3]) / 4;

            if (gamepad1.aWasPressed()) {
                zero();
                message = "Zeroed. Make the move, then press X, Y or B.";
            }
            if (gamepad1.xWasPressed()) save(Tuning.TICKS_PER_INCH_FORWARD, forward, right, clockwise, DISTANCE, t);
            if (gamepad1.yWasPressed()) save(Tuning.TICKS_PER_INCH_STRAFE, right, forward, clockwise, DISTANCE, t);
            if (gamepad1.bWasPressed()) save(Tuning.TICKS_PER_TURN, -clockwise, forward, right, TURNS, t);

            telemetry.addLine("A: zero here");
            show("X: forward 48 in", Tuning.TICKS_PER_INCH_FORWARD);
            show("Y: strafe RIGHT 48 in", Tuning.TICKS_PER_INCH_STRAFE);
            show("B: 5 turns LEFT", Tuning.TICKS_PER_TURN);
            telemetry.addLine(message);
            telemetry.addData("Moved", "forward %.0f   right %.0f   left turn %.0f ticks", forward, right, -clockwise);
            for (int i = 0; i < 4; i++) telemetry.addData(names[i], "%.0f", t[i]);
            telemetry.update();
        }
        robot.stopAll();
    }

    private void zero() {
        for (int i = 0; i < 4; i++) start[i] = wheels[i].getCurrentPosition();
    }

    private void show(String label, Tuning.Value value) {
        telemetry.addData(label, value.isSaved() ? "SAVED  %.1f" : "not done yet  (guess %.1f)", value.get());
    }

    /** Saves only a move that makes sense, so a loose cable can not end up in the numbers. */
    private void save(Tuning.Value value, double ticks, double other1, double other2, double amount, double[] t) {
        double average = 0;
        for (double wheel : t) average += Math.abs(wheel) / 4;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(t[i]) < 0.5 * average) {
                message = "NOT SAVED: " + names[i] + " encoder counted too little. Check its cable.";
                return;
            }
        }
        if (Math.abs(ticks) < 200) {
            message = "NOT SAVED: the robot did not make this move.";
        } else if (Math.max(Math.abs(other1), Math.abs(other2)) > 0.25 * Math.abs(ticks)) {
            message = "NOT SAVED: that was not a clean move, or one encoder counts backwards.";
        } else if (ticks < 0) {
            message = "NOT SAVED: wrong way round. Check the move and the motor directions in Robot.";
        } else {
            value.set(ticks / amount);
            Tuning.save();
            message = "Saved: " + value.name;
        }
    }
}
