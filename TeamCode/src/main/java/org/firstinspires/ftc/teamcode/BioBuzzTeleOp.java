package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

/**
 * Driver control, two gamepads (Xbox name / PlayStation name):
 *
 *   Left stick            drive and strafe, FIELD-CENTRIC: up is always away from the drivers
 *   Right stick X         turn
 *   Left bumper  (hold)   auto-aim the launcher at our HIVE, keep driving with the left stick (controller 1)
 *   Back / Share          reset heading: first point the INTAKE straight away from you (controller 1)
 *   Left stick button     switch between field-centric and robot-centric (controller 1)
 *   Dpad up               our HIVE tipped but the camera missed it: aim at the other CELL (controller 1)
 *   X / B during INIT     blue / red alliance (controller 1)
 *
 *   Left bumper  (hold)   intake in (controller 2)
 *   Left trigger (hold)   intake out (always wins, use it to drop a 5th piece) (controller 2)
 *   Right bumper (hold)   slow down (controller 2)
 *   Right trigger (hold)  launch: flywheel and feeder spin together (controller 2)
 *   Y / Triangle (hold)   feeder forward, on its own (controller 2)
 *   X / Square   (hold)   reverse flywheel and feeder together to clear a jam (controller 2)
 *   Dpad up / down        feeder forward / reverse (controller 2, overrides the above)
 *   Dpad right / left     flywheel target +20 / -20 ticks/s
 *   A / Cross             pollen pusher down
 *   B / Circle            pollen pusher up
 *   Y / Triangle (hold)   spin test servo ("testServo", continuous rotation), gamepad 1
 */
@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public class BioBuzzTeleOp extends LinearOpMode {

    static final double VELOCITY_STEP = 20;
    static final double SLOWEST_SPEED = 0.3;
    /** A trigger must be pressed past half way, so a resting finger or a worn trigger does nothing. */
    static final double TRIGGER_THRESHOLD = 0.5;
    /** Set to false if the intake should only ever run on right bumper / right trigger. */
    static final boolean INTAKE_HELPS_LAUNCH = false;

    /** Turning by hand past this much takes over from auto-aim. */
    static final double MANUAL_TURN = 0.15;

    /** Remembered between runs, so practice does not need it set every time. CHECK IT BEFORE A MATCH. */
    private static boolean redAlliance = true;

    protected Robot robot;
    protected Navigator navigator;
    private boolean fieldCentric;
    private boolean aiming = false;
    private boolean wasAimed = false;
    /** Test servo. Stays null if "testServo" is missing from the robot configuration, so nothing crashes. */
    private CRServo testServo;
    /** True from the first shot until right trigger is released, so the intake does not start and stop. */
    private boolean launchStarted = false;
    private String intakeReason = "off";

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);
        testServo = hardwareMap.tryGet(CRServo.class, "testServo");

        navigator = new Navigator(robot, hardwareMap);
        navigator.setAlliance(redAlliance);
        // With guessed encoder numbers the heading would be wrong, so field-centric waits for calibration.
        fieldCentric = Tuning.driveCalibrated();

        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) chooseAlliance(false);
            if (gamepad1.bWasPressed()) chooseAlliance(true);
            navigator.camera.checkPipeline();
            navigator.update();
            telemetry.addData("ALLIANCE", "%s   (X = blue, B = red)", redAlliance ? "RED" : "BLUE");
            telemetry.addLine("Intake must face OUR OWN wall. If not, use Back / Share after START.");
            telemetry.addData("Tuning", "%d values saved on this robot", Tuning.savedCount());
            navigator.showTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) {
            navigator.camera.stop();
            return;
        }

        robot.pusherUp();

        while (opModeIsActive()) {
            navigator.update();
            dpadControls();
            driveControls();
            boolean feedingShot = launcherControls();
            intakeControls(feedingShot);
            pusherControls();
            testServoControls();
            showTelemetry(feedingShot);
        }

        robot.stopAll();
        navigator.camera.stop();
        if (testServo != null) testServo.setPower(0);
    }

    private void chooseAlliance(boolean red) {
        redAlliance = red;
        navigator.setAlliance(red);
    }

    /** Gamepad 1 dpad. "Aim Tuning" uses these buttons for its menu instead. */
    protected void dpadControls() {
        if (gamepad1.dpadRightWasPressed()) robot.adjustTargetVelocity(VELOCITY_STEP);
        if (gamepad1.dpadLeftWasPressed()) robot.adjustTargetVelocity(-VELOCITY_STEP);
        if (gamepad1.dpadUpWasPressed()) navigator.localizer.flipHive(navigator.isRed());
    }

    private void driveControls() {
        if (gamepad1.backWasPressed()) navigator.resetHeading();
        if (gamepad1.leftStickButtonWasPressed()) fieldCentric = !fieldCentric;

        double speed = gamepad2.right_bumper ? SLOWEST_SPEED : 1.0;
        // Stick Y is negative when pushed up.
        double away = -gamepad1.left_stick_y * speed;
        double right = gamepad1.left_stick_x * speed;
        double turn = gamepad1.right_stick_x * speed;

        // The driver can always take the turning back with the right stick.
        aiming = gamepad1.left_bumper && navigator.canAim() && Math.abs(gamepad1.right_stick_x) < MANUAL_TURN;
        double aimTurn = navigator.aim.update(navigator.localizer, navigator.isRed());
        if (aiming) turn = aimTurn;
        robot.setRangeAdjust(aiming ? navigator.aim.flywheelAdjust() : 0);

        boolean aimed = aiming && navigator.aim.isAimed();
        if (aimed && !wasAimed) gamepad1.rumbleBlips(1);
        wasAimed = aimed;

        if (fieldCentric) {
            navigator.driveFieldCentric(away, right, turn);
        } else {
            robot.drive(away, right, turn);
        }
    }

    /** Returns true while a launch is feeding pollen. */
    private boolean launcherControls() {
        boolean feedingShot = false;
        // The feeder follows the flywheel: same time, same direction.
        double feederPower = 0;

        if (gamepad2.x) {
            robot.resetFeeding();
            robot.reverseFlywheel();
            feederPower = -1;   // flywheel reversed, feeder reversed
        } else if (gamepad2.right_trigger > TRIGGER_THRESHOLD) {
            feedingShot = robot.spinUpAndCheckReady();
            feederPower = 1;    // starts with the flywheel, no waiting for full speed
        } else {
            robot.stopFlywheel();
        }

        // Y and the dpad run the feeder by themselves and override the flywheel-linked feed.
        if (gamepad2.y || gamepad2.dpad_up) {
            robot.setFeeder(1);
        } else if (gamepad2.dpad_down) {
            robot.setFeeder(-1);
        } else {
            robot.setFeeder(feederPower);
        }
        return feedingShot;
    }

    private void intakeControls(boolean feedingShot) {
        // Remember that a launch has begun, and forget it as soon as right trigger is let go.
        if (gamepad2.right_trigger <= TRIGGER_THRESHOLD || gamepad1.x) {
            launchStarted = false;
        } else if (feedingShot) {
            launchStarted = true;
        }

        if (gamepad2.left_trigger > TRIGGER_THRESHOLD) {
            robot.setIntake(-1);
            intakeReason = "OUT (left trigger)";
        } else if (gamepad2.left_bumper) {
            robot.setIntake(1);
            intakeReason = "IN (left bumper)";
        } else if (INTAKE_HELPS_LAUNCH && launchStarted) {
            // Carries pollen up to the feeder. Stays on for the whole launch instead of flickering.
            robot.setIntake(1);
            intakeReason = "IN (launching)";
        } else {
            robot.setIntake(0);
            intakeReason = "off";
        }
    }

    private void pusherControls() {
        if (gamepad1.aWasPressed()) {
            robot.pusherDown();
        } else if (gamepad1.bWasPressed()) {
            robot.pusherUp();
        }
    }

    /** Spins the test servo while Y (gamepad 1) is held. */
    private void testServoControls() {
        if (testServo != null) {
            testServo.setPower(gamepad1.y ? 1.0 : 0);
        }
    }

    protected void showTelemetry(boolean feedingShot) {
        telemetry.addData("Driving", "%s, %s", redAlliance ? "RED" : "BLUE",
                fieldCentric ? "field-centric" : "ROBOT-CENTRIC (left stick button)");
        showAim();
        navigator.showTelemetry(telemetry);
        telemetry.addData("Test servo", testServo == null ? "NOT IN CONFIG" : (gamepad1.y ? "spinning" : "off"));
        telemetry.addData("Flywheel", "%.0f / %.0f ticks/s",
                robot.getFlywheelVelocity(), robot.getTargetVelocity());
        telemetry.addData("Feeding", feedingShot ? "YES" : "no");
        // If the intake moves while this says "off", the cause is wiring or configuration, not the code.
        telemetry.addData("Intake", "%s   power %.2f   trigger %.2f",
                intakeReason, robot.intake.getPower(), gamepad2.left_trigger);
        // "off" here means the hub output is switched off: if a motor still turns, it is not the code.
        telemetry.addData("Expansion Hub", robot.expansionHubStatus());
        if (robot.flywheelEncoderLooksWrong()) {
            telemetry.addLine("WARNING: flywheel encoder reads backwards or is on the wrong port");
        }
        telemetry.update();
    }

    private void showAim() {
        if (!navigator.canAim()) {
            telemetry.addData("Aim", "NOT READY: %s",
                    Tuning.driveCalibrated() ? "show the Limelight a HIVE tag" : "run Drive Calibration");
        } else {
            telemetry.addData("Aim", "%s   %.1f deg to go   %.0f in away",
                    navigator.aim.isAimed() ? "ON TARGET" : aiming ? "turning" : "off (hold left bumper)",
                    navigator.aim.getErrorDegrees(), navigator.aim.getDistance());
        }
    }
}
