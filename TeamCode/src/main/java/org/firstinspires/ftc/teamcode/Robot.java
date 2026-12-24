package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * All of the robot's hardware, shared by the TeleOp, the autonomous and the test OpMode.
 *
 * Driver Station configuration (names must match exactly):
 *
 *   Control Hub    motor 0   right_back_drive     REV UltraPlanetary HD Hex
 *   Control Hub    motor 1   left_back_drive      REV UltraPlanetary HD Hex
 *   Control Hub    motor 2   right_front_drive    REV UltraPlanetary HD Hex
 *   Control Hub    motor 3   left_front_drive     REV UltraPlanetary HD Hex
 *   Control Hub    servo 0   feeder        Continuous Rotation Servo
 *   Control Hub    servo 1   pollenPusher  Servo
 *   Expansion Hub  motor 0   flywheel      REV UltraPlanetary HD Hex
 *   Expansion Hub  motor 1   intake        REV Core Hex
 *
 * "Forward" always means the intake side of the robot.
 */
public class Robot {

    // ---- Directions. Run "Motor Test" and flip any that turn the wrong way. ----
    static final DcMotorSimple.Direction LEFT_DRIVE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction RIGHT_DRIVE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction FLYWHEEL_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE;   // flipped after testing on the robot
    static final DcMotorSimple.Direction FEEDER_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ---- Tuning. Starting values are the ones REV publishes for this starter bot. ----
    /** Flywheel speed for a shot, in encoder ticks per second at the motor. */
    static final double DEFAULT_TARGET_VELOCITY = 1160;
    static final double MIN_TARGET_VELOCITY = 400;
    static final double MAX_TARGET_VELOCITY = 2400;
    /** Feeding starts once the flywheel is this close to target... */
    static final double FEED_START_TOLERANCE = 20;
    /** ...and pauses when it is further away than this, so it does not stutter. */
    static final double FEED_STOP_TOLERANCE = 50;
    static final double FLYWHEEL_REVERSE_POWER = -0.55;

    static final double PUSHER_UP = 0.75;
    static final double PUSHER_DOWN = 1.0;

    final DcMotorEx rightBack;
    final DcMotorEx leftBack;
    final DcMotorEx rightFront;
    final DcMotorEx leftFront;
    final DcMotorEx flywheel;
    final DcMotorEx intake;
    final CRServo feeder;
    final Servo pollenPusher;

    private double targetVelocity = DEFAULT_TARGET_VELOCITY;
    /** Added to the target while aiming, for the distance to the HIVE. 0 when not aiming. */
    private double rangeAdjust = 0;
    private boolean feeding = false;
    private boolean flywheelSpeedControl = true;

    /** Finds and configures the hardware. Nothing moves: robots must stay still after INIT. */
    public Robot(HardwareMap hardwareMap) {
        rightBack = hardwareMap.get(DcMotorEx.class, "right_back_drive");
        leftBack = hardwareMap.get(DcMotorEx.class, "left_back_drive");
        rightFront = hardwareMap.get(DcMotorEx.class, "right_front_drive");
        leftFront = hardwareMap.get(DcMotorEx.class, "left_front_drive");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        feeder = hardwareMap.get(CRServo.class, "feeder");
        pollenPusher = hardwareMap.get(Servo.class, "pollenPusher");

        leftFront.setDirection(LEFT_DRIVE_DIRECTION);
        leftBack.setDirection(LEFT_DRIVE_DIRECTION);
        rightFront.setDirection(RIGHT_DRIVE_DIRECTION);
        rightBack.setDirection(RIGHT_DRIVE_DIRECTION);
        flywheel.setDirection(FLYWHEEL_DIRECTION);
        intake.setDirection(INTAKE_DIRECTION);
        feeder.setDirection(FEEDER_DIRECTION);

        for (DcMotorEx motor : new DcMotorEx[]{leftFront, leftBack, rightFront, rightBack, intake}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // The flywheel is velocity controlled, so its encoder cable must be plugged in.
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // One bulk read per loop instead of one read per sensor.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Both Expansion Hub motors start fully switched off.
        stopFlywheel();
        setIntake(0);
    }

    // ---- Switching motors fully off ----
    // A motor that is only set to power 0 is still driven by the hub (and the flywheel's speed
    // control keeps working). When a motor should be stopped, its hub output is switched off
    // completely, so nothing the hub does can make it creep.

    private static void off(DcMotorEx motor) {
        motor.setPower(0);
        if (motor.isMotorEnabled()) {
            motor.setMotorDisable();
        }
    }

    private static void on(DcMotorEx motor) {
        if (!motor.isMotorEnabled()) {
            motor.setMotorEnable();
        }
    }

    private void setFlywheelSpeedControl(boolean useEncoder) {
        if (flywheelSpeedControl != useEncoder) {
            flywheel.setMode(useEncoder ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flywheelSpeedControl = useEncoder;
        }
    }

    // ---- Drivetrain ----

    /** Robot-relative mecanum drive. Positive: forward (intake side), strafe right, turn clockwise. */
    public void drive(double forward, double strafe, double turn) {
        double lf = forward + strafe + turn;
        double rf = forward - strafe - turn;
        double lb = forward - strafe + turn;
        double rb = forward + strafe - turn;

        // Scale everything down together if any wheel is over full power.
        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(lf), Math.abs(rf)),
                Math.max(Math.abs(lb), Math.abs(rb))));

        leftFront.setPower(lf / max);
        rightFront.setPower(rf / max);
        leftBack.setPower(lb / max);
        rightBack.setPower(rb / max);
    }

    // ---- Launcher ----

    public void spinUp() {
        on(flywheel);
        setFlywheelSpeedControl(true);
        flywheel.setVelocity(getTargetVelocity());
    }

    public void reverseFlywheel() {
        feeding = false;
        on(flywheel);
        setFlywheelSpeedControl(false);
        flywheel.setPower(FLYWHEEL_REVERSE_POWER);
    }

    /** Call every loop while launching. Returns true while pollen should be fed. */
    public boolean spinUpAndCheckReady() {
        spinUp();
        double error = Math.abs(getFlywheelVelocity() - getTargetVelocity());
        feeding = error <= (feeding ? FEED_STOP_TOLERANCE : FEED_START_TOLERANCE);
        return feeding;
    }

    /** Switches the flywheel fully off. It coasts to a stop (FLOAT), which can take a few seconds. */
    public void stopFlywheel() {
        feeding = false;
        setFlywheelSpeedControl(false);
        off(flywheel);
    }

    /** True if the flywheel is being told to spin but its encoder says it turns backwards. */
    public boolean flywheelEncoderLooksWrong() {
        return flywheel.isMotorEnabled() && flywheelSpeedControl && getFlywheelVelocity() < -100;
    }

    /** Forgets that we were feeding, so the next launch waits for full speed again. */
    public void resetFeeding() {
        feeding = false;
    }

    public double getFlywheelVelocity() {
        return flywheel.getVelocity();
    }

    public double getTargetVelocity() {
        return Math.max(MIN_TARGET_VELOCITY, Math.min(MAX_TARGET_VELOCITY, targetVelocity + rangeAdjust));
    }

    public void setRangeAdjust(double ticksPerSecond) {
        rangeAdjust = ticksPerSecond;
    }

    public void adjustTargetVelocity(double change) {
        targetVelocity = Math.max(MIN_TARGET_VELOCITY,
                Math.min(MAX_TARGET_VELOCITY, targetVelocity + change));
    }

    // ---- Intake, feeder, pusher ----

    public void setIntake(double power) {
        if (power == 0) {
            off(intake);
        } else {
            on(intake);
            intake.setPower(power);
        }
    }

    /** One line for telemetry: what each Expansion Hub motor is being told to do. */
    public String expansionHubStatus() {
        return String.format("flywheel %s %.0f t/s | intake %s %.2f",
                flywheel.isMotorEnabled() ? "ON" : "off", getFlywheelVelocity(),
                intake.isMotorEnabled() ? "ON" : "off", intake.getPower());
    }

    public void setFeeder(double power) {
        feeder.setPower(power);
    }

    public void pusherUp() {
        pollenPusher.setPosition(PUSHER_UP);
    }

    public void pusherDown() {
        pollenPusher.setPosition(PUSHER_DOWN);
    }

    public void stopAll() {
        drive(0, 0, 0);
        stopFlywheel();
        setIntake(0);
        setFeeder(0);
    }
}