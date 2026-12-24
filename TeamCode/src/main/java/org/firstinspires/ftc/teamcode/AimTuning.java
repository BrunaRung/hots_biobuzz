package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * The normal TeleOp plus a menu to change the numbers in Tuning while the robot runs. Every change works
 * immediately and is saved on the robot, so the TeleOp uses it too.
 *
 *   Gamepad 1 dpad up / down        choose a value
 *   Gamepad 1 dpad left / right     change it (hold RIGHT BUMPER for steps 10 times bigger)
 *   Gamepad 1 right stick button    put it back to the default in the code
 *   Gamepad 2 dpad left / right     flywheel target -20 / +20 ticks/s
 *
 * Everything else is the same as in the TeleOp. In what order to tune: see LIMELIGHT_README.md.
 */
@TeleOp(name = "Aim Tuning", group = "Test")
public class AimTuning extends BioBuzzTeleOp {

    private final List<Tuning.Value> values = Tuning.all();
    private int selected = 0;
    private boolean resetWasDown = false;

    @Override
    protected void dpadControls() {
        if (gamepad2.dpadRightWasPressed()) robot.adjustTargetVelocity(VELOCITY_STEP);
        if (gamepad2.dpadLeftWasPressed()) robot.adjustTargetVelocity(-VELOCITY_STEP);

        if (gamepad1.dpadUpWasPressed()) selected = (selected + values.size() - 1) % values.size();
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % values.size();

        Tuning.Value value = values.get(selected);
        double step = value.step * (gamepad1.right_bumper ? 10 : 1);
        if (gamepad1.dpadRightWasPressed()) change(value, step);
        if (gamepad1.dpadLeftWasPressed()) change(value, -step);

        boolean resetDown = gamepad1.right_stick_button;
        if (resetDown && !resetWasDown) {
            value.reset();
            Tuning.save();
        }
        resetWasDown = resetDown;
    }

    private void change(Tuning.Value value, double step) {
        value.set(value.get() + step);
        Tuning.save();
    }

    @Override
    protected void showTelemetry(boolean feedingShot) {
        // A few values around the selected one, so the list fits on the screen.
        for (int offset = -2; offset <= 2; offset++) {
            Tuning.Value value = values.get((selected + offset + values.size()) % values.size());
            telemetry.addLine(String.format("%s %s: %.4f%s", offset == 0 ? ">>" : "    ",
                    value.name, value.get(), value.isSaved() ? " *" : ""));
        }
        telemetry.addLine("* = saved on this robot, wins over the code");
        telemetry.addData("Tag height", "%.1f in   (CELL up %.1f, down %.1f)",
                navigator.localizer.getLastTagHeight(),
                HiveField.tag(34, true)[2], HiveField.tag(34, false)[2]);
        super.showTelemetry(feedingShot);
    }
}
