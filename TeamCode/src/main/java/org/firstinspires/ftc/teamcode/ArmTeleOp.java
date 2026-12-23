package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.mechanisms.Arm;

@TeleOp(name = "Arm Angle Presets")
public class ArmTeleOp extends LinearOpMode {
    private final Arm arm = new Arm();
    // Check these limits against your arm before calibrating.
    private static final double CAL_LOW = 0.02;
    private static final double CAL_HIGH = 0.65;
    private static final double CAL_STEP = 0.005;

    @Override
    public void runOpMode() throws InterruptedException {
        arm.init(hardwareMap);
        telemetry.addLine("Calibrate: hold gamepad 2 left bumper when pressing Start.");
        telemetry.addLine("Normal: gamepad 2 A=0, X=60, B=120, Y=180.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        if (gamepad2.left_bumper) {
            calibrate();
            return;
        }
        if (!arm.hasCalibration()) {
            while (opModeIsActive()) {
                telemetry.addLine("No saved calibration. Restart holding gamepad 2 left bumper.");
                telemetry.update();
                idle();
            }
            return;
        }

        arm.start();
        while (opModeIsActive()) {
            if (gamepad2.a) arm.setTargetDegrees(0.0);
            else if (gamepad2.x) arm.setTargetDegrees(60.0);
            else if (gamepad2.b) arm.setTargetDegrees(120.0);
            else if (gamepad2.y) arm.setTargetDegrees(180.0);
            arm.update();
            telemetry.addData("Target angle", "%.0f deg", arm.getTargetDegrees());
            telemetry.addData("Commanded angle", "%.1f deg", arm.getCommandedDegrees());
            telemetry.update();
            idle();
        }
    }

    private void calibrate() {
        double position = Range.clip(arm.getCalibrationPosition(0), CAL_LOW, CAL_HIGH);
        double[] saved = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        int[] degrees = {0, 60, 120, 180};
        boolean[] oldButtons = {gamepad2.a, gamepad2.x, gamepad2.b, gamepad2.y};
        int oldDirection = 0;
        boolean moved = false;
        ElapsedTime repeat = new ElapsedTime();
        String status = "Move with D-pad, then measure the angle.";

        while (opModeIsActive()) {
            // D-pad moves the servo slowly. Check CAL_LOW and CAL_HIGH first.
            int direction = (gamepad2.dpad_right ? 1 : 0) - (gamepad2.dpad_left ? 1 : 0);
            if (direction != 0 && (direction != oldDirection || repeat.seconds() >= 0.15)) {
                position = Range.clip(position + direction * CAL_STEP, CAL_LOW, CAL_HIGH);
                arm.setCalibrationPosition(position);
                moved = true;
                repeat.reset();
            }
            oldDirection = direction;

            // At each measured angle, tap its button to record the position.
            boolean[] buttons = {gamepad2.a, gamepad2.x, gamepad2.b, gamepad2.y};
            boolean recorded = false;
            for (int i = 0; i < 4; i++) {
                if (moved && buttons[i] && !oldButtons[i]) {
                    saved[i] = position;
                    recorded = true;
                }
                oldButtons[i] = buttons[i];
            }

            if (recorded) {
                boolean complete = true;
                for (double point : saved) {
                    if (Double.isNaN(point)) complete = false;
                }
                if (complete) {
                    status = arm.saveCalibration(saved)
                            ? "Saved! Stop and restart normally."
                            : "Not saved. Recheck angles and record each point again.";
                } else {
                    status = "Point recorded. Keep going.";
                }
            }

            telemetry.addLine("Gamepad 2: D-pad left/right moves the arm.");
            telemetry.addLine("Measure angle, then tap A=0, X=60, B=120, Y=180.");
            telemetry.addData("Servo position", "%.3f", position);
            if (!moved) telemetry.addLine("Move with D-pad before recording.");
            for (int i = 0; i < 4; i++) {
                telemetry.addData(degrees[i] + " deg", Double.isNaN(saved[i]) ? "not recorded" : "recorded");
            }
            telemetry.addData("Status", status);
            telemetry.update();
            idle();
        }
    }
}
