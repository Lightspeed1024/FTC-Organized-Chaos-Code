package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Arm;

@TeleOp(name = "Arm Angle Presets")
public class ArmTeleOp extends LinearOpMode {
    private final Arm arm = new Arm();

    @Override
    public void runOpMode() throws InterruptedException {
        arm.init(hardwareMap);
        telemetry.addLine("Starts at original -90 degrees");
        telemetry.addLine("Gamepad 2: A/X/B/Y select arm presets");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        arm.start();
        while (opModeIsActive()) {
            // New scale = original angle + 90 degrees.
            if (gamepad2.a) arm.setServoAngle(90.0);       // Original 0
            else if (gamepad2.x) arm.setServoAngle(30.0);  // Original -60
            else if (gamepad2.b) arm.setServoAngle(5.0);   // Original -85
            else if (gamepad2.y) arm.setServoAngle(-45.0); // Original -135

            arm.update();
            telemetry.addData("Target (new scale)", "%.0f deg", arm.getTargetServoAngle());
            telemetry.addData("Target (original)", "%.0f deg", arm.getTargetDegrees());
            telemetry.update();
            idle();
        }
    }
}
