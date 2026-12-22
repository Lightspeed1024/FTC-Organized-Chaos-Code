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
        telemetry.addLine("Gamepad 2: A = 0, X = -30, B = -45, Y = -60 degrees");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        arm.start();
        while (opModeIsActive()) {
            // Angles are relative to the starting pose (original -90 degrees).
            if (gamepad2.a) arm.setTargetDegrees(0.0);
            else if (gamepad2.x) arm.setTargetDegrees(-30.0);
            else if (gamepad2.b) arm.setTargetDegrees(-45.0);
            else if (gamepad2.y) arm.setTargetDegrees(-60.0);

            arm.update();
            telemetry.addData("Target from start", "%.0f deg", arm.getTargetDegrees());
            telemetry.addData("Original target", "%.0f deg", arm.getOriginalTargetDegrees());
            telemetry.update();
            idle();
        }
    }
}
