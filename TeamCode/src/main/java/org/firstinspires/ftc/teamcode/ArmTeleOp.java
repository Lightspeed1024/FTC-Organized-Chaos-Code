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
        telemetry.addLine("Start: -60 degrees");
        telemetry.addLine("Gamepad 2: A = -60, X = -170, B = -200, Y = -220");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        arm.start();
        while (opModeIsActive()) {
            if (gamepad2.a) arm.setTargetDegrees(-60.0);
            else if (gamepad2.x) arm.setTargetDegrees(-170.0);
            else if (gamepad2.b) arm.setTargetDegrees(-200.0);
            else if (gamepad2.y) arm.setTargetDegrees(-220.0);

            arm.update();
            telemetry.addData("Target angle", "%.0f deg", arm.getTargetDegrees());
            telemetry.addData("Commanded angle", "%.1f deg", arm.getCommandedDegrees());
            telemetry.update();
            idle();
        }
    }
}
