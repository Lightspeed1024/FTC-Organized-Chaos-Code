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

        waitForStart();

        if (isStopRequested()) return;

        arm.start();

        while (opModeIsActive()) {
            if (gamepad2.a) arm.setTargetDegrees(0);
            else if (gamepad2.x) arm.setTargetDegrees(-100);
            else if (gamepad2.b) arm.setTargetDegrees(-150);
            else if (gamepad2.y) arm.setTargetDegrees(-225);

            arm.update();

            telemetry.addData("Target", arm.getTargetDegrees());
            telemetry.update();
            idle();
        }
    }
}
