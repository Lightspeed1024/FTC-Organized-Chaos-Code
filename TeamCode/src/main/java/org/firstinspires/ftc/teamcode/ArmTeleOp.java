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
        telemetry.addLine("Arm stays put until a button is pressed.");
        telemetry.addLine("Gamepad 2: A = starting angle, B = 130 degrees forward.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        arm.start();
        while (opModeIsActive()) {
            if (gamepad2.a) arm.setTargetDegrees(-90.0);
            else if (gamepad2.b) arm.setTargetDegrees(-220.0);

            arm.update();
            telemetry.addData("Target angle", "%.0f deg", arm.getTargetDegrees());
            telemetry.update();
            idle();
        }
    }
}
