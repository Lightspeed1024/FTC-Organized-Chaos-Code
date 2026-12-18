package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;

@Disabled
@Autonomous
public class OdometryReadingTest extends LinearOpMode {
    Pinpoint pinpoint = new Pinpoint();

    @Override
    public void runOpMode() throws InterruptedException {
        pinpoint.init(hardwareMap);

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                pinpoint.resetPosAndIMU();
            }

            pinpoint.update();
            telemetry.addData("X (forward)", pinpoint.getXInches());
            telemetry.addData("Y (strafe)", pinpoint.getYInches());
            telemetry.addData("Heading", pinpoint.getHeadingDegrees());
            telemetry.update();
        }
    }
}
