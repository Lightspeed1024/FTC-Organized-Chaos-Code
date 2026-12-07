package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.BasicCatapultShooter;

/**
 * teleop for testing the choo choo catapult prototype
 * shows up as PrototypeCatapult on the driver hub
 */
@TeleOp(name = "PrototypeCatapult", group = "Test")
public class PrototypeCatapult extends LinearOpMode {


    private final BasicCatapultShooter catapult = new BasicCatapultShooter();

    /**
     * main teleop code
     */
    @Override
    public void runOpMode() throws InterruptedException {
        /** sets up the servo when u hit init */
        catapult.init(hardwareMap);

        /** prints controls on the driver hub screen */
        telemetry.addLine("Robot is ready");
        telemetry.addLine("Gamepad 1 A: fire catapult");
        telemetry.update();

        /** waits until start is pressed */
        waitForStart();

        /** stops everything if u hit stop before the match even starts */
        if (isStopRequested()) {
            catapult.stop();
            return;
        }

        try {
            /** main loop that keeps running during teleop */
            while (opModeIsActive()) {

                /** fires the catpult each time you press A */
                if (gamepad1.aWasPressed()) {
                    catapult.fire();
                }

                /** keeps checking the timer so it stops after 1 spin */
                catapult.update();

                /** shows on screen if its firing or ready */
                telemetry.addData("Catapult State", catapult.isFiring() ? "FIRING" : "READY");
                telemetry.update();

                idle();
            }
        } finally {
            /** makes sure the servo stops when teleop ends */
            catapult.stop();
        }
    }
}
