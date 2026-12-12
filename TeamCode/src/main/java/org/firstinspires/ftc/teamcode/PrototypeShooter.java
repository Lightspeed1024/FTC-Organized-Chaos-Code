package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;

@TeleOp(name = "Prototype Shooter Test")
public class PrototypeShooter extends LinearOpMode {
    private static final double HIGH_RPM = 2400.0;
    private static final double LOW_RPM = 1600.0;

    private final PollenShooter shooter = new PollenShooter();
    private final Intake intake = new Intake();

    @Override
    public void runOpMode() throws InterruptedException {
        shooter.init(hardwareMap);
        intake.init(hardwareMap);

        boolean shooterOn = false;
        double targetRPM = HIGH_RPM;

        telemetry.addLine("Shooter test ready");
        telemetry.addLine("Gamepad 1 A: start/stop shooter");
        telemetry.addLine("Gamepad 1 Y: switch 1600/2400 RPM");
        telemetry.addLine("Gamepad 2 right trigger: intake/feed");
        telemetry.addLine("Gamepad 2 left trigger: reverse intake");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                if (gamepad1.aWasPressed()) {
                    shooterOn = !shooterOn;
                }

                if (gamepad1.yWasPressed()) {
                    targetRPM = targetRPM == HIGH_RPM ? LOW_RPM : HIGH_RPM;
                }

                if (shooterOn) {
                    shooter.setRPM(targetRPM);
                } else {
                    shooter.stop();
                }

                if (gamepad2.right_trigger > 0.05) {
                    intake.spinIntake(gamepad2.right_trigger);
                } else if (gamepad2.left_trigger > 0.05) {
                    intake.spinIntake(-gamepad2.left_trigger);
                } else {
                    intake.spinIntake(0.0);
                }

                telemetry.addData("Shooter On", shooterOn);
                telemetry.addData("Target RPM", "%.0f", targetRPM);
                telemetry.addData("Current RPM", "%.0f", shooter.getRPM());
                telemetry.addData("Intake Power", "%.2f", intake.getSpeed());
                telemetry.update();
                idle();
            }
        } finally {
            shooter.stop();
            intake.spinIntake(0.0);
        }
    }
}
