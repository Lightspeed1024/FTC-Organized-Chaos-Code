package org.firstinspires.ftc.teamcode.utilities;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;

public class AutonomousActions {

    MecanumDrivetrain drivetrain;
    Intake intake;
    PollenShooter shooter;
    Telemetry telemetry;
    LinearOpMode opMode;

    private static final double SHOOTER_TARGET_RPM = 2400.0;
    private static final double SHOOTER_READY_RPM = 2160.0;
    private static final double SHOOTER_SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final long INTAKE_COLLECTION_TIME_MILLISECONDS = 3000;



    public void init(LinearOpMode linearOpMode, MecanumDrivetrain mecanumDrivetrain, Intake intakeParameter, PollenShooter pollenShooter) {
        telemetry = linearOpMode.telemetry;
        opMode = linearOpMode;
        drivetrain = mecanumDrivetrain;
        intake = intakeParameter;
        shooter = pollenShooter;
    }

    private boolean runIntake() throws InterruptedException {
        telemetry.addLine("Intake collecting balls");
        telemetry.update();
        opMode.sleep(INTAKE_COLLECTION_TIME_MILLISECONDS);
        return opMode.opModeIsActive();
    }

    public boolean waitForShooterReady() {
        ElapsedTime spinupTimer = new ElapsedTime();
        spinupTimer.reset();

        while (opMode.opModeIsActive()
                && shooter.getRPM() < SHOOTER_READY_RPM
                && spinupTimer.seconds() < SHOOTER_SPINUP_TIMEOUT_SECONDS) {
            telemetry.addData(
                    "Shooter before intake",
                    "Spinning up: %.0f RPM",
                    shooter.getRPM());
            telemetry.addData("Target RPM", "%.0f", SHOOTER_TARGET_RPM);
            telemetry.update();
            opMode.idle();
        }

        if (!opMode.opModeIsActive() || shooter.getRPM() < SHOOTER_READY_RPM) {
            telemetry.addLine("Shooter did not reach speed. Autonomous stopped.");
            telemetry.addData("Shooter RPM", "%.0f", shooter.getRPM());
            telemetry.update();
            return false;
        }

        return true;
    }
}
