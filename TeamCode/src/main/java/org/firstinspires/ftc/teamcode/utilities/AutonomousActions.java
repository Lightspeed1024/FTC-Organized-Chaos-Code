package org.firstinspires.ftc.teamcode.utilities;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;

public class AutonomousActions {

    MecanumDrivetrain drivetrain;
    Intake intake;
    PollenShooter shooter;
    Telemetry telemetry;
    LinearOpMode opMode;
    Pinpoint pinpoint;

    private static final double SHOOTER_TARGET_RPM = 2400.0;
    private static final double SHOOTER_READY_RPM = 2160.0;
    private static final double SHOOTER_SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final long INTAKE_COLLECTION_TIME_MILLISECONDS = 3000;
    private static final double DRIVE_POWER = 0.8;
    private static final double TURN_POWER = 0.30;
    private static final double START_BACK_FROM_WALL_INCHES = -5.0;
    private static final double STRAFE_RIGHT_INCHES = 48.0;
    private static final double FORWARD_BEFORE_INTAKING_INCHES = 5.0;
    private static final double BACKWARD_AFTER_INTAKING_INCHES = 4.0;
    private static final double BACKWARD_INCHES = 80.0;
    private static final double FINAL_STRAFE_RIGHT_INCHES = 60.0;
    private static final double MOVE_TIMEOUT_SECONDS = 15.0;
    private static final double INTAKE_POWER = 1.0;
    private static final int BALLS_PER_VOLLEY = 4;
    private static final long FEED_TIME_MILLISECONDS = 800;
    private static final long BETWEEN_BALLS_PAUSE_MILLISECONDS = 250;
    private static final long FOURTH_BALL_EXTRA_TIME_MILLISECONDS = 1000;


    public void init(LinearOpMode linearOpMode,
                     MecanumDrivetrain mecanumDrivetrain,
                     Intake intakeParameter,
                     PollenShooter pollenShooter,
                     Pinpoint pinpointParameter) {
        telemetry = linearOpMode.telemetry;
        opMode = linearOpMode;
        drivetrain = mecanumDrivetrain;
        intake = intakeParameter;
        shooter = pollenShooter;
        pinpoint = pinpointParameter;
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

    private boolean shootVolley() throws InterruptedException {
        shooter.setRPM(SHOOTER_TARGET_RPM);
        try {
            for (int ballNumber = 1;
                 ballNumber <= BALLS_PER_VOLLEY;
                 ballNumber++) {
                ElapsedTime spinupTimer = new ElapsedTime();
                spinupTimer.reset();

                while (opMode.opModeIsActive()
                        && shooter.getRPM() < SHOOTER_READY_RPM
                        && spinupTimer.seconds()
                        < SHOOTER_SPINUP_TIMEOUT_SECONDS) {
                    telemetry.addData(
                            "Shooter",
                            "Spinning up: %.0f RPM",
                            shooter.getRPM());
                    telemetry.addData("Target", "%.0f RPM", SHOOTER_TARGET_RPM);
                    telemetry.update();
                    opMode.idle();
                }

                if (!opMode.opModeIsActive()
                        || shooter.getRPM() < SHOOTER_READY_RPM) {
                    telemetry.addLine(
                            "Shooter did not reach speed. Autonomous stopped.");
                    telemetry.addData("Shooter RPM", "%.0f", shooter.getRPM());
                    telemetry.update();
                    return false;
                }

                telemetry.addData(
                        "Feeding ball",
                        "%d of %d",
                        ballNumber,
                        BALLS_PER_VOLLEY);
                telemetry.update();

                opMode.sleep(FEED_TIME_MILLISECONDS);

                if (ballNumber < BALLS_PER_VOLLEY) {
                    opMode.sleep(BETWEEN_BALLS_PAUSE_MILLISECONDS);
                } else {
                    // Give the fourth ball extra time to clear the shooter.
                    opMode.sleep(FOURTH_BALL_EXTRA_TIME_MILLISECONDS);
                }
            }
        } finally {
            shooter.stop();
        }

        return opMode.opModeIsActive();
    }

    private boolean moveTo(
            double forwardInches,
            double leftInches,
            double headingDegrees,
            double timeoutSeconds) {
        boolean reachedTarget = drivetrain.driveToPosition(
                pinpoint,
                forwardInches,
                leftInches,
                headingDegrees,
                DRIVE_POWER,
                TURN_POWER,
                timeoutSeconds);

        if (!reachedTarget && opMode.opModeIsActive()) {
            telemetry.addLine("Move timed out. Autonomous stopped.");
            telemetry.update();
            drivetrain.stop();
        }

        return reachedTarget;
    }
}
