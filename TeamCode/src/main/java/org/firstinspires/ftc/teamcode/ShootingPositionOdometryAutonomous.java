package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;

@Autonomous(name = "Shooting Position Autonomous (Odometry)")
public class ShootingPositionOdometryAutonomous extends LinearOpMode {
    private static final double DRIVE_POWER = 0.45;
    private static final double TURN_POWER = 0.30;
    private static final double START_BACK_FROM_WALL_INCHES = -3.0;
    private static final double STRAFE_RIGHT_INCHES = 48.0;
    private static final double FORWARD_WHILE_INTAKING_INCHES = 4.0;
    private static final double EXTRA_FORWARD_AFTER_STRAFE_INCHES = 6.0;
    private static final double BACKWARD_INCHES = 108.0;
    private static final double FINAL_STRAFE_RIGHT_INCHES = 40.0;
    private static final double MOVE_TIMEOUT_SECONDS = 10.0;
    private static final double INTAKE_POWER = 1.0;
    private static final long EXTRA_INTAKE_TIME_MILLISECONDS = 1500;
    private static final long FINAL_INTAKE_TIME_MILLISECONDS = 3000;
    private static final double SHOOTER_TARGET_RPM = 2400.0;
    private static final double SHOOTER_READY_RPM = 2160.0;
    private static final double SHOOTER_SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final int BALLS_PER_VOLLEY = 4;
    private static final double FEED_POWER = 1.0;
    private static final long FEED_TIME_MILLISECONDS = 800;
    private static final long BETWEEN_BALLS_PAUSE_MILLISECONDS = 250;

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final Pinpoint pinpoint = new Pinpoint();
    private final Intake intake = new Intake();
    private final PollenShooter shooter = new PollenShooter();

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain.init(this, hardwareMap);
        pinpoint.init(hardwareMap);
        intake.init(hardwareMap);
        shooter.init(hardwareMap);

        telemetry.addLine("Shooting position autonomous ready");
        telemetry.addLine("Keep the robot still until you press Start");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            drivetrain.stop();
            shooter.stop();
            intake.spinIntake(0.0);
            return;
        }

        // Move 3 inches backward to get away from the starting wall.
        if (!moveTo(START_BACK_FROM_WALL_INCHES, 0.0, 0.0)) return;

        // 1. Shoot up to four game pieces.
        if (!shootVolley()) return;

        // 2. Strafe right 48 inches. Positive left-coordinate values mean left,
        // so right is negative.
        if (!moveTo(
                START_BACK_FROM_WALL_INCHES,
                -STRAFE_RIGHT_INCHES,
                0.0)) return;

        // 3–4. Intake while moving forward 4 inches, then keep intaking briefly.
        if (!intakeWhileMovingTo(
                START_BACK_FROM_WALL_INCHES + FORWARD_WHILE_INTAKING_INCHES,
                -STRAFE_RIGHT_INCHES,
                EXTRA_INTAKE_TIME_MILLISECONDS)) return;

        // 5. Strafe left 48 inches to return to the center line.
        if (!moveTo(
                START_BACK_FROM_WALL_INCHES + FORWARD_WHILE_INTAKING_INCHES,
                0.0,
                0.0)) return;

        // Move 6 more inches forward with the intake on, then keep intaking
        // for 3 more seconds to collect the balls.
        double forwardAfterStrafeTarget =
                START_BACK_FROM_WALL_INCHES
                        + FORWARD_WHILE_INTAKING_INCHES
                        + EXTRA_FORWARD_AFTER_STRAFE_INCHES;
        if (!intakeWhileMovingTo(
                forwardAfterStrafeTarget,
                0.0,
                FINAL_INTAKE_TIME_MILLISECONDS)) return;

        // 6. Shoot up to four game pieces.
        if (!shootVolley()) return;

        // 7. Drive backward 108 inches from the current position.
        double backwardTarget =
                forwardAfterStrafeTarget - BACKWARD_INCHES;
        if (!moveTo(backwardTarget, 0.0, 0.0)) return;

        // 8. Strafe right 40 inches while keeping the same heading.
        if (!moveTo(backwardTarget, -FINAL_STRAFE_RIGHT_INCHES, 0.0)) return;

        drivetrain.stop();
        intake.spinIntake(0.0);
        shooter.stop();
        telemetry.addLine("Path complete");
        telemetry.update();
        sleep(1000);
    }

    private boolean moveTo(
            double forwardInches,
            double leftInches,
            double headingDegrees) {
        boolean reachedTarget = drivetrain.driveToPosition(
                pinpoint,
                forwardInches,
                leftInches,
                headingDegrees,
                DRIVE_POWER,
                TURN_POWER,
                MOVE_TIMEOUT_SECONDS);

        if (!reachedTarget && opModeIsActive()) {
            telemetry.addLine("Move timed out. Autonomous stopped.");
            telemetry.update();
            drivetrain.stop();
        }

        return reachedTarget;
    }

    private boolean intakeWhileMovingTo(
            double forwardInches,
            double leftInches,
            long extraIntakeTimeMilliseconds) throws InterruptedException {
        boolean reachedTarget;
        try {
            intake.spinIntake(INTAKE_POWER);
            reachedTarget = moveTo(forwardInches, leftInches, 0.0);
            if (reachedTarget && extraIntakeTimeMilliseconds > 0) {
                sleep(extraIntakeTimeMilliseconds);
            }
        } finally {
            intake.spinIntake(0.0);
        }
        return reachedTarget;
    }

    private boolean shootVolley() throws InterruptedException {
        shooter.setRPM(SHOOTER_TARGET_RPM);
        try {
            for (int ballNumber = 1;
                    ballNumber <= BALLS_PER_VOLLEY;
                    ballNumber++) {
                ElapsedTime spinupTimer = new ElapsedTime();
                spinupTimer.reset();

                while (opModeIsActive()
                        && shooter.getRPM() < SHOOTER_READY_RPM
                        && spinupTimer.seconds()
                                < SHOOTER_SPINUP_TIMEOUT_SECONDS) {
                    telemetry.addData(
                            "Shooter",
                            "Spinning up: %.0f RPM",
                            shooter.getRPM());
                    telemetry.addData("Target", "%.0f RPM", SHOOTER_TARGET_RPM);
                    telemetry.update();
                    idle();
                }

                if (!opModeIsActive()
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

                intake.spinIntake(FEED_POWER);
                sleep(FEED_TIME_MILLISECONDS);
                intake.spinIntake(0.0);

                if (ballNumber < BALLS_PER_VOLLEY) {
                    sleep(BETWEEN_BALLS_PAUSE_MILLISECONDS);
                }
            }
        } finally {
            intake.spinIntake(0.0);
            shooter.stop();
        }

        return opModeIsActive();
    }
}
