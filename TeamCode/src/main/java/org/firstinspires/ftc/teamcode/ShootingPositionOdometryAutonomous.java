package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;

@Autonomous(name = "Shooting Position Autonomous (Odometry)")
public class ShootingPositionOdometryAutonomous extends LinearOpMode {
    private static final double DRIVE_POWER = 0.45;
    private static final double TURN_POWER = 0.30;
    private static final double START_BACK_FROM_WALL_INCHES = 3.0;
    private static final double ROBOT_CENTER_TO_FRONT_INCHES = 9.3;
    private static final double STRAFE_RIGHT_INCHES = 48.0;
    private static final double STRAFE_LEFT_INCHES = 50.0;
    private static final double FORWARD_BEFORE_INTAKING_INCHES = 3.0;
    private static final double BACKWARD_AFTER_INTAKING_INCHES = 4.0;
    private static final double BACKWARD_INCHES = 108.0;
    private static final double FINAL_STRAFE_RIGHT_INCHES = 40.0;
    private static final double MOVE_TIMEOUT_SECONDS = 15.0;
    private static final double INTAKE_POWER = 1.0;
    private static final long INTAKE_COLLECTION_TIME_MILLISECONDS = 3000;
    private static final double SHOOTER_TARGET_RPM = 2400.0;
    private static final double SHOOTER_READY_RPM = 2160.0;
    private static final double SHOOTER_SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final int BALLS_PER_VOLLEY = 4;
    private static final long FEED_TIME_MILLISECONDS = 800;
    private static final long BETWEEN_BALLS_PAUSE_MILLISECONDS = 250;
    private static final long FOURTH_BALL_EXTRA_TIME_MILLISECONDS = 1000;

    private static final Pose2D startPose = new Pose2D(
            DistanceUnit.INCH, 60, ROBOT_CENTER_TO_FRONT_INCHES,
            AngleUnit.DEGREES, -90);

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

        pinpoint.setStartingPose(startPose);

        waitForStart();

        if (!opModeIsActive()) {
            drivetrain.stop();
            shooter.stop();
            intake.spinIntake(0.0);
            return;
        }

        // Spin up the shooter before starting the intake, so the first ball
        // does not reach the shooter before the flywheel is ready.
        shooter.setRPM(SHOOTER_TARGET_RPM);
        if (!waitForShooterReady()) {
            shooter.stop();
            return;
        }

        // Keep the intake running for the whole path. The final cleanup stops it.
        intake.spinIntake(INTAKE_POWER);
        try {
            runPath();
        } finally {
            intake.spinIntake(0.0);
            shooter.stop();
            drivetrain.stop();
        }
    }

    private void runPath() throws InterruptedException {
        // Move 3 inches backward, then shoot up to four game pieces.
        if (!moveTo(START_BACK_FROM_WALL_INCHES, 0.0, 0.0)) return;
        // 1. Shoot up to four game pieces.
        if (!shootVolley()) return;

        // 2. Strafe right 48 inches. Positive left-coordinate values mean left,
        // so right is negative.
        if (!moveTo(
                START_BACK_FROM_WALL_INCHES,
                -STRAFE_RIGHT_INCHES,
                0.0)) return;

        // 3. Move forward 3 inches to get closer to the balls.
        double intakeForwardTarget =
                START_BACK_FROM_WALL_INCHES + FORWARD_BEFORE_INTAKING_INCHES;
        if (!moveTo(intakeForwardTarget, -STRAFE_RIGHT_INCHES, 0.0)) return;

        // 4. Run the intake for 3 seconds to collect the balls.
        if (!runIntake()) return;

        // Back up 4 inches after intaking.
        double intakeReturnTarget =
                intakeForwardTarget - BACKWARD_AFTER_INTAKING_INCHES;
        if (!moveTo(intakeReturnTarget, -STRAFE_RIGHT_INCHES, 0.0)) return;

        // 5. Strafe left 50 inches, which goes 2 inches past the center line.
        double leftReturnTarget = -STRAFE_RIGHT_INCHES + STRAFE_LEFT_INCHES;
        if (!moveTo(
                intakeReturnTarget,
                leftReturnTarget,
                0.0)) return;

        // 6. Shoot immediately after strafing left.
        if (!shootVolley()) return;

        // 7. Drive backward 108 inches from the current position.
        double backwardTarget = intakeReturnTarget - BACKWARD_INCHES;
        if (!moveTo(backwardTarget, 0.0, 0.0)) return;

        // 8. Strafe right 40 inches while keeping the same heading.
        double finalStrafeTarget = leftReturnTarget - FINAL_STRAFE_RIGHT_INCHES;
        if (!moveTo(backwardTarget, finalStrafeTarget, 0.0)) return;

        telemetry.addLine("Path complete");
        telemetry.update();
        sleep(1000);
    }

    private boolean moveTo(Pose2D targetPose) {
        boolean reachedTarget = drivetrain.moveToPosition(
                pinpoint,
                targetPose,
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

    private boolean runIntake() throws InterruptedException {
        telemetry.addLine("Intake collecting balls");
        telemetry.update();
        sleep(INTAKE_COLLECTION_TIME_MILLISECONDS);
        return opModeIsActive();
    }

    private boolean waitForShooterReady() {
        ElapsedTime spinupTimer = new ElapsedTime();
        spinupTimer.reset();

        while (opModeIsActive()
                && shooter.getRPM() < SHOOTER_READY_RPM
                && spinupTimer.seconds() < SHOOTER_SPINUP_TIMEOUT_SECONDS) {
            telemetry.addData(
                    "Shooter before intake",
                    "Spinning up: %.0f RPM",
                    shooter.getRPM());
            telemetry.addData("Target RPM", "%.0f", SHOOTER_TARGET_RPM);
            telemetry.update();
            idle();
        }

        if (!opModeIsActive() || shooter.getRPM() < SHOOTER_READY_RPM) {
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

                sleep(FEED_TIME_MILLISECONDS);

                if (ballNumber < BALLS_PER_VOLLEY) {
                    sleep(BETWEEN_BALLS_PAUSE_MILLISECONDS);
                } else {
                    // Give the fourth ball extra time to clear the shooter.
                    sleep(FOURTH_BALL_EXTRA_TIME_MILLISECONDS);
                }
            }
        } finally {
            shooter.stop();
        }

        return opModeIsActive();
    }
}
