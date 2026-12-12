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
    private static final double DRIVE_DISTANCE_INCHES = 48.0;
    private static final double FINAL_FORWARD_INCHES = 108.0;
    private static final double FINAL_LEFT_STRAFE_INCHES = 48.0;
    private static final double LEFT_TURN_DEGREES = 90.0;
    private static final double MOVE_TIMEOUT_SECONDS = 10.0;
    private static final double INTAKE_POWER = 1.0;
    private static final long INTAKE_TIME_MILLISECONDS = 1500;
    private static final double SHOOTER_TARGET_RPM = 2400.0;
    private static final double SHOOTER_READY_RPM = 2160.0;
    private static final double SHOOTER_SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final int BALLS_PER_VOLLEY = 4;
    private static final double FEED_POWER = 1.0;
    private static final long FEED_TIME_MILLISECONDS = 600;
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

        // Shoot up to four preloaded game pieces.
        if (!shootVolley()) return;

        // Turn left 90 degrees in place.
        if (!moveTo(0.0, 0.0, LEFT_TURN_DEGREES)) return;

        // Drive straight ahead 48 inches while facing left.
        // The drivetrain's field coordinates use positive values for left.
        if (!moveTo(0.0, DRIVE_DISTANCE_INCHES, LEFT_TURN_DEGREES)) return;

        // Run the intake briefly to collect the game piece.
        runIntake();

        // Drive backward 48 inches along the same path to the turning spot.
        if (!moveTo(0.0, 0.0, LEFT_TURN_DEGREES)) return;

        // Turn right 90 degrees to face the starting direction again.
        if (!moveTo(0.0, 0.0, 0.0)) return;

        // Shoot up to four game pieces collected by the intake.
        if (!shootVolley()) return;

        // Drive forward 108 inches from the starting spot.
        if (!moveTo(FINAL_FORWARD_INCHES, 0.0, 0.0)) return;

        // Strafe left 48 inches while keeping the same heading.
        if (!moveTo(FINAL_FORWARD_INCHES, FINAL_LEFT_STRAFE_INCHES, 0.0)) return;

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

    private void runIntake() throws InterruptedException {
        telemetry.addLine("Running intake");
        telemetry.update();

        try {
            intake.spinIntake(INTAKE_POWER);
            sleep(INTAKE_TIME_MILLISECONDS);
        } finally {
            intake.spinIntake(0.0);
        }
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
