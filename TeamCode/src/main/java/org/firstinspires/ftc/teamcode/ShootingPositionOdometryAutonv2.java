package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;
// import org.firstinspires.ftc.teamcode.mechanisms.ServoGate;

@Autonomous(name = "Shooting Position Autonomous (Odometry)")
public class ShootingPositionOdometryAutonv2 extends LinearOpMode {
    private static final double DRIVE_POWER = 0.45;
    private static final double TURN_POWER = 0.30;
    private static final double START_BACKWARD_INCHES = 3.0;
    private static final double FIRST_TURN_RIGHT_DEGREES = -90.0;
    private static final double STRAFE_LEFT_AFTER_TURN_INCHES = 3.0;
    private static final double DRIVE_FORWARD_TO_GATE_INCHES = 40.0;
    private static final double DRIVE_BACK_FROM_GATE_INCHES = 40.0;
    private static final double SECOND_TURN_LEFT_DEGREES = 0.0;
    private static final double FINAL_BACKWARD_INCHES = 98.0;
    private static final double FINAL_STRAFE_RIGHT_INCHES = 40.0;
    private static final long SHOOTER_SETTLE_TIME_MILLISECONDS = 2000;
    private static final double MOVE_TIMEOUT_SECONDS = 15.0;
    private static final double INTAKE_POWER = 1.0;
    private static final double SHOOTER_TARGET_RPM = 2400.0;
    private static final double SHOOTER_READY_RPM = 2160.0;
    private static final double SHOOTER_SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final int BALLS_PER_VOLLEY = 4;
    private static final long FEED_TIME_MILLISECONDS = 800;
    private static final long BETWEEN_BALLS_PAUSE_MILLISECONDS = 250;
    private static final long FOURTH_BALL_EXTRA_TIME_MILLISECONDS = 1000;

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final Pinpoint pinpoint = new Pinpoint();
    private final Intake intake = new Intake();
    private final PollenShooter shooter = new PollenShooter();
    // private final ServoGate gate = new ServoGate();

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain.init(this, hardwareMap);
        pinpoint.init(hardwareMap);
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
        // gate.init(hardwareMap);

        telemetry.addLine("Shooting position autonomous ready");
        telemetry.addLine("Keep the robot still until you press Start");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            drivetrain.stop();
            shooter.stop();
            intake.spinIntake(0.0);
            // gate.close();
            return;
        }

        try {
            // 1. Start the shooter, wait for target speed, and let it run 2 seconds.
            shooter.setRPM(SHOOTER_TARGET_RPM);
            if (!waitForShooterReady()) return;
            sleep(SHOOTER_SETTLE_TIME_MILLISECONDS);

            // 4. Move backward 3 inches before starting the intake.
            if (!moveTo(-START_BACKWARD_INCHES, 0.0, 0.0)) return;

            // 5. Start the intake. It stays on until the program exits.
            intake.spinIntake(INTAKE_POWER);
            runPathAfterIntakeStarts();
        } finally {
            intake.spinIntake(0.0);
            shooter.stop();
            // gate.close();
            drivetrain.stop();
        }
    }

    private void runPathAfterIntakeStarts() throws InterruptedException {
        // Shoot four balls, pausing 250 milliseconds between shots.
        if (!shootVolley()) return;

        // 6. Turn right 90 degrees while staying in place.
        if (!moveTo(-START_BACKWARD_INCHES, 0.0, FIRST_TURN_RIGHT_DEGREES)) return;

        // 7. Strafe left 3 inches. Facing right, this moves 3 inches forward
        // in the starting field coordinates.
        double positionAfterLeftStrafe =
                -START_BACKWARD_INCHES + STRAFE_LEFT_AFTER_TURN_INCHES;
        if (!moveTo(
                positionAfterLeftStrafe,
                0.0,
                FIRST_TURN_RIGHT_DEGREES)) return;

        // 8. Open the servo gate when ready.
        // gate.open();

        // 9. Drive forward 40 inches while facing right.
        double positionAtGate = positionAfterLeftStrafe;
        double leftPositionAtGate = -DRIVE_FORWARD_TO_GATE_INCHES;
        if (!moveTo(
                positionAtGate,
                leftPositionAtGate,
                FIRST_TURN_RIGHT_DEGREES)) return;

        // 10. Close the servo gate.
        // gate.close();

        // 11. Drive backward 40 inches to return to the previous position.
        double leftPositionAfterBacking =
                leftPositionAtGate + DRIVE_BACK_FROM_GATE_INCHES;
        if (!moveTo(
                positionAfterLeftStrafe,
                leftPositionAfterBacking,
                FIRST_TURN_RIGHT_DEGREES)) return;

        // 12. Turn left 90 degrees to face the starting direction again.
        if (!moveTo(positionAfterLeftStrafe, 0.0, SECOND_TURN_LEFT_DEGREES)) return;

        // 13. Turn the shooter on and shoot four balls with 250 ms between shots.
        if (!shootVolley()) return;

        // 14. Drive backward 98 inches.
        double backwardTarget = positionAfterLeftStrafe - FINAL_BACKWARD_INCHES;
        if (!moveTo(backwardTarget, 0.0, SECOND_TURN_LEFT_DEGREES)) return;

        // 15. Strafe right 40 inches.
        if (!moveTo(
                backwardTarget,
                -FINAL_STRAFE_RIGHT_INCHES,
                SECOND_TURN_LEFT_DEGREES)) return;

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
