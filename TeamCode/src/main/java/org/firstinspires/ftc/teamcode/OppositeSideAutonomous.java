package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;
import org.firstinspires.ftc.teamcode.utilities.AutonomousActions;

@Autonomous
public class OppositeSideAutonomous extends LinearOpMode {
    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final Pinpoint pinpoint = new Pinpoint();
    private final Intake intake = new Intake();
    private final PollenShooter shooter = new PollenShooter();

    private final AutonomousActions actions = new AutonomousActions();

    private static final double DRIVE_POWER = 0.8;
    private static final double TURN_POWER = 0.8;
    private static final double START_BACK_FROM_WALL_INCHES = -5.0;
    private static final double STRAFE_RIGHT_INCHES = 48.0;
    private static final double FORWARD_BEFORE_INTAKING_INCHES = 5.0;
    private static final double BACKWARD_AFTER_INTAKING_INCHES = 4.0;
    private static final double BACKWARD_INCHES = 80.0;
    private static final double FINAL_STRAFE_RIGHT_INCHES = 60.0;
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

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain.init(this, hardwareMap);
        pinpoint.init(hardwareMap);
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
        actions.init(this, drivetrain, intake, shooter, pinpoint);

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

        // wait for hive to tip
        sleep(15000);

        // Spin up the shooter before starting the intake, so the first ball
        // does not reach the shooter before the flywheel is ready.
        shooter.setRPM(SHOOTER_TARGET_RPM);
        if (!actions.waitForShooterReady()) {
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
        actions.moveTo(START_BACK_FROM_WALL_INCHES, 0.0, 0.0, 3);
        // 1. Shoot up to four game pieces.
        actions.shootVolley();

        actions.moveTo(-9, 0, 0, 3);
        // park
        actions.moveTo(-18, 48, 0, 5);

        telemetry.addLine("Path complete");
        telemetry.update();
        sleep(1000);
    }
}
