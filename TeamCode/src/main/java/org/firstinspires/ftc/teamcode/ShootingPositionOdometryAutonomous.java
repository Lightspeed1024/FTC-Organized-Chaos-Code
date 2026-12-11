package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;

@Autonomous(name = "Shooting Position Autonomous (Odometry)")
public class ShootingPositionOdometryAutonomous extends LinearOpMode {
    private static final double DRIVE_POWER = 0.45;
    private static final double TURN_POWER = 0.30;
    private static final double DRIVE_DISTANCE_INCHES = 24.0;
    private static final double LEFT_TURN_DEGREES = 90.0;
    private static final double MOVE_TIMEOUT_SECONDS = 10.0;

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final Pinpoint pinpoint = new Pinpoint();

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain.init(this, hardwareMap);
        pinpoint.init(hardwareMap);

        telemetry.addLine("Shooting position autonomous ready");
        telemetry.addLine("Keep the robot still until you press Start");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            drivetrain.stop();
            return;
        }

        // SHOOT HERE: shooting is not programmed yet.

        // Turn left 90 degrees in place.
        if (!moveTo(0.0, 0.0, LEFT_TURN_DEGREES)) return;

        // Drive straight ahead 24 inches while facing left.
        // The drivetrain's field coordinates use positive values for left.
        if (!moveTo(0.0, DRIVE_DISTANCE_INCHES, LEFT_TURN_DEGREES)) return;

        // INTAKE HERE: intake is not programmed yet.

        // Drive backward 24 inches along the same path to the turning spot.
        if (!moveTo(0.0, 0.0, LEFT_TURN_DEGREES)) return;

        // Turn right 90 degrees to face the starting direction again.
        if (!moveTo(0.0, 0.0, 0.0)) return;

        // SHOOT AGAIN HERE: shooting is not programmed yet.

        drivetrain.stop();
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
}
