package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;

@Disabled
@Autonomous(name = "Odometry Movement Test")
public class OdometryMovementTest extends LinearOpMode {
    private static final double DRIVE_POWER = 0.25;
    private static final double TURN_POWER = 0.20;
    private static final double MOVE_TIMEOUT_SECONDS = 10.0;

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final Pinpoint pinpoint = new Pinpoint();

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain.init(this, hardwareMap);
        pinpoint.init(hardwareMap);

        telemetry.addLine("Odometry test ready");
        telemetry.addLine("Keep the robot still until you press Start");
        telemetry.update();
        waitForStart();

        if (!opModeIsActive()) {
            drivetrain.stop();
            return;
        }

        // Drive forward 12 inches, then return to the starting point.
        moveTo("Forward", 12.0, 0.0, 0.0);
        moveTo("Return forward", 0.0, 0.0, 0.0);

        // Strafe right 12 inches, then return sideways to the start.
        moveTo("Strafe right", 0.0, 12.0, 0.0);
        moveTo("Return sideways", 0.0, 0.0, 0.0);

        // The drivetrain and Pinpoint use counterclockwise-positive headings.
        // A clockwise turn is therefore -90 degrees.
        turnToHeading("Turn clockwise", -90.0);
        turnToHeading("Turn back", 0.0);

        drivetrain.stop();
        telemetry.addLine("Test complete");
        telemetry.update();
    }

    private void moveTo(
            String moveName,
            double forwardInches,
            double rightInches,
            double headingDegrees) {
        if (!opModeIsActive()) {
            return;
        }

        telemetry.addData("Starting move", moveName);
        telemetry.update();

        // The drivetrain method uses left-positive coordinates; convert our
        // right-positive test distance before passing it in.
        boolean reached = drivetrain.driveToPosition(
                pinpoint,
                forwardInches,
                -rightInches,
                headingDegrees,
                DRIVE_POWER,
                TURN_POWER,
                MOVE_TIMEOUT_SECONDS);

        if (opModeIsActive()) {
            telemetry.addData("Move result", reached ? "Reached: " + moveName : "Timed out: " + moveName);
            if (!reached) {
                telemetry.addLine("Check Pinpoint readings after the test.");
            }
            telemetry.addLine("Continuing to the next move.");
            telemetry.update();
            sleep(1000);
        }
    }

    private void turnToHeading(String moveName, double targetHeadingDegrees) {
        if (!opModeIsActive()) {
            return;
        }

        final double headingTolerance = 3.0;
        final double headingGain = 0.015;
        final double minimumTurnPower = 0.10;
        ElapsedTime turnTimer = new ElapsedTime();
        boolean reached = false;

        telemetry.addData("Starting move", moveName);
        telemetry.update();
        turnTimer.reset();

        while (opModeIsActive() && turnTimer.seconds() < MOVE_TIMEOUT_SECONDS) {
            pinpoint.update();
            double currentHeading = pinpoint.getHeadingDegrees();
            double headingError = targetHeadingDegrees - currentHeading;
            while (headingError > 180.0) headingError -= 360.0;
            while (headingError < -180.0) headingError += 360.0;

            if (Math.abs(headingError) <= headingTolerance) {
                reached = true;
                break;
            }

            double turnPower = Range.clip(
                    headingError * headingGain,
                    -TURN_POWER,
                    TURN_POWER);
            if (Math.abs(turnPower) < minimumTurnPower) {
                turnPower = Math.copySign(minimumTurnPower, headingError);
            }

            // Zero forward and strafe means this command only turns.
            drivetrain.drive(0.0, 0.0, turnPower);

            telemetry.addData("Target Heading", "%.1f deg", targetHeadingDegrees);
            telemetry.addData("Current Heading", "%.1f deg", currentHeading);
            telemetry.addData("Heading Error", "%.1f deg", headingError);
            telemetry.update();
            idle();
        }

        drivetrain.stop();

        if (opModeIsActive()) {
            telemetry.addData(
                    "Move result",
                    reached ? "Reached: " + moveName : "Timed out: " + moveName);
            telemetry.addLine("Continuing to the next move.");
            telemetry.update();
            sleep(1000);
        }
    }
}
