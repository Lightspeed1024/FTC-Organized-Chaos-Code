package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.utilities.RobotMath;

@TeleOp
public class MecanumTeleOp extends LinearOpMode {
    private final ElapsedTime loopTimer = new ElapsedTime();

    private static final double NORMAL_SPEED = 0.75;
    private static final double FAST_SPEED = 1.00;
    private static final double SLOW_SPEED = 0.35;
    private static final double DEAD_ZONE = 0.06;
    private static final double SPEED_UP_RATE = 2.75;
    private static final double SLOW_DOWN_RATE = 5.50;
    private static final double TURN_SPEED = 0.80;
    private static final double MOVING_TURN_SPEED = 0.55;
    private static final double STRAFE_TEST_POWER = 0.40;

    private final MecanumDrivetrain.Motor frontLeftMotor =
            MecanumDrivetrain.Motor.FRONT_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor frontRightMotor =
            MecanumDrivetrain.Motor.FRONT_RIGHT_MOTOR;
    private final MecanumDrivetrain.Motor backLeftMotor =
            MecanumDrivetrain.Motor.BACK_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor backRightMotor =
            MecanumDrivetrain.Motor.BACK_RIGHT_MOTOR;

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final Intake intake = new Intake();

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain.init(this, hardwareMap, SLOW_DOWN_RATE, SPEED_UP_RATE);
        intake.init(hardwareMap);

        telemetry.addLine("Robot is ready");
        telemetry.addLine("Left stick: drive and strafe");
        telemetry.addLine("Right stick X: turn");
        telemetry.addLine("Right trigger: boost; left trigger: slow mode");
        telemetry.addLine("Hold left bumper: disable smoothing");
        telemetry.addLine("D-pad left/right: 40% pure strafe test");
        telemetry.addLine("Gamepad 2 triggers: intake");
        telemetry.update();

        waitForStart();

        try {
            if (isStopRequested()) {
                return;
            }

            loopTimer.reset();

            while (opModeIsActive()) {
                double loopTime = Math.min(loopTimer.seconds(), 0.10);
                loopTimer.reset();

                double rawStrafe = gamepad1.left_stick_x;

                double forward = shapeJoystick(-gamepad1.left_stick_y);
                double strafe = shapeJoystick(rawStrafe);
                double turn = shapeJoystick(gamepad1.right_stick_x);

                double slowAmount = Range.clip(gamepad1.left_trigger, 0.0, 1.0);
                double boostAmount = Range.clip(gamepad1.right_trigger, 0.0, 1.0);

                double speedLimit;
                String driveMode;

                if (slowAmount > 0.05) {
                    speedLimit = RobotMath.interpolate(
                            NORMAL_SPEED, SLOW_SPEED, slowAmount);
                    driveMode = "SLOW";
                } else {
                    speedLimit = RobotMath.interpolate(
                            NORMAL_SPEED, FAST_SPEED, boostAmount);
                    driveMode = boostAmount > 0.05 ? "BOOST" : "NORMAL";
                }

                // Reduce turning sensitivity as translation increases.
                double movement = Math.min(1.0, Math.hypot(forward, strafe));
                double turnLimit = RobotMath.interpolate(
                        TURN_SPEED, MOVING_TURN_SPEED, movement);

                forward *= speedLimit;
                strafe *= speedLimit;
                turn *= speedLimit * turnLimit;

                boolean strafeTest = gamepad1.dpad_left || gamepad1.dpad_right;
                boolean smooth = !gamepad1.left_bumper;

                // D-pad bypasses joystick processing and motor smoothing.
                // Hold one direction to test; both directions command zero.
                if (strafeTest) {
                    forward = 0.0;
                    turn = 0.0;
                    strafe = (gamepad1.dpad_right ? STRAFE_TEST_POWER : 0.0)
                            - (gamepad1.dpad_left ? STRAFE_TEST_POWER : 0.0);
                    // Keep the slow-mode limit effective during the test.
                    strafe = Range.clip(strafe, -speedLimit, speedLimit);
                    smooth = false;
                    driveMode = "STRAFE TEST";
                }

                // Compatible with the new MecanumDrivetrain.
                drivetrain.drive(forward, strafe, turn, loopTime, smooth);

                if (gamepad2.right_trigger > 0.05) {
                    intake.spinIntake(gamepad2.right_trigger);
                } else if (gamepad2.left_trigger > 0.05) {
                    intake.spinIntake(-gamepad2.left_trigger);
                } else {
                    intake.spinIntake(0.0);
                }

                telemetry.addData("Drive Mode", driveMode);
                telemetry.addData("Speed Limit", "%.0f%%", speedLimit * 100.0);
                telemetry.addData("Right Trigger", "%.0f%%", boostAmount * 100.0);
                telemetry.addData("Left Trigger", "%.0f%%", slowAmount * 100.0);
                telemetry.addData("Smoothing", smooth ? "ON" : "OFF");
                telemetry.addData("Raw Left Stick X", "%.2f", rawStrafe);
                telemetry.addData("Drive Command",
                        "Forward: %.2f  Strafe: %.2f  Turn: %.2f",
                        forward, strafe, turn);

                 telemetry.addData("Front Powers", "FL: %.2f    FR: %.2f",
                        drivetrain.getPower(frontLeftMotor),
                        drivetrain.getPower(frontRightMotor));
                telemetry.addLine("");
                telemetry.addData("Back Powers", " BL: %.2f    BR: %.2f",
                        drivetrain.getPower(backLeftMotor),
                        drivetrain.getPower(backRightMotor));
                telemetry.addLine("--------------------------------");

                telemetry.addData("Wanted Front Powers", "FL: %.2f    FR: %.2f",
                        drivetrain.getWantedPower(frontLeftMotor),
                        drivetrain.getWantedPower(frontRightMotor));
                telemetry.addLine("");
                telemetry.addData("Wanted Back Powers", " BL: %.2f    BR: %.2f",
                        drivetrain.getWantedPower(backLeftMotor),
                        drivetrain.getWantedPower(backRightMotor));
                telemetry.addLine("--------------------------------");

                telemetry.addData("Front Ticks", "FL: %.0f    FR: %.0f",
                        drivetrain.getCurrentPosition(frontLeftMotor),
                        drivetrain.getCurrentPosition(frontRightMotor));
                telemetry.addLine("");
                telemetry.addData("Back Ticks", " BL: %.0f    BR: %.0f",
                        drivetrain.getCurrentPosition(backLeftMotor),
                        drivetrain.getCurrentPosition(backRightMotor));
                telemetry.addLine("--------------------------------");

                telemetry.addData("Intake Speed", intake.getSpeed());
                telemetry.update();
                idle();
            }
        } finally {
            try {
                intake.spinIntake(0.0);
            } finally {
                drivetrain.drive(0.0, 0.0, 0.0, 0.0, false);
            }
        }
    }

    private double shapeJoystick(double input) {
        double value = RobotMath.fixJoystick(input, DEAD_ZONE);
        return Math.copySign(value * value, value);
    }
}
