package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;
import org.firstinspires.ftc.teamcode.utilities.RobotMath;

@TeleOp(name = "Mecanum TeleOp with Odometry")
public class MecanumTeleOp extends LinearOpMode {

    private final MecanumDrivetrain.Motor frontLeftMotor =
            MecanumDrivetrain.Motor.FRONT_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor frontRightMotor =
            MecanumDrivetrain.Motor.FRONT_RIGHT_MOTOR;
    private final MecanumDrivetrain.Motor backLeftMotor =
            MecanumDrivetrain.Motor.BACK_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor backRightMotor =
            MecanumDrivetrain.Motor.BACK_RIGHT_MOTOR;

    private final MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    private final Pinpoint pinpoint = new Pinpoint();
    private final Intake intake = new Intake();

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain.init(this, hardwareMap);
        pinpoint.init(hardwareMap);
        intake.init(hardwareMap);

        telemetry.addLine("Robot is ready");
        telemetry.addLine("Left stick: drive and strafe");
        telemetry.addLine("Right stick X: turn");
        telemetry.addLine("Right trigger: boost");
        telemetry.addLine("Left trigger: slow mode");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double forward = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x; // New coordinates means left-positive
            double turn = -gamepad1.right_stick_x; // New coordinates means counter-clockwise positive

            drivetrain.drive(forward, strafe, turn);

            pinpoint.update();

            if (gamepad2.right_trigger > 0.05) {
                intake.spinIntake(gamepad2.right_trigger);
            } else if (gamepad2.left_trigger > 0.05) {
                intake.spinIntake(-gamepad2.left_trigger);
            } else {
                intake.spinIntake(0.0);
            }

            telemetry.addData(
                    "Drive Command",
                    "Forward: %.2f  Strafe: %.2f  Turn: %.2f",
                    forward, strafe, turn);
            telemetry.addData(
                    "Odo X", "%.1f in", pinpoint.getXInches());
            telemetry.addData(
                    "Odo Y", "%.1f in", pinpoint.getYInches());
            telemetry.addData(
                    "Odo Heading", "%.1f deg", pinpoint.getHeadingDegrees());
            telemetry.addData("Front Powers",
                    "FL: %.2f    FR: %.2f",
                    drivetrain.getPower(frontLeftMotor),
                    drivetrain.getPower(frontRightMotor));
            telemetry.addLine("");
            telemetry.addData("Back Powers",
                    " BL: %.2f    BR: %.2f", // DO NOT REMOVE THE SPACE IN FRONT OF BL, AS IT IS INTENDED TO ALIGN NUMBERS.
                    drivetrain.getPower(backLeftMotor),
                    drivetrain.getPower(backRightMotor));
            telemetry.addLine("--------------------------------");
            telemetry.addData("Front Ticks",
                    "FL: %.2f    FR: %.2f",
                    drivetrain.getCurrentPosition(frontLeftMotor),
                    drivetrain.getCurrentPosition(frontRightMotor));
            telemetry.addLine("");
            telemetry.addData("Back Ticks",
                    " BL: %.2f    BR: %.2f", // DO NOT REMOVE THE SPACE IN FRONT OF BL, AS IT IS INTENDED TO ALIGN NUMBERS.
                    drivetrain.getCurrentPosition(backLeftMotor),
                    drivetrain.getCurrentPosition(backRightMotor));
            telemetry.addLine("--------------------------------");

            telemetry.addData("Intake Speed", intake.getSpeed());
            telemetry.update();
            idle();
        }
    }
}
