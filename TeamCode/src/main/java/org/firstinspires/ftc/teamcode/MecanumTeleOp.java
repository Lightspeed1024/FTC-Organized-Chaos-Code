package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.mechanisms.PollenShooter;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Pinpoint;
import org.firstinspires.ftc.teamcode.utilities.RobotMath;

@TeleOp(name = "Mecanum TeleOp with Odometry")
public class MecanumTeleOp extends LinearOpMode {

    MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    Intake intake = new Intake();
    PollenShooter shooter = new PollenShooter();
    private final Pinpoint pinpoint = new Pinpoint();

    private final MecanumDrivetrain.Motor frontLeftMotor =
            MecanumDrivetrain.Motor.FRONT_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor frontRightMotor =
            MecanumDrivetrain.Motor.FRONT_RIGHT_MOTOR;
    private final MecanumDrivetrain.Motor backLeftMotor =
            MecanumDrivetrain.Motor.BACK_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor backRightMotor =
            MecanumDrivetrain.Motor.BACK_RIGHT_MOTOR;

    boolean isShooterOn = false;
    private static final int SHOOTER_TARGET_RPM = 2400;

    @Override
    public void runOpMode() throws InterruptedException {

        drivetrain.init(this, hardwareMap);
        pinpoint.init(hardwareMap);
        intake.init(hardwareMap);
        shooter.init(hardwareMap);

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
//
//            if (gamepad2.aWasPressed()) {
//                isShooterOn = !isShooterOn;
//            }
//
//            if (isShooterOn) {
//                shooter.setRPM(SHOOTER_TARGET_RPM);
//            } else {
//                shooter.stop();
//            }

            if (gamepad2.a) {
                shooter.setRPM(SHOOTER_TARGET_RPM);
            } else if (gamepad2.dpad_down){
                shooter.setRPM(-1000);
            } else {
                shooter.stop();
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
            telemetry.addData("Front Left Encoder", drivetrain.getCurrentPosition(frontLeftMotor));
            telemetry.addData("Front Right Encoder", drivetrain.getCurrentPosition(frontRightMotor));
            telemetry.addData("Back Left Encoder", drivetrain.getCurrentPosition(backLeftMotor));
            telemetry.addData("Back Right Encoder", drivetrain.getCurrentPosition(backRightMotor));
            telemetry.addLine();
            telemetry.addData("Front Left Velocity", "%.1f ticks/s", drivetrain.getVelocity(frontLeftMotor));
            telemetry.addData("Front Right Velocity", "%.1f ticks/s", drivetrain.getVelocity(frontRightMotor));
            telemetry.addData("Back Left Velocity", "%.1f ticks/s", drivetrain.getVelocity(backLeftMotor));
            telemetry.addData("Back Right Velocity", "%.1f ticks/s", drivetrain.getVelocity(backRightMotor));
            telemetry.addLine();
            telemetry.addData("Front Left Power", "%.2f", drivetrain.getPower(frontLeftMotor));
            telemetry.addData("Front Right Power", "%.2f", drivetrain.getPower(frontRightMotor));
            telemetry.addData("Back Left Power", "%.2f", drivetrain.getPower(backLeftMotor));
            telemetry.addData("Back Right Power", "%.2f", drivetrain.getPower(backRightMotor));
            telemetry.update();
            idle();
        }
    }
}
