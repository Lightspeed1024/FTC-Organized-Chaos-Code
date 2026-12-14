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
import org.firstinspires.ftc.teamcode.utilities.RobotMath;

@TeleOp
public class MecanumTeleOp extends LinearOpMode {

    MecanumDrivetrain drivetrain = new MecanumDrivetrain();
    Intake intake = new Intake();
    PollenShooter shooter = new PollenShooter();

    private final MecanumDrivetrain.Motor frontLeftMotor = MecanumDrivetrain.Motor.FRONT_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor frontRightMotor = MecanumDrivetrain.Motor.FRONT_RIGHT_MOTOR;
    private final MecanumDrivetrain.Motor backLeftMotor = MecanumDrivetrain.Motor.BACK_LEFT_MOTOR;
    private final MecanumDrivetrain.Motor backRightMotor = MecanumDrivetrain.Motor.BACK_RIGHT_MOTOR;

    boolean isShooterOn = false;
    private static final int SHOOTER_TARGET_RPM = 2400;

    @Override
    public void runOpMode() throws InterruptedException {

        drivetrain.init(this, hardwareMap);
        intake.init(hardwareMap);
        shooter.init(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            drivetrain.drive(forward, strafe, turn);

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
            } else {
                shooter.stop();
            }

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
        }
    }
}
