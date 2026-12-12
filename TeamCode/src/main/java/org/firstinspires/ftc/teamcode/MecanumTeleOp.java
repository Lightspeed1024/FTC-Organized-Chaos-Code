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

    boolean isShooterOn = false;
    private static final int SHOOTER_TARGET_RPM = 2400;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "backLeftMotor");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "backRightMotor");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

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

            if (gamepad2.aWasPressed()) {
                isShooterOn = !isShooterOn;
            }

            if (isShooterOn) {
                shooter.setRPM(SHOOTER_TARGET_RPM);
            } else {
                shooter.stop();
            }

            telemetry.addData("Front Left Encoder", frontLeft.getCurrentPosition());
            telemetry.addData("Front Right Encoder", frontRight.getCurrentPosition());
            telemetry.addData("Back Left Encoder", backLeft.getCurrentPosition());
            telemetry.addData("Back Right Encoder", backRight.getCurrentPosition());
            telemetry.addLine();
            telemetry.addData("Front Left Velocity", "%.1f ticks/s", frontLeft.getVelocity());
            telemetry.addData("Front Right Velocity", "%.1f ticks/s", frontRight.getVelocity());
            telemetry.addData("Back Left Velocity", "%.1f ticks/s", backLeft.getVelocity());
            telemetry.addData("Back Right Velocity", "%.1f ticks/s", backRight.getVelocity());
            telemetry.addLine();
            telemetry.addData("Front Left Power", "%.2f", frontLeft.getPower());
            telemetry.addData("Front Right Power", "%.2f", frontRight.getPower());
            telemetry.addData("Back Left Power", "%.2f", backLeft.getPower());
            telemetry.addData("Back Right Power", "%.2f", backRight.getPower());
            telemetry.update();
        }
    }
}
