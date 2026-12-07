package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrivetrain;

@TeleOp
public class MecanumTeleOp extends LinearOpMode {

    MecanumDrivetrain drivetrain = new MecanumDrivetrain();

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

        while (opModeInInit()) {
            if (gamepad1.a) {
                frontRight.setPower(0.5);
                frontLeft.setPower(0.5);
                backRight.setPower(0.5);
                backLeft.setPower(0.5);
            }
        }

        while (opModeIsActive()) {
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            drivetrain.drive(forward, strafe, turn);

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
