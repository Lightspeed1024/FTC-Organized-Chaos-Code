package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous
public class StrafeRight extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "backLeftMotor");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "backRightMotor");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        while (opModeInInit()) {
            telemetry.addData("Front Left Encoder", frontLeft.getCurrentPosition());
            telemetry.addData("Front Right Encoder", frontRight.getCurrentPosition());
            telemetry.addData("Back Left Encoder", backLeft.getCurrentPosition());
            telemetry.addData("Back Right Encoder", backRight.getCurrentPosition());
            telemetry.update();
        }
        while (opModeIsActive()) {
            frontLeft.setPower(0.5);
            frontRight.setPower(-0.5);
            backLeft.setPower(-0.5);
            backRight.setPower(0.5);

            telemetry.addData("Front Left Encoder", frontLeft.getCurrentPosition());
            telemetry.addData("Front Right Encoder", frontRight.getCurrentPosition());
            telemetry.addData("Back Left Encoder", backLeft.getCurrentPosition());
            telemetry.addData("Back Right Encoder", backRight.getCurrentPosition());
            telemetry.addLine();
            telemetry.addData("Front Left Velocity", "%.1f ticks/s", frontLeft.getVelocity());
            telemetry.addData("Front Right Velocity", "%.1f ticks/s", frontRight.getVelocity());
            telemetry.addData("Back Left Velocity", "%.1f ticks/s", backLeft.getVelocity());
            telemetry.addData("Back Right Velocity", "%.1f ticks/s", backRight.getVelocity());
            telemetry.update();
        }
    }
}
