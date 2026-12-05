package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MecanumDrivetrain extends Drivetrain{
    private DcMotorEx frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private IMU imu;

    private Telemetry telemetry;
    private LinearOpMode opMode;
    public enum Motor {FRONT_LEFT_MOTOR, FRONT_RIGHT_MOTOR, BACK_LEFT_MOTOR, BACK_RIGHT_MOTOR}

    private static final double COUNTS_PER_MOTOR_REV = 28; // REV HD Hex Motor
    private static final double DRIVE_GEAR_REDUCTION = 20; // 20:1 UltraPlanetary Gearbox
    private static final double WHEEL_DIAMETER_INCHES = 2.95276; // REV 75mm Mecanum Wheels
    private static final double WHEEL_DIAMETER_MILLIMETERS = 75;
    private static final double TRACK_WIDTH_INCHES = 15.9;
    private static final double TRACK_WIDTH_MILLIMETERS = 404;
    // The robot previously turned about 45 degrees when commanded to turn 90.
    private static final double TURN_DISTANCE_MULTIPLIER = 1;
    private static final double TURN_CIRCUMFERENCE_MILLIMETERS = Math.PI * TRACK_WIDTH_MILLIMETERS;
    private static final double TURN_CIRCUMFERENCE_INCHES = Math.PI * TRACK_WIDTH_INCHES;
    private static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION)
                    / (WHEEL_DIAMETER_INCHES * Math.PI);
    private static final double COUNTS_PER_MILLIMETER =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION)
                    / (WHEEL_DIAMETER_MILLIMETERS * Math.PI);
    private final ElapsedTime runtime = new ElapsedTime();

    private double frontLeftPower = 0.0;
    private double backLeftPower = 0.0;
    private double frontRightPower = 0.0;
    private double backRightPower = 0.0;
    private double speedUpRate;
    private double slowDownRate;
    private double wantedFrontLeftPower;
    private double wantedBackLeftPower;
    private double wantedFrontRightPower;
    private double wantedBackRightPower;


    /**
     * The initializer for the MecanumDrivetrain class.
     * NEEDS TO BE CALLED EVERY TIME THIS CLASS IS INSTANTIATED.
     * @param opMode Pass in "this". It will provide the OpMode functionalities to this class.
     * @param hwMap Pass in "hardwareMap". This will give the class access to the motor configurations on the Control Hub.
     */
    public void init(LinearOpMode opMode, HardwareMap hwMap, double slowDownRate, double speedUpRate) {
        this.opMode = opMode;
        this.telemetry = opMode.telemetry;
        this.slowDownRate = slowDownRate;
        this.speedUpRate = speedUpRate;

        frontLeftMotor = hwMap.get(DcMotorEx.class, "frontLeftMotor");
        backLeftMotor = hwMap.get(DcMotorEx.class, "backLeftMotor");
        frontRightMotor = hwMap.get(DcMotorEx.class, "frontRightMotor");
        backRightMotor = hwMap.get(DcMotorEx.class, "backRightMotor");

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        resetEncoders();

        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT
        );
        imu.initialize(new IMU.Parameters(RevOrientation));

    }

    /**
     * A robot-relative drive method. The movements are made relative to the robot's POV. This method sets the powers for the motors to move at.
     * @param forward The power at which to drive forward, typically given by the left stick y-axis on the gamepad.
     * @param strafe The power to move sideways, typically the x-axis of the left stick.
     * @param turn The power to rotate, typically the x-axis of the right stick.
     */
    public void drive(double forward, double strafe, double turn, double loopTime, boolean smooth) {
        wantedFrontLeftPower = forward + strafe + turn;
        wantedBackLeftPower = forward - strafe + turn;
        wantedFrontRightPower = forward - strafe - turn;
        wantedBackRightPower = forward + strafe - turn;

        double highestPower = 1.0;

        highestPower = Math.max(highestPower, Math.abs(wantedFrontLeftPower));
        highestPower = Math.max(highestPower, Math.abs(wantedBackLeftPower));
        highestPower = Math.max(highestPower, Math.abs(wantedFrontRightPower));
        highestPower = Math.max(highestPower, Math.abs(wantedBackRightPower));

        wantedFrontLeftPower /= highestPower;
        wantedBackLeftPower /= highestPower;
        wantedFrontRightPower /= highestPower;
        wantedBackRightPower /= highestPower;

        double fl, bl, fr, br;

        if (smooth) {
            fl = smoothPower(frontLeftPower, wantedFrontLeftPower, slowDownRate, speedUpRate, loopTime);
            bl = smoothPower(backLeftPower, wantedBackLeftPower, slowDownRate, speedUpRate, loopTime);
            fr = smoothPower(frontRightPower, wantedFrontRightPower, slowDownRate, speedUpRate, loopTime);
            br = smoothPower(backRightPower, wantedBackRightPower, slowDownRate, speedUpRate, loopTime);
        }
        else {
            fl = wantedFrontLeftPower;
            bl = wantedBackLeftPower;
            fr = wantedFrontRightPower;
            br = wantedBackRightPower;
        }

        setMotorPowers(fl, bl, fr, br);
    }

    /**
     * An autonomous function to drive the robot a certain distance forward, sideways, and rotating.
     * @param speed The speed to drive at.
     * @param forward The distance in inches to drive forward.
     * @param strafe The distance in inches to move sideways: positive is right, negative is left.
     * @param turnDegrees The degrees to turn the robot: positive is clockwise, negative is counter-clockwise.
     * @param timeoutSeconds The time in seconds after which to stop movement, even if the action is unfinished.
     * @deprecated driveInches is going to get PHASED OUT in favor of driving in millimeters for more precision and compatibility with PedroPathing.
     * Use {@link #driveMillimeters} instead.
     */
    @Deprecated
    public void driveInches(double speed, double forward, double strafe, double turnDegrees, double timeoutSeconds) {
        if (!opMode.opModeIsActive()) {
            return;
        }

        double drivePower = Range.clip(Math.abs(speed), 0.0, 1.0);

        if (drivePower == 0.0 || timeoutSeconds <= 0.0) {
            stop();
            return;
        }

        int forwardTicks = inchesToTicks(forward);
        int strafeTicks = inchesToTicks(strafe);
        double turnInches = (turnDegrees / 360.0) * TURN_CIRCUMFERENCE_INCHES;
        int turnTicks = inchesToTicks(turnInches);

        int frontLeftTarget = frontLeftMotor.getCurrentPosition() + forwardTicks + strafeTicks + turnTicks;
        int frontRightTarget = frontRightMotor.getCurrentPosition() + forwardTicks - strafeTicks - turnTicks;
        int backLeftTarget = backLeftMotor.getCurrentPosition() + forwardTicks - strafeTicks + turnTicks;
        int backRightTarget = backRightMotor.getCurrentPosition() + forwardTicks + strafeTicks - turnTicks;

        frontLeftMotor.setTargetPosition(frontLeftTarget);
        frontRightMotor.setTargetPosition(frontRightTarget);
        backLeftMotor.setTargetPosition(backLeftTarget);
        backRightMotor.setTargetPosition(backRightTarget);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        runtime.reset();

        try {
            setMotorPowers(drivePower, drivePower, drivePower, drivePower);

            // Wait until all motors finish, time runs out, or the OpMode stops.
            while (opMode.opModeIsActive()
                    && runtime.seconds() < timeoutSeconds
                    && isDriving()) {

                telemetry.addData("Front Powers",
                        "FL: %.2f    FR: %.2f",
                        frontLeftPower,
                        frontRightPower);
                telemetry.addLine("");
                telemetry.addData("Back Powers",
                        " BL: %.2f    BR: %.2f", // DO NOT REMOVE THE SPACE IN FRONT OF BL, AS IT IS INTENDED TO ALIGN NUMBERS.
                        backLeftPower,
                        backRightPower);
                telemetry.addLine("--------------------------------");
                telemetry.addData("Front Targets",
                        "FL: %d    FR: %d",
                        frontLeftTarget,
                        frontRightTarget);
                telemetry.addData(
                        "Back Targets",
                        " BL: %d    BR: %d", // DO NOT REMOVE THE SPACE IN FRONT OF BL, AS IT IS INTENDED TO ALIGN NUMBERS.
                        backLeftTarget,
                        backRightTarget);
                telemetry.addData(
                        "Time",
                        "%.1f / %.1f seconds",
                        runtime.seconds(),
                        timeoutSeconds);
                telemetry.update();
                opMode.idle();
            }
        } finally {
            stop();
            backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }
    
    public void driveMillimeters(double power, double forward, double strafe, double turnDegrees, double timeoutSeconds) {
        if (!opMode.opModeIsActive()) {
            return;
        }

         double drivePower = Range.clip(Math.abs(power), 0.0, 1.0);

        if (drivePower == 0.0 || timeoutSeconds <= 0.0) {
            stop();
            return;
        }

        int forwardTicks = millimetersToTicks(forward);
        int strafeTicks = millimetersToTicks(strafe);
        double turnMillimeters = (turnDegrees / 360.0) * TURN_CIRCUMFERENCE_MILLIMETERS;
        int turnTicks = millimetersToTicks(turnMillimeters);

        int frontLeftTarget = frontLeftMotor.getCurrentPosition() + forwardTicks + strafeTicks + turnTicks;
        int frontRightTarget = frontRightMotor.getCurrentPosition() + forwardTicks - strafeTicks - turnTicks;
        int backLeftTarget = backLeftMotor.getCurrentPosition() + forwardTicks - strafeTicks + turnTicks;
        int backRightTarget = backRightMotor.getCurrentPosition() + forwardTicks + strafeTicks - turnTicks;

        frontLeftMotor.setTargetPosition(frontLeftTarget);
        frontRightMotor.setTargetPosition(frontRightTarget);
        backLeftMotor.setTargetPosition(backLeftTarget);
        backRightMotor.setTargetPosition(backRightTarget);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        backRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        runtime.reset();

        try {
            setMotorPowers(drivePower, drivePower, drivePower, drivePower);

            // Wait until all motors finish, time runs out, or the OpMode stops.
            while (opMode.opModeIsActive()
                    && runtime.seconds() < timeoutSeconds
                    && isDriving()) {

                telemetry.addData("Front Powers",
                        "FL: %.2f    FR: %.2f",
                        frontLeftPower,
                        frontRightPower);
                telemetry.addLine("");
                telemetry.addData("Back Powers",
                        " BL: %.2f    BR: %.2f", // DO NOT REMOVE THE SPACE IN FRONT OF BL, AS IT IS INTENDED TO ALIGN NUMBERS.
                        backLeftPower,
                        backRightPower);
                telemetry.addLine("--------------------------------");
                telemetry.addData("Front Targets",
                        "FL: %d    FR: %d",
                        frontLeftTarget,
                        frontRightTarget);
                telemetry.addData(
                        "Back Targets",
                        " BL: %d    BR: %d", // DO NOT REMOVE THE SPACE IN FRONT OF BL, AS IT IS INTENDED TO ALIGN NUMBERS.
                        backLeftTarget,
                        backRightTarget);
                telemetry.addData(
                        "Time",
                        "%.1f / %.1f seconds",
                        runtime.seconds(),
                        timeoutSeconds);
                telemetry.update();
                opMode.idle();
            }
         } finally {
            stop();
            backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    /**
     * Uses Pinpoint feedback to drive to a position measured from the pose
     * recorded when Odometry was initialized. Positive right is robot-right
     * from the starting direction. Positive heading turns clockwise.
     *
     * @return true if the robot reached the target before the timeout.
     */
    public boolean driveToPosition(
            Pinpoint pinpoint,
            double targetForwardInches,
            double targetRightInches,
            double targetHeadingDegrees,
            double maxDrivePower,
            double maxTurnPower,
            double timeoutSeconds) {

        double driveLimit = Range.clip(Math.abs(maxDrivePower), 0.0, 1.0);
        double turnLimit = Range.clip(Math.abs(maxTurnPower), 0.0, 1.0);
        if (!opMode.opModeIsActive()
                || driveLimit == 0.0
                || turnLimit == 0.0
                || timeoutSeconds <= 0.0) {
            stop();
            return false;
        }

        final double positionTolerance = 1.0; // inches
        final double headingTolerance = 3.0; // degrees
        final double minimumDrivePower = Math.min(0.10, driveLimit);
        final double minimumTurnPower = Math.min(0.10, turnLimit);
        final double positionGain = 0.07; // power per inch of position error
        final double headingGain = 0.015; // power per degree of heading error

         boolean reachedTarget = false;
        runtime.reset();

        try {
            while (opMode.opModeIsActive() && runtime.seconds() < timeoutSeconds) {
                pinpoint.update();

                double xError = targetForwardInches - pinpoint.getXInches();
                // Pinpoint Y is positive to the robot's left; this method uses right-positive.
                double rightError = targetRightInches + pinpoint.getYInches();
                double distanceError = Math.hypot(xError, rightError);

                double headingError = targetHeadingDegrees - pinpoint.getHeadingDegrees();
                while (headingError > 180.0) headingError -= 360.0;
                while (headingError < -180.0) headingError += 360.0;

                if (distanceError <= positionTolerance
                        && Math.abs(headingError) <= headingTolerance) {
                    reachedTarget = true;
                    break;
                }

                double fieldForward = 0.0;
                double fieldRight = 0.0;
                if (distanceError > positionTolerance) {
                    double movePower = Range.clip(
                            distanceError * positionGain,
                            minimumDrivePower,
                            driveLimit);
                    fieldForward = movePower * xError / distanceError;
                    fieldRight = movePower * rightError / distanceError;
                }

                 double turnPower = 0.0;
                if (Math.abs(headingError) > headingTolerance) {
                    turnPower = Range.clip(
                            headingError * headingGain,
                            -turnLimit,
                            turnLimit);
                    if (Math.abs(turnPower) < minimumTurnPower) {
                        turnPower = Math.copySign(minimumTurnPower, headingError);
                    }
                }

                driveFieldRelative(
                        fieldForward,
                        fieldRight,
                        turnPower,
                        pinpoint.getHeadingRadians(),
                        0.02,
                        true);

                telemetry.addData(
                        "Target Fwd / Right",
                        "%.1f / %.1f in",
                        targetForwardInches,
                        targetRightInches);
                telemetry.addData(
                        "Current Fwd / Right",
                        "%.1f / %.1f in",
                        pinpoint.getXInches(),
                        -pinpoint.getYInches());
                telemetry.addData(
                        "Position Error", "%.1f in", distanceError);
                telemetry.addData(
                        "Heading Error", "%.1f deg", headingError);
                telemetry.update();
                opMode.idle();
            }
        } finally {
            stop();
        }

        return reachedTarget;
    }

    /**
     * Turns using the calibrated encoder distance. Positive degrees turn
     * clockwise; negative degrees turn counterclockwise.
     */
    public void turnDegrees(double speed, double degrees, double timeoutSeconds) {
        driveMillimeters(speed, 0.0, 0.0, degrees, timeoutSeconds);
    }

     public boolean isDriving() {
        return frontLeftMotor.isBusy()
                || frontRightMotor.isBusy()
                || backLeftMotor.isBusy()
                || backRightMotor.isBusy();
    }

    public void resetEncoders() {
        stop();
        setAllModes(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setAllModes(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setAllModes(DcMotor.RunMode mode) {
        frontLeftMotor.setMode(mode);
        frontRightMotor.setMode(mode);
        backLeftMotor.setMode(mode);
        backRightMotor.setMode(mode);
    }

    private void setMotorPowers(double fl, double bl, double fr, double br) {
        frontLeftMotor.setPower(fl);
        backLeftMotor.setPower(bl);
        frontRightMotor.setPower(fr);
        backRightMotor.setPower(br);

        frontLeftPower = fl;
        backLeftPower = bl;
        frontRightPower = fr;
        backRightPower = br;
    }

     /**
     * Drives using the driver's field direction, corrected by the robot heading.
     * Pinpoint heading is positive clockwise.
     */
    public void driveFieldRelative(
            double fieldForward,
            double fieldStrafe,
            double turn,
            double headingRadians,
            double loopTime,
            boolean smooth) {

        double robotForward =
                fieldForward * Math.cos(headingRadians)
                        + fieldStrafe * Math.sin(headingRadians);
        double robotStrafe =
                -fieldForward * Math.sin(headingRadians)
                        + fieldStrafe * Math.cos(headingRadians);

        drive(robotForward, robotStrafe, turn, loopTime, smooth);
    }

    public double getYaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

     public double getCurrentPosition(Motor motor) {
        switch (motor) {
            case FRONT_LEFT_MOTOR: return frontLeftMotor.getCurrentPosition();
            case FRONT_RIGHT_MOTOR: return frontRightMotor.getCurrentPosition();
            case BACK_LEFT_MOTOR: return backLeftMotor.getCurrentPosition();
            case BACK_RIGHT_MOTOR: return backRightMotor.getCurrentPosition();
            default: return 0.0;
        }
    }

    public double getPower(Motor motor) {
        switch (motor) {
            case FRONT_LEFT_MOTOR: return frontLeftPower;
            case FRONT_RIGHT_MOTOR: return frontRightPower;
            case BACK_LEFT_MOTOR: return backLeftPower;
            case BACK_RIGHT_MOTOR: return backRightPower;
            default: return 0;
        }
    }

    public double getWantedPower(Motor motor) {
        switch (motor) {
            case FRONT_LEFT_MOTOR: return wantedFrontLeftPower;
            case FRONT_RIGHT_MOTOR: return wantedFrontRightPower;
            case BACK_LEFT_MOTOR: return wantedBackLeftPower;
            case BACK_RIGHT_MOTOR: return wantedBackRightPower;
            default: return 0;
        }
    }

    public void stop() {
        setMotorPowers(0, 0, 0, 0);
    }

    /**
     * Converts a distance in inches into motor encoder ticks.
     */
    private int inchesToTicks(double inches) {
        return (int) Math.round(inches * COUNTS_PER_INCH);
    }

    private int millimetersToTicks(double millimeters) {
        return (int) Math.round(millimeters * COUNTS_PER_MILLIMETER);
    }
}
