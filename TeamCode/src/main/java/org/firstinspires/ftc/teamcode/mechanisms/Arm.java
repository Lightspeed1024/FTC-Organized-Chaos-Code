package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Controls the arm servo. Angles are commanded targets, not sensor readings. */
public class Arm {
    private static final String SERVO_NAME = "arm";
    private static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;
    private static final double DEGREES_PER_SECOND = 45.0;

    // The original starting angle is -90 degrees on the arm scale.
    private static final double START_DEGREES = -90.0;
    private static final double FORWARD_DEGREES = -220.0;

    // Example positions: adjust for your actual arm and servo.
    // This assumes 270 degrees of servo travel.
    private static final double POSITION_AT_START = 0.65;
    private static final double POSITION_FORWARD = POSITION_AT_START - 130.0 / 270.0;

    private Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private double angle = START_DEGREES;
    private double targetAngle = START_DEGREES;
    private boolean hasTarget = false;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
    }

    /** Reset the software reference without sending a servo position. */
    public void start() {
        angle = START_DEGREES;
        targetAngle = START_DEGREES;
        hasTarget = false;
        timer.reset();
    }

    public void setTargetDegrees(double degrees) {
        targetAngle = Range.clip(degrees, FORWARD_DEGREES, START_DEGREES);
        hasTarget = true;
    }

    public void setServoAngle(double degrees) {
        setTargetDegrees(degrees);
    }

    /** No servo command is sent until a target is requested. */
    public void update() {
        double dt = Math.min(timer.seconds(), 0.05);
        timer.reset();
        if (!hasTarget) return;

        double step = DEGREES_PER_SECOND * dt;
        angle += Range.clip(targetAngle - angle, -step, step);
        double fraction = (angle - START_DEGREES) / (FORWARD_DEGREES - START_DEGREES);
        double position = POSITION_AT_START + fraction * (POSITION_FORWARD - POSITION_AT_START);
        servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    public double getCommandedDegrees() {
        return angle;
    }

    public double getTargetDegrees() {
        return targetAngle;
    }

    public double getTargetServoAngle() {
        return targetAngle;
    }
}
