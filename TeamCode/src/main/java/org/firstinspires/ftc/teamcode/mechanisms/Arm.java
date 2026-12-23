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

    // Example servo positions: adjust these for your actual arm.
    // The example moves toward a lower servo position for negative angles.
    private static final double POSITION_AT_0 = 0.65;
    private static final double POSITION_AT_NEG_130 = 0.65 - 130.0 / 270.0;

    private Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private double angle = 0.0;
    private double targetAngle = 0.0;
    private boolean hasTarget = false;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
    }

    /** Reset the software reference without sending a servo position. */
    public void start() {
        angle = 0.0;
        targetAngle = 0.0;
        hasTarget = false;
        timer.reset();
    }

    public void setTargetDegrees(double degrees) {
        targetAngle = Range.clip(degrees, -130.0, 0.0);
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
        double position = POSITION_AT_0 + (angle / -130.0) * (POSITION_AT_NEG_130 - POSITION_AT_0);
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
