package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Controls one positional servo. Zero is the arm's starting pose. */
public class Arm {
    private static final String SERVO_NAME = "arm";
    private static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;
    private static final double START_ORIGINAL_DEGREES = -90.0;
    private static final double MIN_DEGREES = -60.0;
    private static final double MAX_DEGREES = 0.0;
    private static final double DEGREES_PER_SECOND = 45.0;

    // Example endpoints only. Calibrate both to your arm's safe positions.
    // The start value matches the previous code's -90 degree command.
    private static final double POSITION_AT_START = 1.0 / 6.0;
    private static final double POSITION_AT_NEG_60 = 0.01;

    private Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private double angle = 0.0;
    private double targetAngle = 0.0;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
    }

    /** Call after Start. The starting pose (-90 on the old scale) is now 0. */
    public void start() {
        angle = 0.0;
        targetAngle = 0.0;
        servo.setPosition(positionFor(angle));
        timer.reset();
    }

    /** Set a relative angle between -60 and 0 degrees. */
    public void setTargetDegrees(double degrees) {
        targetAngle = Range.clip(degrees, MIN_DEGREES, MAX_DEGREES);
    }

    /** Call once per loop to move gradually toward the target. */
    public void update() {
        double dt = Math.min(timer.seconds(), 0.05);
        timer.reset();
        double step = DEGREES_PER_SECOND * dt;
        angle += Range.clip(targetAngle - angle, -step, step);
        servo.setPosition(positionFor(angle));
    }

    private double positionFor(double relativeAngle) {
        double fraction = relativeAngle / MIN_DEGREES;
        return Range.clip(POSITION_AT_START
                + fraction * (POSITION_AT_NEG_60 - POSITION_AT_START), 0.0, 1.0);
    }

    public double getTargetDegrees() {
        return targetAngle;
    }

    /** Commanded angle relative to the start, not a sensor reading. */
    public double getCommandedDegrees() {
        return angle;
    }

    public double getOriginalTargetDegrees() {
        return START_ORIGINAL_DEGREES + targetAngle;
    }
}
