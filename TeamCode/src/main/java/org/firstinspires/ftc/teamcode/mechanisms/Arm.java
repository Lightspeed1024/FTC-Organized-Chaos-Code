package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Controls one positional servo using the arm's angle scale. */
public class Arm {
    private static final String SERVO_NAME = "arm";
    private static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;
    private static final double START_DEGREES = -90.0;
    private static final double MIN_DEGREES = -300.0;
    private static final double MAX_DEGREES = -90.0;
    private static final double DEGREES_PER_SECOND = 45.0;

    // EXAMPLE positions only. Calibrate both on your actual arm before use.
    // These assume 270 degrees of servo travel and decreasing position as
    // the requested arm angle becomes more negative.
    private static final double POSITION_AT_NEG_90 = 0.60;
    private static final double POSITION_AT_NEG_220 = 0.60 - 130.0 / 270.0;

    private Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private double angle = START_DEGREES;
    private double targetAngle = START_DEGREES;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
    }

    /** Call after Start to command the starting pose. */
    public void start() {
        angle = START_DEGREES;
        targetAngle = START_DEGREES;
        servo.setPosition(positionFor(angle));
        timer.reset();
    }

    public void setTargetDegrees(double degrees) {
        targetAngle = Range.clip(degrees, MIN_DEGREES, MAX_DEGREES);
    }

    /** Convert the old offset scale: 0 means -90 on the arm scale. */
    public void setServoAngle(double degrees) {
        setTargetDegrees(degrees - 90.0);
    }

    /** Call once per loop to move gradually toward the target. */
    public void update() {
        double dt = Math.min(timer.seconds(), 0.05);
        timer.reset();
        double step = DEGREES_PER_SECOND * dt;
        angle += Range.clip(targetAngle - angle, -step, step);
        servo.setPosition(positionFor(angle));
    }

    private double positionFor(double degrees) {
        double fraction = (degrees - MIN_DEGREES) / (MAX_DEGREES - MIN_DEGREES);
        return Range.clip(POSITION_AT_NEG_220
                + fraction * (POSITION_AT_NEG_90 - POSITION_AT_NEG_220), 0.0, 1.0);
    }

    /** Commanded angle, not a sensor reading. */
    public double getCommandedDegrees() {
        return angle;
    }

    public double getTargetDegrees() {
        return targetAngle;
    }

    public double getTargetServoAngle() {
        return targetAngle + 90.0;
    }
}
