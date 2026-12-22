package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Controls one positional servo. Angles use the original arm scale. */
public class Arm {
    private static final String SERVO_NAME = "arm";
    private static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

    private static final double START_DEGREES = -90.0;
    private static final double MIN_DEGREES = -135.0;
    private static final double MAX_DEGREES = 0.0;
    private static final double DEGREES_PER_SECOND = 45.0;

    // Conversion from the screenshot assumes 270 degrees of servo travel.
    private static final double SERVO_TRAVEL_DEGREES = 270.0;
    private static final double OFFSET_DEGREES = 90.0;

    private Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private double angle = START_DEGREES;
    private double targetAngle = START_DEGREES;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
    }

    /** Call after Start. The original starting angle is -90 degrees. */
    public void start() {
        angle = START_DEGREES;
        targetAngle = START_DEGREES;
        servo.setPosition(positionFor(angle));
        timer.reset();
    }

    /** Set the target on the original scale (-135 to 0 degrees). */
    public void setTargetDegrees(double degrees) {
        targetAngle = Range.clip(degrees, MIN_DEGREES, MAX_DEGREES);
    }

    /** Screenshot scale: 0 means original -90; 90 means original 0. */
    public void setServoAngle(double degrees) {
        setTargetDegrees(degrees - OFFSET_DEGREES);
    }

    /** Call once per loop to move gradually toward the target. */
    public void update() {
        double dt = Math.min(timer.seconds(), 0.05);
        timer.reset();
        double step = DEGREES_PER_SECOND * dt;
        angle += Range.clip(targetAngle - angle, -step, step);
        servo.setPosition(positionFor(angle));
    }

    private double positionFor(double originalAngle) {
        return Range.clip((originalAngle + 135.0) / SERVO_TRAVEL_DEGREES, 0.0, 1.0);
    }

    /** Commanded angle, not a sensor reading. */
    public double getCommandedDegrees() {
        return angle;
    }

    public double getTargetDegrees() {
        return targetAngle;
    }

    public double getTargetServoAngle() {
        return targetAngle + OFFSET_DEGREES;
    }
}
