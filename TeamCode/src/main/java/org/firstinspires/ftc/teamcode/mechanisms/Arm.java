package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Controls one positional servo for the arm. */
public class Arm {
    private static final String SERVO_NAME = "arm";
    private static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

    // Adjust these to match the arm's actual 0 and 90 degree positions.
    private static final double POSITION_AT_0 = 0.40;
    private static final double POSITION_AT_90 = 0.60;
    private static final double DEGREES_PER_SECOND = 45.0;
    private static final double START_DEGREES = -90.0;

    private Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private double angle = START_DEGREES;
    private double targetAngle = START_DEGREES;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
    }

    /** Call after Start. Sends the initial position to the servo. */
    public void start() {
        angle = START_DEGREES;
        targetAngle = START_DEGREES;
        servo.setPosition(positionFor(angle));
        timer.reset();
    }

    public void setTargetDegrees(double degrees) {
        targetAngle = Range.clip(degrees, -225.0, 0.0);
    }

    /** Call once per TeleOp loop to move gradually toward the target. */
    public void update() {
        double dt = Math.min(timer.seconds(), 0.05);
        timer.reset();
        double step = DEGREES_PER_SECOND * dt;
        angle += Range.clip(targetAngle - angle, -step, step);
        servo.setPosition(positionFor(angle));
    }

    private double positionFor(double degrees) {
        return POSITION_AT_0 + (degrees / 90.0) * (POSITION_AT_90 - POSITION_AT_0);
    }

    // These are commanded angles, not sensor measurements.
    public double getCommandedDegrees() {
        return angle;
    }

    public double getTargetDegrees() {
        return targetAngle;
    }
}
