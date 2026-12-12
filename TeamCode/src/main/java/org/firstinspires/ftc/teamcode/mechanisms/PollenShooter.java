package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Controls the shooter flywheel using encoder velocity. */
public class PollenShooter {
    private static final String SHOOTER_NAME = "shooter";
    private static final double TICKS_PER_MOTOR_REVOLUTION = 28.0;
    private static final double kP = 35.0;
    private static final double kF = 16.0;

    private DcMotorEx shooter;

    public void init(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        // Match the direction used in the original PrototypeShooter test.
        shooter.setDirection(DcMotorEx.Direction.FORWARD);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(kP, 0.0, 0.0, kF);
    }

    /** Sets the shooter target speed in RPM. */
    public void setRPM(double rpm) {
        shooter.setVelocity(rpm * TICKS_PER_MOTOR_REVOLUTION / 60.0);
    }

    /** Stops the shooter flywheel. */
    public void stop() {
        shooter.setVelocity(0.0);
    }

    /** Returns the current shooter speed in RPM. */
    public double getRPM() {
        return shooter.getVelocity() * 60.0 / TICKS_PER_MOTOR_REVOLUTION;
    }
}
