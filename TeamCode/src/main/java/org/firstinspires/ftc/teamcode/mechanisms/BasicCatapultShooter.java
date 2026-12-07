package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class BasicCatapultShooter {
    private CRServo chooChooServo;
    private final ElapsedTime timer = new ElapsedTime();

    // Tune power (-1.0 to 1.0). Flip sign if it spins the wrong way
    public static final double WIND_POWER = 1.0;
    public static final double STOP_POWER = 0.0;

    // Tune this time (in seconds) for 1 full choo-choo rotation
    public static final double CYCLE_TIME = 1.5;

    private boolean isFiring = false;

    public void init(HardwareMap hardwareMap) {
        chooChooServo = hardwareMap.get(CRServo.class, "catapultServo");
    }

    public void fire() {
        if (!isFiring) {
            chooChooServo.setPower(WIND_POWER);
            timer.reset();
            isFiring = true;
        }
    }

    public void update() {
        if (isFiring && timer.seconds() >= CYCLE_TIME) {
            stop();
        }
    }

    public void stop() {
        chooChooServo.setPower(STOP_POWER);
        isFiring = false;
    }

    public boolean isFiring() {
        return isFiring;
    }
}
