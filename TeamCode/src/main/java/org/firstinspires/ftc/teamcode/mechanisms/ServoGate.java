package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * code for the servo gate
 * opens and closes to hold or let game pieces into the catapult
 */
public class ServoGate {

    /** standard servo for the gate */
    private Servo gateServo;

    /**
     * servo positions from 0.0 to 1.0
     * mess with these numbers on the driver hub so the gate doesnt hit anything
     */
    public static final double CLOSED_POSITION = 0.2;
    public static final double OPEN_POSITION = 0.8;

    /** keeps track if the gate is open or closed */
    private boolean isOpen = false;

    /**
     * connects the gate servo from the robot config
     * closes the gate right away on init
     */
    public void init(HardwareMap hardwareMap) {
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        close();
    }

    /**
     * swings the gate open
     */
    public void open() {
        gateServo.setPosition(OPEN_POSITION);
        isOpen = true;
    }

    /**
     * swings the gate closed
     */
    public void close() {
        gateServo.setPosition(CLOSED_POSITION);
        isOpen = false;
    }

    /**
     * switches the gate between open and closed
     */
    public void toggle() {
        if (isOpen) {
            close();
        } else {
            open();
        }
    }

    /**
     * returns true if the gate is open
     */
    public boolean isOpen() {
        return isOpen;
    }
}

