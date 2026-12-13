package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Toggle")
public class ServoToggle extends OpMode {
    private Servo servo;
    private boolean servoAtMiddle = false;
    private boolean lastX = false;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "servo");
        servo.setPosition(0.0);
    }

    @Override
    public void loop() {
        boolean xPressed = gamepad2.x;

        // Toggle once each time gamepad 2's X button is pressed.
        if (xPressed && !lastX) {
            servoAtMiddle = !servoAtMiddle;
            servo.setPosition(servoAtMiddle ? 0.5 : 0.0);
        }

        lastX = xPressed;

        telemetry.addLine("Gamepad 2 X toggles the servo");
        telemetry.addData("Servo position", servoAtMiddle ? "0.5" : "0.0");
        telemetry.update();
    }
}
