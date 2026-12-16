package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Reads the robot's position and heading from the goBILDA Pinpoint. */
public class Pinpoint {
    private static final String PINPOINT_NAME = "pinpoint";

    // X pod is left of center; Y pod is behind center.
    private static final double X_POD_OFFSET_MM = 184.8;
    private static final double Y_POD_OFFSET_MM = -184.0;

    private GoBildaPinpointDriver pinpoint;

    public void init(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);

        // Keep the robot still while Pinpoint resets its position and heading.
        pinpoint.resetPosAndIMU();
    }

    /**
     * Refresh the readings. Call this once each OpMode loop.
     */
    public void update() {
        pinpoint.update();
    }

    public double getXInches() {
        return pinpoint.getPosX(DistanceUnit.INCH);
    }

    public double getYInches() {
        return pinpoint.getPosY(DistanceUnit.INCH);
    }

    public double getHeadingDegrees() {
        return pinpoint.getHeading(AngleUnit.DEGREES);
    }

    public double getHeadingRadians() {
        return pinpoint.getHeading(AngleUnit.RADIANS);
    }

    public void resetPosAndIMU() {
        pinpoint.resetPosAndIMU();
    }

    public void recalibrateIMU() {
        pinpoint.recalibrateIMU();
    }

    public void setStartingPose(double startXInches, double startYInches, double startHeadingDegrees) {
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, startXInches, startYInches,
                AngleUnit.DEGREES, startHeadingDegrees
        ));
    }
}
