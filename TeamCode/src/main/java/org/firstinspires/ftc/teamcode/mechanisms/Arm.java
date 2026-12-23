package org.firstinspires.ftc.teamcode.mechanisms;

import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Controls one positional servo using saved arm calibration points. */
public class Arm {
    private static final String SERVO_NAME = "arm";
    private static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;
    private static final String PREFS = "arm_calibration_v1";
    private static final String SAVED = "complete";
    private static final double START_DEGREES = 0.0;
    private static final double DEGREES_PER_SECOND = 45.0;

    // Examples only, used as a starting point for calibration.
    private static final double[] EXAMPLE_POSITIONS = {0.65, 0.44, 0.23, 0.02};
    private static final int[] DEGREES = {0, 60, 120, 180};
    private Servo servo;
    private SharedPreferences prefs;
    private final ElapsedTime timer = new ElapsedTime();
    private double[] positions = EXAMPLE_POSITIONS.clone();
    private boolean calibrated = false;
    private double angle = START_DEGREES;
    private double targetAngle = START_DEGREES;

    public void init(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(DIRECTION);
        prefs = hardwareMap.appContext.getSharedPreferences(PREFS, 0);
        double[] loaded = new double[4];
        for (int i = 0; i < 4; i++) {
            loaded[i] = prefs.getFloat("position_" + DEGREES[i], -1.0f);
        }
        calibrated = prefs.getBoolean(SAVED, false) && validPositions(loaded);
        if (calibrated) positions = loaded;
    }

    public boolean hasCalibration() {
        return calibrated;
    }

    /** Saved position, or an example if calibration has not been saved yet. */
    public double getCalibrationPosition(int index) {
        return positions[index];
    }

    private boolean validPositions(double[] values) {
        if (values == null || values.length != 4) return false;
        for (double value : values) {
            if (Double.isNaN(value) || value < 0.0 || value > 1.0) return false;
        }
        boolean rising = values[1] > values[0];
        for (int i = 1; i < 4; i++) {
            if (rising ? values[i] <= values[i - 1] : values[i] >= values[i - 1]) {
                return false;
            }
        }
        return true;
    }

    /** Save all four measured positions together on the Control Hub. */
    public boolean saveCalibration(double[] values) {
        if (prefs == null || !validPositions(values)) return false;
        SharedPreferences.Editor editor = prefs.edit().putBoolean(SAVED, true);
        for (int i = 0; i < 4; i++) {
            editor.putFloat("position_" + DEGREES[i], (float) values[i]);
        }
        if (!editor.commit()) return false;
        positions = values.clone();
        calibrated = true;
        return true;
    }

    /** Raw servo command used only while calibrating. */
    public void setCalibrationPosition(double position) {
        servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    /** Call after Start only when calibration is saved. */
    public void start() {
        if (!calibrated) return;
        angle = START_DEGREES;
        targetAngle = START_DEGREES;
        servo.setPosition(positionFor(angle));
        timer.reset();
    }

    public void setTargetDegrees(double degrees) {
        targetAngle = Range.clip(degrees, 0.0, 180.0);
    }

    public void setServoAngle(double degrees) {
        setTargetDegrees(degrees);
    }

    /** Call once per loop to move gradually toward the target. */
    public void update() {
        if (!calibrated) return;
        double dt = Math.min(timer.seconds(), 0.05);
        timer.reset();
        double step = DEGREES_PER_SECOND * dt;
        angle += Range.clip(targetAngle - angle, -step, step);
        servo.setPosition(positionFor(angle));
    }

    private double positionFor(double degrees) {
        double d = Range.clip(degrees, 0.0, 180.0);
        int index = Math.min((int) (d / 60.0), 2);
        double fraction = (d - DEGREES[index]) / 60.0;
        return positions[index] + fraction * (positions[index + 1] - positions[index]);
    }

    /** Commanded angle, not a sensor reading. */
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
