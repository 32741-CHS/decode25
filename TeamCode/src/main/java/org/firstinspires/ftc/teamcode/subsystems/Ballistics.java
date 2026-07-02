package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.utils.MathEx;

@Configurable
public class Ballistics {
    private static double[] DISTANCE_LOOKUP = {0.0, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5};
    private static double[] SPEED_LOOKUP = {0.0, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5};

    public static double CAMERA_OFFSET_CM;


    public static double calculateTurretAngle(double currentAngleDeg, double tagBearingDeg, double tagDistance) {
        double offsetRadians = Math.atan2(CAMERA_OFFSET_CM, tagDistance);
        return currentAngleDeg + tagBearingDeg - Math.toDegrees(offsetRadians);
    }

    public static double calculateFlywheelRPS(double distance) {
        return MathEx.interp(distance, DISTANCE_LOOKUP, SPEED_LOOKUP);
    }
}
