package org.firstinspires.ftc.teamcode.subsystems;

public class Ballistics {
    public static double CAMERA_OFFSET_CM;


    public static double calculateTurretAngle(double currentAngleDeg, double tagBearingDeg, double tagDistance) {
        double offsetRadians = Math.atan2(CAMERA_OFFSET_CM, tagDistance);
        return currentAngleDeg + tagBearingDeg - Math.toDegrees(offsetRadians);
    }
}
