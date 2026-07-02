package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PredictiveBrakingCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.DriveEncoderConstants;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Configurable
public class Constants {
    public static double ROBOT_MASS_KG = 12.6;

    public static double DRIVE_WHEEL_DIAMETER_IN = 10.4 / 2.54;
    public static double DRIVE_TICKS_PER_REV = 537.7;
    public static double ROBOT_WIDTH_IN = 15.75;
    public static double ROBOT_LENGTH_IN = 11.81;

    public static double FORWARD_TICKS_TO_INCHES =
            (DRIVE_WHEEL_DIAMETER_IN * Math.PI / DRIVE_TICKS_PER_REV) / 4.0;
    public static double STRAFE_TICKS_TO_INCHES =
            (DRIVE_WHEEL_DIAMETER_IN * Math.PI / DRIVE_TICKS_PER_REV) / 4.0;
    public static double TURN_TICKS_TO_INCHES =
            (DRIVE_WHEEL_DIAMETER_IN * Math.PI / DRIVE_TICKS_PER_REV) / 4.0;

    public static double MAX_DRIVE_POWER = 1.0;
    public static double X_VELOCITY_IN_PER_SEC = 81.34056;
    public static double Y_VELOCITY_IN_PER_SEC = 65.43028;
    public static double STATIC_FRICTION_COEFFICIENT = 0.1;
    public static boolean USE_BRAKE_MODE_IN_TELEOP = true;
    public static boolean USE_VOLTAGE_COMPENSATION = true;
    public static double NOMINAL_VOLTAGE = 12.0;

    public static double PATH_T_VALUE_CONSTRAINT = 0.995;
    public static double PATH_TIMEOUT_MS = 250;
    public static double PATH_BRAKING_STRENGTH = 1.0;
    public static double PATH_BRAKING_START = 1.0;

    public static boolean USE_PREDICTIVE_BRAKING = false;
    public static double PREDICTIVE_BRAKING_P = 0.15;
    public static double PREDICTIVE_BRAKING_D = 0.1;
    public static double PREDICTIVE_BRAKING_FEED_FORWARD = 0.001;

    public static double TRANSLATIONAL_P = 0.1;
    public static double TRANSLATIONAL_I = 0.0;
    public static double TRANSLATIONAL_D = 0.0;
    public static double TRANSLATIONAL_F = 0.0;

    public static double HEADING_P = 1.0;
    public static double HEADING_I = 0.0;
    public static double HEADING_D = 0.0;
    public static double HEADING_F = 0.01;

    public static double DRIVE_P = 0.025;
    public static double DRIVE_I = 0.0;
    public static double DRIVE_D = 0.00001;
    public static double DRIVE_F = 0.6;
    public static double DRIVE_FILTER = 0.01;

    public static double FORWARD_ZERO_POWER_ACCELERATION = -41.278;
    public static double LATERAL_ZERO_POWER_ACCELERATION = -59.7819;

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(createFollowerConstants(), hardwareMap)
                .driveEncoderLocalizer(createDriveEncoderConstants())
                .mecanumDrivetrain(createDriveConstants())
                .pathConstraints(createPathConstraints())
                .build();
    }

    public static FollowerConstants createFollowerConstants() {
        FollowerConstants constants = new FollowerConstants()
                .mass(ROBOT_MASS_KG)
                .translationalPIDFCoefficients(new PIDFCoefficients(
                        TRANSLATIONAL_P,
                        TRANSLATIONAL_I,
                        TRANSLATIONAL_D,
                        TRANSLATIONAL_F
                ))
                .headingPIDFCoefficients(new PIDFCoefficients(
                        HEADING_P,
                        HEADING_I,
                        HEADING_D,
                        HEADING_F
                ))
                .drivePIDFCoefficients(new FilteredPIDFCoefficients(
                        DRIVE_P,
                        DRIVE_I,
                        DRIVE_D,
                        DRIVE_F,
                        DRIVE_FILTER
                ))
                .forwardZeroPowerAcceleration(FORWARD_ZERO_POWER_ACCELERATION)
                .lateralZeroPowerAcceleration(LATERAL_ZERO_POWER_ACCELERATION);

        if (USE_PREDICTIVE_BRAKING) {
            constants.predictiveBrakingCoefficients(new PredictiveBrakingCoefficients(
                    PREDICTIVE_BRAKING_P,
                    PREDICTIVE_BRAKING_D,
                    PREDICTIVE_BRAKING_FEED_FORWARD
            ));
        }

        return constants;
    }

    public static MecanumConstants createDriveConstants() {
        return new MecanumConstants()
                .maxPower(MAX_DRIVE_POWER)
                .xVelocity(X_VELOCITY_IN_PER_SEC)
                .yVelocity(Y_VELOCITY_IN_PER_SEC)
                .leftFrontMotorName("flDrive")
                .leftRearMotorName("blDrive")
                .rightFrontMotorName("frDrive")
                .rightRearMotorName("brDrive")
                .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
                .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
                .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
                .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
                .useBrakeModeInTeleOp(USE_BRAKE_MODE_IN_TELEOP)
                .useVoltageCompensation(USE_VOLTAGE_COMPENSATION)
                .nominalVoltage(NOMINAL_VOLTAGE)
                .staticFrictionCoefficient(STATIC_FRICTION_COEFFICIENT);
    }

    public static DriveEncoderConstants createDriveEncoderConstants() {
        return new DriveEncoderConstants()
                .leftFrontMotorName("flDrive")
                .leftRearMotorName("blDrive")
                .rightFrontMotorName("frDrive")
                .rightRearMotorName("brDrive")
                .leftFrontEncoderDirection(Encoder.REVERSE)
                .leftRearEncoderDirection(Encoder.REVERSE)
                .rightFrontEncoderDirection(Encoder.FORWARD)
                .rightRearEncoderDirection(Encoder.FORWARD)
                .robotWidth(ROBOT_WIDTH_IN)
                .robotLength(ROBOT_LENGTH_IN)
                .forwardTicksToInches(FORWARD_TICKS_TO_INCHES)
                .strafeTicksToInches(STRAFE_TICKS_TO_INCHES)
                .turnTicksToInches(TURN_TICKS_TO_INCHES);
    }

    public static PathConstraints createPathConstraints() {
        return new PathConstraints(
                PATH_T_VALUE_CONSTRAINT,
                PATH_TIMEOUT_MS,
                PATH_BRAKING_STRENGTH,
                PATH_BRAKING_START
        );
    }

    public static class AutoPoses {
        public static Pose START = new Pose(12, 12, 0);
        public static Pose TRIANGLE_POINT = new Pose(36, 12, 0);
        public static Pose SAFE_LINE = new Pose(36, 12, 0);
        public static Pose CENTER_FIELD = new Pose(36, 36, Math.toRadians(90));
        public static Pose SHOOTING_POSE = new Pose(24, 36, Math.toRadians(90));
        public static Pose PARK = new Pose(12, 36, Math.toRadians(180));
    }
}
