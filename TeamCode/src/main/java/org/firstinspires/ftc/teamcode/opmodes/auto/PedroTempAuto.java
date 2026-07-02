package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configs.RobotHardware;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Ballistics;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import static org.firstinspires.ftc.teamcode.utils.AprilTags.BLUE_GOAL;
import static org.firstinspires.ftc.teamcode.utils.AprilTags.RED_GOAL;

@Configurable
@Autonomous(name = "Pedro Temp Auto", group = "Pedro Pathing")
public class PedroTempAuto extends LinearOpMode {
    public static boolean RUN_INTAKE_WHILE_DRIVING = false;
    public static boolean FEED_ON_SPINUP_TIMEOUT = false;
    public static double AUTO_FLYWHEEL_RPS = 13.5;
    public static double FLYWHEEL_READY_TOLERANCE_RPS = 0.5;
    public static double SPINUP_TIMEOUT_SECONDS = 5.0;
    public static double AIM_SECONDS = 2.0;
    public static double FEED_SECONDS = 0.75;
    public static double AUTO_MAX_POWER = 0.35;

    private final RobotHardware hw = new RobotHardware();
    private final ElapsedTime timer = new ElapsedTime();

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private Vision vision;
    private boolean isRed = false;

    @Override
    public void runOpMode() {
        hw.init(hardwareMap);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Constants.AutoPoses.START);
        follower.setMaxPowerScaling(AUTO_MAX_POWER);

        intake = new Intake(hw);
        shooter = new Shooter(hw);
        turret = new Turret(hw);
        vision = new Vision(hw);

        shooter.setFlywheelTargetRPS(AUTO_FLYWHEEL_RPS);
        shooter.disableFlywheel();

        PathChain trianglePath = buildTrianglePath();

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) {
                isRed = true;
            } else if (gamepad1.a) {
                isRed = false;
            }

            telemetry.addLine("Pedro auto ready");
            telemetry.addData("Team", isRed ? "RED" : "BLUE");
            telemetry.addData("Switch", "Square = Red, X = Blue");
            telemetry.addData("Start", poseString(Constants.AutoPoses.START));
            telemetry.addData("Triangle", poseString(Constants.AutoPoses.TRIANGLE_POINT));
            telemetry.addData("Flywheel target", "%.1f rps", AUTO_FLYWHEEL_RPS);
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        follower.followPath(trianglePath, true);
        while (opModeIsActive() && follower.isBusy()) {
            Vision.TrackedTarget target = aimAtGoal();
            updateRobot();
            sendTelemetry("driving", target);
            idle();
        }

        follower.holdPoint(Constants.AutoPoses.TRIANGLE_POINT);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < AIM_SECONDS) {
            Vision.TrackedTarget target = aimAtGoal();
            updateRobot();
            sendTelemetry("aiming", target);
            idle();
        }

        shooter.setFlywheelTargetRPS(AUTO_FLYWHEEL_RPS);
        shooter.enableFlywheel();
        timer.reset();
        while (opModeIsActive()
                && timer.seconds() < SPINUP_TIMEOUT_SECONDS
                && !shooter.isFlywheelReady(FLYWHEEL_READY_TOLERANCE_RPS)) {
            Vision.TrackedTarget target = aimAtGoal();
            updateRobot();
            sendTelemetry("spinup", target);
            idle();
        }

        boolean readyToShoot = shooter.isFlywheelReady(FLYWHEEL_READY_TOLERANCE_RPS);
        if (readyToShoot || FEED_ON_SPINUP_TIMEOUT) {
            timer.reset();
            while (opModeIsActive() && timer.seconds() < FEED_SECONDS) {
                Vision.TrackedTarget target = aimAtGoal();
                shooter.feed();
                updateRobot();
                sendTelemetry(readyToShoot ? "feeding" : "feeding timeout", target);
                idle();
            }
        }

        while (opModeIsActive()) {
            Vision.TrackedTarget target = aimAtGoal();
            updateRobot();
            sendTelemetry(readyToShoot ? "done" : "flywheel not ready", target);
            idle();
        }
    }

    private PathChain buildTrianglePath() {
        return follower.pathBuilder()
                .addPath(new BezierLine(Constants.AutoPoses.START, Constants.AutoPoses.TRIANGLE_POINT))
                .setLinearHeadingInterpolation(
                        Constants.AutoPoses.START.getHeading(),
                        Constants.AutoPoses.TRIANGLE_POINT.getHeading()
                )
                .build();
    }

    private Vision.TrackedTarget aimAtGoal() {
        Vision.TrackedTarget target = vision.trackTag(isRed ? RED_GOAL : BLUE_GOAL);
        if (target != null) {
            double angle = Ballistics.calculateTurretAngle(target.bearingDeg, turret.getCurrentAngle());
            turret.goTo(angle);
        }
        return target;
    }

    private void updateRobot() {
        if (RUN_INTAKE_WHILE_DRIVING) {
            intake.eat();
        }

        follower.update();
        intake.update();
        shooter.update();
        turret.update();
    }

    private void sendTelemetry(String state, Vision.TrackedTarget target) {
        telemetry.addData("state", state);
        telemetry.addData("team", isRed ? "RED" : "BLUE");
        telemetry.addData("path", "%.0f", follower.getCurrentPathNumber());
        telemetry.addData("completion", "%.2f", follower.getPathCompletion());
        telemetry.addData("pose", poseString(follower.getPose()));
        telemetry.addData("turret", "%.1f deg", turret.getCurrentAngle());
        telemetry.addData("turret error", "%.1f deg", turret.getErrorAngle());
        telemetry.addData("flywheel", "%.2f / %.2f rps", shooter.getFlywheelRPS(), Shooter.desiredFlywheelRPS);
        telemetry.addData("flywheel error", "%.2f rps", shooter.getFlywheelErrorRPS());
        telemetry.addData("flywheel ready", shooter.isFlywheelReady(FLYWHEEL_READY_TOLERANCE_RPS));

        if (target != null) {
            telemetry.addData("tag", isRed ? RED_GOAL : BLUE_GOAL);
            telemetry.addData("tag bearing", "%.1f deg", target.bearingDeg);
            telemetry.addData("tag age", "%.0f ms", target.ageMs);
        } else {
            telemetry.addData("tag", "not visible");
        }

        telemetry.update();
    }

    private String poseString(Pose pose) {
        return String.format(
                "(%.1f, %.1f, %.1f deg)",
                pose.getX(),
                pose.getY(),
                Math.toDegrees(pose.getHeading())
        );
    }
}
