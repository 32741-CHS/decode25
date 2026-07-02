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
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Configurable
@Autonomous(name = "Pedro Perfect Auto", group = "Pedro Pathing")
public class PedroPerfectAuto extends LinearOpMode {
    public static boolean RUN_INTAKE_WHILE_DRIVING = false;
    public static boolean SPIN_UP_SHOOTER = false;
    public static double SHOOTER_RPS = 13.0;
    public static double SHOOT_SECONDS = 0.75;
    public static double AUTO_MAX_POWER = 0.75;

    private final RobotHardware hw = new RobotHardware();
    private final ElapsedTime timer = new ElapsedTime();

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;

    @Override
    public void runOpMode() {
        hw.init(hardwareMap);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Constants.AutoPoses.START);
        follower.setMaxPowerScaling(AUTO_MAX_POWER);

        intake = new Intake(hw);
        shooter = new Shooter(hw);
        turret = new Turret(hw);

        Shooter.canSpinFlywheel = SPIN_UP_SHOOTER;
        Shooter.desiredFlywheelRPS = SHOOTER_RPS;

        PathChain preloadAndPark = buildPreloadAndPark();

        telemetry.addLine("Pedro auto ready");
        telemetry.addData("Start", poseString(Constants.AutoPoses.START));
        telemetry.addData("Park", poseString(Constants.AutoPoses.PARK));
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        follower.followPath(preloadAndPark, true);
        while (opModeIsActive() && follower.isBusy()) {
            updateRobot();
            telemetry.addData("path", "%.0f", follower.getCurrentPathNumber());
            telemetry.addData("completion", "%.2f", follower.getPathCompletion());
            telemetry.addData("pose", poseString(follower.getPose()));
            telemetry.update();
            idle();
        }

        if (SPIN_UP_SHOOTER && SHOOT_SECONDS > 0) {
            timer.reset();
            while (opModeIsActive() && timer.seconds() < SHOOT_SECONDS) {
                shooter.feed();
                updateRobot();
                telemetry.addData("shooting", "%.2f / %.2f", timer.seconds(), SHOOT_SECONDS);
                telemetry.update();
                idle();
            }
        }

        follower.holdPoint(Constants.AutoPoses.PARK);
        while (opModeIsActive()) {
            updateRobot();
            telemetry.addData("final pose", poseString(follower.getPose()));
            telemetry.update();
            idle();
        }
    }

    private PathChain buildPreloadAndPark() {
        return follower.pathBuilder()
                .addPath(new BezierLine(Constants.AutoPoses.START, Constants.AutoPoses.SAFE_LINE))
                .setLinearHeadingInterpolation(
                        Constants.AutoPoses.START.getHeading(),
                        Constants.AutoPoses.SAFE_LINE.getHeading()
                )
                .addPath(new BezierLine(Constants.AutoPoses.SAFE_LINE, Constants.AutoPoses.CENTER_FIELD))
                .setLinearHeadingInterpolation(
                        Constants.AutoPoses.SAFE_LINE.getHeading(),
                        Constants.AutoPoses.CENTER_FIELD.getHeading()
                )
                .addPath(new BezierLine(Constants.AutoPoses.CENTER_FIELD, Constants.AutoPoses.SHOOTING_POSE))
                .setLinearHeadingInterpolation(
                        Constants.AutoPoses.CENTER_FIELD.getHeading(),
                        Constants.AutoPoses.SHOOTING_POSE.getHeading()
                )
                .addPath(new BezierLine(Constants.AutoPoses.SHOOTING_POSE, Constants.AutoPoses.PARK))
                .setLinearHeadingInterpolation(
                        Constants.AutoPoses.SHOOTING_POSE.getHeading(),
                        Constants.AutoPoses.PARK.getHeading()
                )
                .build();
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

    private String poseString(Pose pose) {
        return String.format(
                "(%.1f, %.1f, %.1f deg)",
                pose.getX(),
                pose.getY(),
                Math.toDegrees(pose.getHeading())
        );
    }
}
