package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "Pedro Drive Check", group = "Pedro Pathing")
public class PedroDriveCheck extends OpMode {
    private static final double SLOW_POWER = 0.25;
    private static final double NORMAL_POWER = 0.65;

    private Follower follower;
    private boolean fieldCentric = false;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Constants.AutoPoses.START);

        telemetry.addLine("Left bumper = slow");
        telemetry.addLine("Y = reset heading");
        telemetry.addLine("X = field centric, B = robot centric");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        if (gamepad1.x) {
            fieldCentric = true;
        } else if (gamepad1.b) {
            fieldCentric = false;
        }

        if (gamepad1.y) {
            Pose pose = follower.getPose();
            follower.setPose(new Pose(pose.getX(), pose.getY(), 0));
        }

        follower.setMaxPowerScaling(gamepad1.left_bumper ? SLOW_POWER : NORMAL_POWER);
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                !fieldCentric
        );
        follower.update();

        telemetry.addData("Mode", fieldCentric ? "Field centric" : "Robot centric");
        telemetry.addData("x", "%.2f in", follower.getPose().getX());
        telemetry.addData("y", "%.2f in", follower.getPose().getY());
        telemetry.addData("heading", "%.1f deg", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("busy", follower.isBusy());
        telemetry.addData("stuck", follower.isRobotStuck());
        telemetry.update();
    }
}
