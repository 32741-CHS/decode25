package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.configs.TickRates.GOBILDA_5203_312RPM;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.configs.RobotHardware;

@Configurable
public class Turret {

    private final DcMotorEx turret;
    // TODO: measure wheel diameter / lazy susan diameter
    private final static double MOTOR_TO_TURRET_RATIO = 65.5 / 290;

    public static double desiredAngle;

    public static double kP = 0.03;
    public static double kD = 0.001;
    public static double kS = 0.05;

    public static double MAX_POWER = 0.85;

    public static double ANGLE_TOLERANCE = 1;
    public static double MIN_ANGLE = -85;
    public static double MAX_ANGLE = 61;

    public static double LOST_TAG_RETURN_DELAY = 2.0;

    public static double SAFE_ZONE_ANGLE = 4;
    public static double SAFE_ZONE_SPEED = 0.3;

    private static ElapsedTime timer = new ElapsedTime();
    private static double lastError;

    public Turret(RobotHardware hw) {
        turret = hw.turret;
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public double getCurrentAngle() {
        int ticks = turret.getCurrentPosition();
        return ticks / GOBILDA_5203_312RPM * MOTOR_TO_TURRET_RATIO * 360;
    }

    public double getErrorAngle() {
        return desiredAngle - getCurrentAngle();
    }

    public void goTo(double angle) {
        desiredAngle = Range.clip(angle, MIN_ANGLE, MAX_ANGLE);
    }

    public void returnHome() {
        goTo(0);
    }

    public void resetTurretEncoder() {
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        desiredAngle = 0;
    }

    public void update() {
        double currentAngle = getCurrentAngle();
        double error = getErrorAngle();

        double deltaTime = timer.seconds();
        timer.reset();

        if (Math.abs(error) < ANGLE_TOLERANCE) {
            turret.setPower(0); lastError = 0;
            return;
        }

        double s = Math.copySign(kS, error);
        double p = kP * error;

        double d = 0;
        if (deltaTime > 0) {
            d = ((error - lastError) / deltaTime) * kD;
        }

        double rawPower = p + d + s;
        double adjustedPower = Range.clip(rawPower, -MAX_POWER, MAX_POWER);

        if (error < 0) {
            if (currentAngle <= MIN_ANGLE) { adjustedPower = 0; }
            else if (currentAngle - MIN_ANGLE <= SAFE_ZONE_ANGLE) {
                adjustedPower = Math.max(adjustedPower, -SAFE_ZONE_SPEED);
            }
        } else if (error > 0) {
            if (currentAngle >= MAX_ANGLE) { adjustedPower = 0; }
            else if (MAX_ANGLE - currentAngle <= SAFE_ZONE_ANGLE) {
                adjustedPower = Math.min(adjustedPower, SAFE_ZONE_SPEED);
            }
        }

        turret.setPower(adjustedPower);
        lastError = error;
    }
}
