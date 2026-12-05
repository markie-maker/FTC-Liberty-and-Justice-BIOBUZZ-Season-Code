package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class driveModule {
    private final Servo servo;
    private final DcMotorEx motor;

    public driveModule(DcMotorEx motor, Servo servo) {
        this.motor = motor;
        if (this.motor != null) {
            this.motor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            this.motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }
        this.servo = servo;
        if (this.servo instanceof ServoImplEx) {
            ((ServoImplEx) this.servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    public void update(double motorSpeed, double targetAngle) {
        if (Math.abs(motorSpeed) < 0.05) {
            motorSpeed = 0.0;
        }

        while (targetAngle > 180.0) targetAngle -= 360.0;
        while (targetAngle < -180.0) targetAngle += 360.0;

        if (targetAngle > 90.0) {
            targetAngle -= 180.0;
            motorSpeed = -motorSpeed;
        } else if (targetAngle < -90.0) {
            targetAngle += 180.0;
            motorSpeed = -motorSpeed;
        }

        double targetPosition = (targetAngle + 90.0) / 180.0;
        targetPosition = Math.max(0.0, Math.min(1.0, targetPosition));

        if (servo != null) {
            servo.setPosition(targetPosition);
        }

        if (motor != null) {
            double maxTicks = motor.getMotorType().getAchieveableMaxTicksPerSecond();
            if (maxTicks <= 0.0) {
                maxTicks = 1620.0;
            }
            double limitedTicks = maxTicks * (640.0 / 1620.0);
            motor.setVelocity(motorSpeed * limitedTicks);
        }
    }

    public void displayTelemetry(Telemetry telemetry, double angle, double speed, Servo servo, String moduleName) {
        if (telemetry == null) return;
        telemetry.addData(moduleName + " Angle", angle);
        telemetry.addData(moduleName + " Speed", speed);
        telemetry.addData(moduleName + " Servo Pos", servo != null ? servo.getPosition() : "NOT CONNECTED");
    }
}
