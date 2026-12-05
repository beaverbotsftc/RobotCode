package org.firstinspires.ftc.teamcode.subsystems.scoring;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedMotor;
import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedServo;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;

// TODO: Ensure they are same direction
public class Transfer implements Subsystem {
    private static final double MOTOR_TOLERANCE = 0.01;

    private CachedMotor leftTransfer;
    private CachedMotor rightTransfer;
    private CachedServo stopper;

    private double speed;

    public Transfer() {
        leftTransfer = new CachedMotor(HardwareManager.claim("left transfer"), MOTOR_TOLERANCE);
        rightTransfer = new CachedMotor(HardwareManager.claim("right transfer"), MOTOR_TOLERANCE);
        leftTransfer.setDirection(DcMotorSimple.Direction.FORWARD);
        rightTransfer.setDirection(DcMotorSimple.Direction.REVERSE);
        stopper = new CachedServo(HardwareManager.claim("stopper"), 0);
    }

    public void setSpeed(double speed) {
        this.speed = speed;
    }

    public void setStopper(boolean stop) {
        if (stop) stopper.setPosition(0.525);
        else      stopper.setPosition(0.3);
    }

    public void periodic() {
        leftTransfer.setPower(speed);
        rightTransfer.setPower(speed);
    }
}
