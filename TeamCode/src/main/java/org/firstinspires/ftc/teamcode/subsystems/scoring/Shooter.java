package org.firstinspires.ftc.teamcode.subsystems.scoring;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedMotor;
import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedServo;
import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.PIDF;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;

// TODO: The motor equation
public class Shooter implements Subsystem {
    private static final double TICKS_PER_REVOLUTION = 28;
    private static final double SHOOTER_TOLERANCE = 0.01;
    private static final double HOOD_TOLERANCE = 0.01;

    private static final double HOOD_LOW = 1;//0.71;//0.36;//0.39;//0.36;//0.265;
    private static final double HOOD_HIGH = 0;//0.97;//0.63;//0.63;//0.575;//0.64;//0.510;
    private PIDF pidf = new PIDF(new PIDF.K(0.01, 0, 0.002, new double[] {0.025}, 0, 1, 1, 0, 0.1));

    private CachedMotor shooter;
    private CachedServo hood;
    private VoltageSensor voltageSensor;

    private double speed = 0;
    private double angle = 0;

    public Shooter(VoltageSensor voltageSensor) {
        shooter = new CachedMotor(HardwareManager.claim("shooter"), SHOOTER_TOLERANCE);
        //shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        hood = new CachedServo(HardwareManager.claim("hood"), HOOD_TOLERANCE);
        this.voltageSensor = voltageSensor;
    }

    public void setSpeed(double speed) {
        this.speed = speed;
    }
    public void setHood(double angle) {
        this.angle = angle;
    }

    public double getSpeed() {
        return 2 * Math.PI * shooter.getVelocity() / TICKS_PER_REVOLUTION;
    }

    public void periodic() {
        hood.setPosition((HOOD_HIGH - HOOD_LOW) * angle + HOOD_LOW);

        if (speed == 0)
            shooter.setPower(0);
        else
            shooter.setPower(pidf.update(speed - getSpeed(), new double[]{speed / voltageSensor.getVoltage()}, CommandOpMode.getDt()));
    }
}
