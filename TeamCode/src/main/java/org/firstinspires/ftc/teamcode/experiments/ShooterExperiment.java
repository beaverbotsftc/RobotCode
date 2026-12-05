package org.firstinspires.ftc.teamcode.experiments;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;

@Autonomous
public class ShooterExperiment extends CommandOpMode {
    VoltageSensor voltageSensor;
    Shooter shooter;
    Transfer transfer;

    double speed = 0;
    double angle = 0;

    public void onInit() {
        voltageSensor = new VoltageSensor();
        shooter = new Shooter(voltageSensor);
        transfer = new Transfer();

        register(voltageSensor, shooter, transfer);
    }

    public void periodic() {
        addData("Angle", angle);
        addData("Current set speed (rad/s), 0-628", speed);
        addData("Current real speed (rad/s)", shooter.getSpeed());
        speed += 100 * gamepad.getRightX() * getDt();
        angle += 0.1 * gamepad.getLeftX() * getDt();
        shooter.setSpeed(speed);
        transfer.setSpeed(gamepad.getRightTrigger() + 0.5 * gamepad.getLeftTrigger());
        transfer.setStopper(gamepad.getA());
        shooter.setHood(angle);
        addData("Throttle", gamepad.getRightTrigger() + 0.5 * gamepad.getLeftTrigger());
    }
}
