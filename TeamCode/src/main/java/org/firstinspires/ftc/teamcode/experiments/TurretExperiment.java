package org.firstinspires.ftc.teamcode.experiments;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Turret;

@Autonomous
public class TurretExperiment extends CommandOpMode {
    Turret turret;
    Shooter shooter;
    Transfer transfer;
    VoltageSensor voltageSensor;

    public void onInit() {
        voltageSensor = new VoltageSensor();
        turret = new Turret();
        shooter = new Shooter(voltageSensor);
        transfer = new Transfer();
        register(voltageSensor, shooter, turret, transfer);
    }

    public void periodic() {
        double angle = gamepad.getLeftX() * Math.PI + Math.PI;
        addData("Angle (deg)", angle * 180 / Math.PI);
        turret.setAngle(angle);

        shooter.setSpeed(300);
        transfer.setSpeed(0.8);
    }

}
