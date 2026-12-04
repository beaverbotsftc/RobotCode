package org.firstinspires.ftc.teamcode.experiments;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Control;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Module;

@Autonomous
public class SwerveExperiment2 extends CommandOpMode {
    Localizer localizer;
    VoltageSensor voltageSensor;

    Module module1;
    Module module2;
    Module module3;
    Module module4;

    Control control;

    public void onInit() {
        //PhotonCore.experimental.setMaximumParallelCommands(8);
        //PhotonCore.enable();

        localizer = new Localizer();
        voltageSensor = new VoltageSensor();
        module1 = new Module(0, localizer, voltageSensor);
        module2 = new Module(1, localizer, voltageSensor);
        module3 = new Module(2, localizer, voltageSensor);
        module4 = new Module(3, localizer, voltageSensor);

        register(localizer, voltageSensor, module1, module2, module3, module4);
    }

    public void onStart() {
        module1.setSteerVelocity(1);
        module2.setSteerVelocity(1);
        module3.setSteerVelocity(1);
        module4.setSteerVelocity(1);
    }
}
