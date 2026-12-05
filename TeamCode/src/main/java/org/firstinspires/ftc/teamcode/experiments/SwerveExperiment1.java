package org.firstinspires.ftc.teamcode.experiments;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.photon.PhotonCore;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Repeat;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Control;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Module;

@Autonomous
public class SwerveExperiment1 extends CommandOpMode {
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

    public void initPeriodic() {
        addData("Is ready", localizer.isReady());
    }

    public void onStart() {
        //telemetryUpdateWait = 20;

        control = new Control(localizer, module1, module2, module3, module4);

        register(control);

        schedule(
                new Repeat(() -> {
                        Transform direction = new Transform(gamepad.getLeftY(), -gamepad.getLeftX(), -5 * gamepad.getRightX() * gamepad.getRightX() * gamepad.getRightX()).rotateLateral(-localizer.getPosition().getTheta());
                        if (direction.norm(1) > 1) direction = direction.unit(1);

                        control.setTargetTwist(direction.scale(gamepad.getRightTrigger()));
                    }
                )
        );
    }

    public void periodic() {
        addData("dt", getDt() * 1000);
        addData("GetRightX", gamepad.getRightX());
    }
}
