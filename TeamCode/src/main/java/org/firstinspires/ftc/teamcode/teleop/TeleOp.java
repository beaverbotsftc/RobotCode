package org.firstinspires.ftc.teamcode.teleop;

import com.seattlesolvers.solverslib.photon.PhotonCore;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Parallel;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Repeat;
import org.firstinspires.ftc.teamcode.beaver.command.premade.router.Router;
import org.firstinspires.ftc.teamcode.beaver.command.premade.router.Selector;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Score;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Control;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Module;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp
public class TeleOp extends CommandOpMode {
    Localizer localizer;
    VoltageSensor voltageSensor;

    Module module1;
    Module module2;
    Module module3;
    Module module4;

    Control control;

    Transfer transfer;
    Shooter shooter;

    public void onInit() {
        PhotonCore.experimental.setMaximumParallelCommands(8);
        PhotonCore.enable();
        localizer = new Localizer();
        voltageSensor = new VoltageSensor();
        module1 = new Module(0, localizer, voltageSensor);
        module2 = new Module(1, localizer, voltageSensor);
        module3 = new Module(2, localizer, voltageSensor);
        module4 = new Module(3, localizer, voltageSensor);

        transfer = new Transfer();
        shooter = new Shooter(voltageSensor);

        register(localizer, voltageSensor, module1, module2, module3, module4, transfer, shooter);
    }

    public void initPeriodic() {
        addData("Is ready", localizer.isReady());
    }

    public void onStart() {
        //telemetryUpdateWait = 20;

        control = new Control(localizer, module1, module2, module3, module4);

        register(control);

        transfer.setStopper(true);

        schedule(
                new Repeat(() -> {
                        Transform direction = new Transform(gamepad.getLeftY(), -gamepad.getLeftX(), -5 * gamepad.getRightX() * gamepad.getRightX() * gamepad.getRightX()).rotateLateral(-localizer.getPosition().getTheta());
                        if (direction.norm(1) > 1) direction = direction.unit(1);

                        control.setTargetTwist(direction.scale(gamepad.getRightTrigger()));
                    }
                ),
                new Router(new Selector(() -> gamepad.getRightBumper() ? 0 : 1),
                        new Score(transfer),
                        new Repeat(() -> transfer.setSpeed((gamepad.getLeftStickPressed() ? 1 : 0) + (gamepad.getRightStickPressed() ? -1 : 0)))
                )
        );
    }

    public void periodic() {
        addData("dt", getDt() * 1000);
        addData("GetRightX", gamepad.getRightX());
        shooter.setSpeed(300);
        shooter.setHood(0.8);
    }
}
