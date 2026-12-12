package org.firstinspires.ftc.teamcode.teleop;

import com.seattlesolvers.solverslib.photon.PhotonCore;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Cycle;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Instant;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Parallel;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Repeat;
import org.firstinspires.ftc.teamcode.beaver.command.premade.WaitUntil;
import org.firstinspires.ftc.teamcode.beaver.command.premade.router.Router;
import org.firstinspires.ftc.teamcode.beaver.command.premade.router.Selector;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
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
    Flower flower;

    public void onInit() {
        PhotonCore.experimental.setMaximumParallelCommands(8);
        PhotonCore.enable();
        localizer = new Localizer();
        localizer.reset();
        voltageSensor = new VoltageSensor();
        module1 = new Module(0, localizer, voltageSensor);
        module2 = new Module(1, localizer, voltageSensor);
        module3 = new Module(2, localizer, voltageSensor);
        module4 = new Module(3, localizer, voltageSensor);

        transfer = new Transfer();
        shooter = new Shooter(voltageSensor);
        flower = new Flower();

        register(localizer, voltageSensor, module1, module2, module3, module4, transfer, shooter, flower);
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
                new Repeat(() -> flower.setOut(gamepad.getYPressedToggle())),
                new Repeat(() -> {
                        control.setDefense(gamepad.getX());
                        Transform direction = new Transform(gamepad.getLeftY(), -gamepad.getLeftX(), -3 * Math.signum(gamepad.getRightX()) * gamepad.getRightX() * gamepad.getRightX()).rotateLateral(-localizer.getPosition().getTheta());
                        if (direction.norm(1) > 1) direction = direction.unit(1);

                        control.setTargetTwist(direction.scale(gamepad.getRightTrigger() + 0.3 * gamepad.getLeftTrigger() + 0.1));
                    }
                ),
                new Router(new Selector(() -> {
                    if (gamepad.getRightBumper()) return 1;
                    return 0;
                }),
                    new Repeat(() -> transfer.setSpeed((gamepad.getLeftStickPressedToggle() ? 1 : 0) + (gamepad.getRightStickPressed() ? -1.3 : 0))),
                    new Score(transfer)
                ),
                new Repeat(() -> {
                    if (gamepad.getBJustPressed()) localizer.setPosition(new Transform(localizer.getPosition().getX(), localizer.getPosition().getY(), 0));
                })
        );
    }

    public void periodic() {
        addData("dt", getDt() * 1000);
        addData("GetRightX", gamepad.getRightX());
        shooter.setSpeed(300);
        shooter.setHood(1);
    }
}
