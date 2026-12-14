package org.firstinspires.ftc.teamcode.teleop;

import com.seattlesolvers.solverslib.photon.PhotonCore;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Repeat;
import org.firstinspires.ftc.teamcode.beaver.command.premade.router.Router;
import org.firstinspires.ftc.teamcode.beaver.command.premade.router.Selector;
import org.firstinspires.ftc.teamcode.beaver.util.Side;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Score;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Turret;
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
    Turret turret;

    Side side;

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
        turret = new Turret();

        side = Side.RED;

        register(localizer, voltageSensor, module1, module2, module3, module4);
    }

    public void initPeriodic() {
        addData("Is ready", localizer.isReady());
        addData("Side", side);

        if (gamepad.getXJustPressed())
            if (side == Side.RED) side = Side.BLUE;
            else side = Side.RED;
    }

    public void onStart() {
        //telemetryUpdateWait = 20;
        register(transfer, shooter, flower, turret);

        control = new Control(localizer, module1, module2, module3, module4);

        register(control);

        transfer.setStopper(true);

        if (side == Side.BLUE)
            localizer.setPosition(new Transform(-localizer.getPosition().getX(), -localizer.getPosition().getY(), localizer.getPosition().getTheta() + Math.PI));

        schedule(
                new Repeat(() -> flower.setOut(gamepad.getYPressedToggle())),
                new Repeat(() -> {
                        control.setDefense(gamepad.getX());
                        Transform direction = new Transform(gamepad.getLeftY(), -gamepad.getLeftX(), -3 * Math.signum(gamepad.getRightX()) * gamepad.getRightX() * gamepad.getRightX()).rotateLateral(gamepad.getDpadUpPressedToggle() ? (-localizer.getPosition().getTheta() + Math.PI / 2 * (side == Side.RED ? 1 : -1)) : 0);
                        if (gamepad.getAPressedToggle()) {
                            double targetHeading = Math.round(localizer.getPosition().getTheta() / Math.PI * 2) * Math.PI / 2;
                            direction = direction.withTheta((targetHeading - localizer.getPosition().getTheta()) * 2.1);
                        }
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
                    if (gamepad.getBJustPressed()) localizer.setPosition(localizer.getPosition().withTheta(side == Side.RED ? Math.PI / 2 : -Math.PI / 2));
                }),
                new Repeat(() -> {
                    if (gamepadAssistant.getLeftStickPressedToggle()) turret.setAngle(Math.PI);
                    turret.setAngle(localizer.getPosition().relativeAngleTo(new Transform(Math.copySign(0.4966807948, localizer.getPosition().getX()), 0.3354486814 * (side == Side.RED ? -1 : 1))));
                }),
                new Repeat(() -> localizer.setHiveAngles(
                        Math.PI / 6 * (gamepadAssistant.getDpadUp() ? 1 : -1),
                        Math.PI / 6 * (gamepadAssistant.getY() ? 1 : -1),
                        gamepadAssistant.getDpadUp() || gamepadAssistant.getDpadDown(),
                        gamepadAssistant.getY() || gamepadAssistant.getX()
                )),
                new Repeat(() -> voltageSensor.setOverrideSlowdown(gamepadAssistant.getRightBumper() && gamepadAssistant.getLeftBumper())),
                new Repeat(() -> {
                    if (gamepad.getDpadRight()) {
                        localizer.setPosition((side == Side.RED ? new Transform(1.5, -0.3, 0) : new Transform(-1.5, 0.3, Math.PI)));
                    }
                    if (gamepad.getDpadLeft()) {
                        localizer.setPosition((side == Side.BLUE ? new Transform(1.5, 0.3, 0) : new Transform(-1.5, -0.3, Math.PI)));
                    }
                })
        );
    }

    public void periodic() {
        addData("dt", getDt() * 1000);
        addData("GetRightX", gamepad.getRightX());
        addData("pos", localizer.getPosition());
        shooter.setSpeed(300);
        shooter.setHood(1);
    }
}
