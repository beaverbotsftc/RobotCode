package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.premade.First;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Instant;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Repeat;
import org.firstinspires.ftc.teamcode.beaver.command.premade.RunUntil;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Sequential;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Wait;
import org.firstinspires.ftc.teamcode.beaver.util.Beaver;
import org.firstinspires.ftc.teamcode.beaver.util.PIDF;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Score;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Control;
import org.firstinspires.ftc.teamcode.subsystems.swerve.Module;

import java.util.function.DoubleUnaryOperator;

@Autonomous
public class Autonomous1 extends CommandOpMode {
    Module module1;
    Module module2;
    Module module3;
    Module module4;

    Localizer localizer;
    VoltageSensor voltageSensor;

    Transfer transfer;
    Shooter shooter;
    Flower flower;

    Control control;

    PIDF xPidf = new PIDF(new PIDF.K(1, 0, 0, new double[]{}, 0, 10, 1, 0, 0.1));
    PIDF yPidf = new PIDF(new PIDF.K(1, 0, 0, new double[]{}, 0, 10, 1, 0, 0.1));
    PIDF thetaPidf = new PIDF(new PIDF.K(0.5, 1, 0, new double[]{}, 0, 10, 1, 0, 0.1));

    private double s(double x) {
        if (x <= 0) return 0;
        if (x >= 1) return 1;
        // 1/0 -> infinity; exp(-1/0) -> 0
        return Math.exp(-1 / x) / (Math.exp(-1 / x) + Math.exp(-1 / (1 - x)));
    }

    DoubleUnaryOperator x = t -> 1.5 + 3.25 / (2 * s(t) * s(t) + 1) - 3.25;
    DoubleUnaryOperator y = t -> -0.3 + 1.3 / (6 * s(t) + 1) - 1.3;

    @Override
    public void onInit() {
        voltageSensor = new VoltageSensor();
        localizer = new Localizer();
        localizer.reset();

        module1 = new Module(0, localizer, voltageSensor);
        module2 = new Module(1, localizer, voltageSensor);
        module3 = new Module(2, localizer, voltageSensor);
        module4 = new Module(3, localizer, voltageSensor);

        control = new Control(localizer, module1, module2, module3, module4);

        shooter = new Shooter(voltageSensor);
        transfer = new Transfer();
        transfer.setStopper(false);
        shooter.setHood(1);
        flower = new Flower();
        flower.setOut(false);

        localizer.setPosition(new Transform(x.applyAsDouble(0), y.applyAsDouble(0), Math.PI));
        Localizer.noResetOnInit();

        register(voltageSensor, localizer, module1, module2, module3, module4, control, shooter, transfer, flower);
    }

    @Override
    public void initPeriodic() {
        addData("Pos", localizer.getPosition());
        addData("Ready", localizer.isReady());
        addData("Start", new Transform(
                x.applyAsDouble(0),
                y.applyAsDouble(0)
        ));
        addData("Middle", new Transform(
                x.applyAsDouble(0.5),
                y.applyAsDouble(0.5)
        ));
        addData("End", new Transform(
                x.applyAsDouble(1),
                y.applyAsDouble(1)
        ));
    }

    @Override
    public void onStart() {
        schedule(
                new Sequential(
                        new Sequential(
                                new Instant(() -> shooter.setSpeed(300)),
                                new Wait(5),
                                new RunUntil(
                                        new Wait(10),
                                        new Score(transfer)
                                )
                        ),
                        new Instant(() -> start = getElapsed()),
                        new Repeat(() -> {
                            Transform position = localizer.getPosition();
                            control.setTargetTwist(
                                    new Transform(
                                            xPidf.update(x.applyAsDouble((getElapsed() - start) / 5) - position.getX(), new double[]{}, getDt()),
                                            yPidf.update(y.applyAsDouble((getElapsed() - start) / 5) - position.getY(), new double[]{}, getDt()),
                                            thetaPidf.update(Math.PI - position.getTheta(), new double[]{}, getDt())
                                    ).rotateLateral(-position.getTheta())
                            );
                        })
                )
        );
    }

    double start;

    public void periodic() {
        addData("y", localizer.getPosition().getX());
        addData("x", localizer.getPosition().getY());
        addData("th", localizer.getPosition().getTheta());
        addData("X", x.applyAsDouble((getElapsed() - start) / 5));
        addData("Y", y.applyAsDouble((getElapsed() - start) / 5));
        addData("t", (getElapsed() - start) / 5);
    }
}
