package org.firstinspires.ftc.teamcode.subsystems.swerve;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Beaver;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

/// This does everything in the local reference frame
public class Control implements Subsystem {
    private static final double FEEDFORWARD_WEIGHT = 100;

    private final Module[] modules;

    private final Localizer localizer;

    private Transform targetTwist;

    double[] feedforwardSteering;
    double[] feedbackSteering;
    double[] steeringControl;

    public Control(Localizer localizer, Module... modules) {
        this.localizer = localizer;
        this.modules = modules.clone();
        this.targetTwist = Transform.ZERO;

        this.feedforwardSteering = new double[modules.length];
        this.feedbackSteering = new double[modules.length];
        this.steeringControl = new double[modules.length];
    }

    public void setTargetTwist(Transform targetTwist) {
        this.targetTwist = targetTwist;
    }

    @Override
    public void periodic() {
        if (targetTwist.approxEquals(Transform.ZERO)) {
            for (Module module : modules) {
                module.setSteerVelocity(0);
                module.setPropulsionForce(0);
            }
            return;
        }
        if (localizer.getLocalVelocity().approxEquals(Transform.ZERO)) {
            for (Module module : modules)
                module.setPropulsionForce(0.5);
        }

        double maxFeedforward = 0;
        double maxFeedback = 0;

        for (int i = 0; i < modules.length; i++) {
            // https://colab.research.google.com/drive/1ofWlZbAvxW8pC9NSe1fARY5IW9xyu1W2#scrollTo=7c456295
            double Vx = localizer.getLocalVelocity().getX();
            double Vy = localizer.getLocalVelocity().getY();
            double Omega = localizer.getLocalVelocity().getTheta();

            double V1x = targetTwist.getX();
            double V1y = targetTwist.getY();
            double Omega1 = targetTwist.getTheta();

            double wx = modules[i].getWheelPosition().getX();
            double wy = modules[i].getWheelPosition().getY();

            double phi = modules[i].getAngle();

            feedforwardSteering[i] = Beaver.safeDiv(-Omega * V1x * wx - Omega * V1y * wy + Omega1 * Vx * wx + Omega1 * Vy * wy - V1x * Vy + V1y * Vx, Omega * Omega * wx * wx + Omega * Omega * wy * wy - 2 * Omega * Vx * wy + 2 * Omega * Vy * wx + Vx * Vx + Vy * Vy);

            CommandOpMode.addData("ff" + i, feedforwardSteering[i]);

            // This is in units of radians and represents the difference between ideal angle and actual angle
            feedbackSteering[i] = Transform.normalizeAngle(-phi + Math.atan2(Omega * wx + Vy, -Omega * wy + Vx));

            CommandOpMode.addData("fb" + i, feedbackSteering[i]);

            maxFeedforward = Math.max(maxFeedforward, Math.abs(feedforwardSteering[i]));
            maxFeedback = Math.max(maxFeedback, Math.abs(feedbackSteering[i]));
        }

        double weightedMaxSteeringControl = 0;
        for (int i = 0; i < modules.length; i++) {
            steeringControl[i] = FEEDFORWARD_WEIGHT * Beaver.safeDiv(feedforwardSteering[i], maxFeedback) + feedbackSteering[i];
            double maxSteerSpeed = steeringControl[i] > 0 ? modules[i].getMaxSteerSpeed() : modules[i].getMinSteerSpeed();
            weightedMaxSteeringControl = Math.max(weightedMaxSteeringControl, Math.abs(steeringControl[i] / maxSteerSpeed));
        }

        for (int i = 0; i < modules.length; i++) {
            double steerVelocity = steeringControl[i] / weightedMaxSteeringControl;

            if (Math.abs(steerVelocity) * CommandOpMode.getAverageDt() * 10 > Math.abs(feedbackSteering[i])) steerVelocity = feedbackSteering[i] / (CommandOpMode.getAverageDt() * 10);
            modules[i].setSteerVelocity(steerVelocity);

            modules[i].setPropulsionForce(targetTwist.norm());
        }
    }

    @Override
    public Set<Subsystem> getDependencies() {
        return new HashSet<>(Arrays.asList(modules));
    }
}
