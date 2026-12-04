package org.firstinspires.ftc.teamcode.subsystems.swerve;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Beaver;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;
import static java.lang.Math.*;

/// This does everything in the local reference frame
public class Control implements Subsystem {
    private static final double K_FEEDBACK = 10;
    private static final double K_FEEDFORWARD = 4;

    private final Module[] modules;

    private final Localizer localizer;

    private Transform currentTwist = Transform.FORWARD;
    private Transform targetTwist = Transform.ZERO;

    private double[] steerControl;

    public Control(Localizer localizer, Module... modules) {
        this.localizer = localizer;
        this.modules = modules.clone();

        this.steerControl = new double[modules.length];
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
        currentTwist = currentTwist.add(targetTwist.subtract(currentTwist).scale(K_FEEDFORWARD * CommandOpMode.getAverageDt()));

        if (currentTwist.approxEquals(Transform.ZERO, 1e-9)) {
            currentTwist = Transform.FORWARD;
        }
        // TODO: 180 flip trick

        double maxWeightedSteerControl = 0;

        for (int i = 0; i < modules.length; i++) {
            // https://colab.research.google.com/drive/1ofWlZbAvxW8pC9NSe1fARY5IW9xyu1W2
            double phi = modules[i].getAngle();
            CommandOpMode.addData("phi " + i, phi);
            
            double Vx_star_0 = currentTwist.getX();
            double Vy_star_0 = currentTwist.getY();
            double Omega_star_0 = currentTwist.getTheta();

            double Vx_star_1 = targetTwist.getX();
            double Vy_star_1 = targetTwist.getY();
            double Omega_star_1 = targetTwist.getTheta();

            double wx = modules[i].getWheelPosition().getX();
            double wy = modules[i].getWheelPosition().getY();

            double feedback = Transform.normalizeAngle(-phi + Math.atan2(Omega_star_0 * wx + Vy_star_0, -Omega_star_0 * wy + Vx_star_0));
            double feedforward = Beaver.safeDiv((-Omega_star_0 * wx - Vy_star_0) * (-Vx_star_0 + Vx_star_1 + wy * (Omega_star_0 - Omega_star_1)), (Omega_star_0 * wx + Vy_star_0) * (Omega_star_0 * wx + Vy_star_0) + (-Omega_star_0 * wy + Vx_star_0) * (-Omega_star_0 * wy + Vx_star_0))
                               + Beaver.safeDiv((-Omega_star_0 * wy + Vx_star_0) * (-Vy_star_0 + Vy_star_1 + wx * (-Omega_star_0 + Omega_star_1)), (Omega_star_0 * wx + Vy_star_0) * (Omega_star_0 * wx + Vy_star_0) + (-Omega_star_0 * wy + Vx_star_0) * (-Omega_star_0 * wy + Vx_star_0));

            steerControl[i] = K_FEEDBACK * feedback + K_FEEDFORWARD * feedforward;

            if (steerControl[i] < 0)
                maxWeightedSteerControl = Math.max(maxWeightedSteerControl, Math.abs(steerControl[i] / modules[i].getMinSteerSpeed()));
            else
                maxWeightedSteerControl = Math.max(maxWeightedSteerControl, Math.abs(steerControl[i] / modules[i].getMaxSteerSpeed()));
        }

        for (int i = 0; i < modules.length; i++) {
            double steerVelocity = steerControl[i];
            if (maxWeightedSteerControl > 1)
                if (steerVelocity < 0)
                    steerVelocity = steerControl[i] / maxWeightedSteerControl;
                else
                    steerVelocity = steerControl[i] / maxWeightedSteerControl;

            modules[i].setSteerVelocity(steerVelocity);

            // TODO: Traction control
            modules[i].setPropulsionForce(targetTwist.norm(1) * 0.4);
        }
    }

    @Override
    public Set<Subsystem> getDependencies() {
        return new HashSet<>(Arrays.asList(modules));
    }
}
