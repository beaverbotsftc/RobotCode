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
    private static final double K_FEEDFORWARD = 6;

    private final Module[] modules;

    private final Localizer localizer;

    private Transform currentTwist = Transform.ZERO;
    private Transform targetTwist = Transform.ZERO;
    private boolean flipped = false;
    private boolean defense = false;

    private double[] steerControl;

    public Control(Localizer localizer, Module... modules) {
        this.localizer = localizer;
        this.modules = modules.clone();

        this.steerControl = new double[modules.length];
    }

    public void setTargetTwist(Transform targetTwist) {
        this.targetTwist = targetTwist;
    }

    public void setDefense(boolean defense) {
        this.defense = defense;
    }

    private double flip(double x) {
        if (flipped) return -x;
        return x;
    }

    private double flipAngle(double theta) {
        if (flipped) return Transform.normalizeAngle(theta + Math.PI);
        return theta;
    }

    private Transform flip(Transform x) {
        if (flipped) return x.scale(-1);
        return x;
    }

    @Override
    public void periodic() {
        if (defense) {
            currentTwist = Transform.ZERO;
            for (Module module : modules) {
                module.setPropulsionForce(0);
                module.setSteerVelocity(K_FEEDBACK * (module.getWheelPosition().angleTo(Transform.ZERO) - module.getAngle()));
            }
            return;
        }

        if (targetTwist.approxEquals(Transform.ZERO)) {
            for (Module module : modules) {
                module.setSteerVelocity(0);
                module.setPropulsionForce(0);
            }
            return;
        }

        if (currentTwist.approxEquals(Transform.ZERO, 1e-9)) {
            // From https://www.desmos.com/calculator/f5paukjgz7
            double aa = 0;
            double bb = 0;
            double ab = 0;
            double ac = 0;
            double bc = 0;

            for (Module module : modules) {
                Transform v = Transform.FORWARD.rotateLateral(module.getAngle());
                double a = v.getX();
                double b = v.getY();
                double c = -v.dot(module.getWheelPosition());

                aa += a * a;
                bb += b * b;
                ab += a * b;
                ac += a * c;
                bc += b * c;
            }

            if (Beaver.isApproxZero(ab * ab - aa * bb)) {
                currentTwist = Transform.FORWARD.rotateLateral(modules[0].getAngle());
            } else {
                Transform ICR = new Transform(
                        (bb * ac - ab * bc) / (ab * ab - aa * bb),
                        (aa * bc - ab * ac) / (ab * ab - aa * bb)
                );

                // Scale doesn't matter, pick a scale
                currentTwist = new Transform(ICR.perpendicular().scale(-1), 1);
            }
        }

        if (flip(currentTwist).dot(targetTwist, 1) < 0) {
            flipped = !flipped;
        }

        double maxWeightedSteerControl = 0;

        for (int i = 0; i < modules.length; i++) {
            // https://colab.research.google.com/drive/1ofWlZbAvxW8pC9NSe1fARY5IW9xyu1W2
            double phi = flipAngle(modules[i].getProjectedAngle());
            CommandOpMode.addData("phi " + i, phi);
            
            double Vx_star_0 = flip(currentTwist.getX());
            double Vy_star_0 = flip(currentTwist.getY());
            double Omega_star_0 = flip(currentTwist.getTheta());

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
            if (steerVelocity < 0)
                steerVelocity = steerControl[i] / Math.max(1, maxWeightedSteerControl);
            else
                steerVelocity = steerControl[i] / Math.max(1, maxWeightedSteerControl);

            modules[i].setSteerVelocity(steerVelocity);

            // TODO: Traction control
            modules[i].setPropulsionForce(flip(targetTwist.norm(1) * 1));
        }

        currentTwist = currentTwist.add(flip(targetTwist).subtract(currentTwist).scale(K_FEEDFORWARD * CommandOpMode.getAverageDt() / Math.max(1, maxWeightedSteerControl)));
    }

    @Override
    public Set<Subsystem> getDependencies() {
        return new HashSet<>(Arrays.asList(modules));
    }
}
