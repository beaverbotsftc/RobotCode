package org.firstinspires.ftc.teamcode.subsystems.swerve;

import org.apache.commons.math3.optim.linear.LinearConstraint;
import org.apache.commons.math3.optim.linear.LinearConstraintSet;
import org.apache.commons.math3.optim.linear.LinearObjectiveFunction;
import org.apache.commons.math3.optim.linear.NonNegativeConstraint;
import org.apache.commons.math3.optim.linear.Relationship;
import org.apache.commons.math3.optim.linear.SimplexSolver;
import org.apache.commons.math3.optim.nonlinear.scalar.GoalType;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Beaver;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/// This does everything in the local reference frame
public class Control implements Subsystem {
    private static final double b = 0.5;

    private final Module[] modules;
    private final int xSize;
    private final LinearObjectiveFunction objective;
    private final SimplexSolver solver = new SimplexSolver();

    private final Localizer localizer;
    private Transform targetWrench;

    public Control(Localizer localizer, Module... modules) {
        this.localizer = localizer;
        this.modules = modules.clone();
        this.targetWrench = Transform.ZERO;

        // steering speed 1, propulsion acceleration 1, steering speed 2, ..., K
        this.xSize = 2 * this.modules.length + 1;

        double[] objectiveCoefficients = new double[xSize];
        objectiveCoefficients[xSize - 1] = 1; // maximize K
        this.objective = new LinearObjectiveFunction(objectiveCoefficients, 0.0);
    }

    private LinearConstraintSet buildConstraints() {
        List<LinearConstraint> list = new ArrayList<>(4 * modules.length + 3);

        for (int module = 0; module < modules.length; module++) {
            double maxPropulsionAcceleration = modules[module].getMaxPropulsionAcceleration();
            double minPropulsionAcceleration = modules[module].getMinPropulsionAcceleration();
            double propulsionVelocity = modules[module].getPropulsionVelocity();

            list.add(oneVariableConstraint(xSize, 2 * module + 0, Relationship.LEQ, modules[module].getMaxSteerSpeed()));
            list.add(oneVariableConstraint(xSize, 2 * module + 0, Relationship.GEQ, modules[module].getMinSteerSpeed()));
            list.add(oneVariableConstraint(xSize, 2 * module + 1, Relationship.LEQ, Beaver.isPositive(propulsionVelocity) ? maxPropulsionAcceleration : -minPropulsionAcceleration));
            list.add(oneVariableConstraint(xSize, 2 * module + 1, Relationship.GEQ, Beaver.isPositive(propulsionVelocity) ? minPropulsionAcceleration : -maxPropulsionAcceleration));
        }

        double[][] A = ControlMath.A(
                    modules[0].getContactPatchLength(),
                    modules[1].getContactPatchLength(),
                    modules[2].getContactPatchLength(),
                    modules[3].getContactPatchLength(),
                    localizer.getLocalVelocity().getTheta(),
                    targetWrench.getTheta(),
                    modules[0].getSpringConstantParallel(),
                    modules[0].getSpringConstantPerpendicular(),
                    modules[1].getSpringConstantParallel(),
                    modules[1].getSpringConstantPerpendicular(),
                    modules[2].getSpringConstantParallel(),
                    modules[2].getSpringConstantPerpendicular(),
                    modules[3].getSpringConstantParallel(),
                    modules[3].getSpringConstantPerpendicular(),
                    Beaver.smoothAbs(modules[0].getPropulsionVelocity(), 0.01),
                    Beaver.smoothAbs(modules[1].getPropulsionVelocity(), 0.01),
                    Beaver.smoothAbs(modules[2].getPropulsionVelocity(), 0.01),
                    Beaver.smoothAbs(modules[3].getPropulsionVelocity(), 0.01),
                    modules[0].getAngle() + (Beaver.isNegative(modules[0].getPropulsionVelocity()) ? Math.PI : 0),
                    modules[1].getAngle() + (Beaver.isNegative(modules[1].getPropulsionVelocity()) ? Math.PI : 0),
                    modules[2].getAngle() + (Beaver.isNegative(modules[2].getPropulsionVelocity()) ? Math.PI : 0),
                    modules[3].getAngle() + (Beaver.isNegative(modules[3].getPropulsionVelocity()) ? Math.PI : 0),
                    modules[0].getRadius(),
                    modules[1].getRadius(),
                    modules[2].getRadius(),
                    modules[3].getRadius(),
                    targetWrench.getX(),
                    targetWrench.getY(),
                    localizer.getLocalVelocity().getX(),
                    localizer.getLocalVelocity().getY(),
                    modules[0].getWheelPosition().getX(),
                    modules[0].getWheelPosition().getY(),
                    modules[1].getWheelPosition().getX(),
                    modules[1].getWheelPosition().getY(),
                    modules[2].getWheelPosition().getX(),
                    modules[2].getWheelPosition().getY(),
                    modules[3].getWheelPosition().getX(),
                    modules[3].getWheelPosition().getY()
                );

        double[][] c = ControlMath.c(
                modules[0].getContactPatchLength(),
                modules[1].getContactPatchLength(),
                modules[2].getContactPatchLength(),
                modules[3].getContactPatchLength(),
                localizer.getLocalVelocity().getTheta(),
                b,
                modules[0].getSpringConstantParallel(),
                modules[0].getSpringConstantPerpendicular(),
                modules[1].getSpringConstantParallel(),
                modules[1].getSpringConstantPerpendicular(),
                modules[2].getSpringConstantParallel(),
                modules[2].getSpringConstantPerpendicular(),
                modules[3].getSpringConstantParallel(),
                modules[3].getSpringConstantPerpendicular(),
                Beaver.smoothAbs(modules[0].getPropulsionVelocity(), 0.01),
                Beaver.smoothAbs(modules[1].getPropulsionVelocity(), 0.01),
                Beaver.smoothAbs(modules[2].getPropulsionVelocity(), 0.01),
                Beaver.smoothAbs(modules[3].getPropulsionVelocity(), 0.01),
                modules[0].getAngle() + (Beaver.isNegative(modules[0].getPropulsionVelocity()) ? Math.PI : 0),
                modules[1].getAngle() + (Beaver.isNegative(modules[1].getPropulsionVelocity()) ? Math.PI : 0),
                modules[2].getAngle() + (Beaver.isNegative(modules[2].getPropulsionVelocity()) ? Math.PI : 0),
                modules[3].getAngle() + (Beaver.isNegative(modules[3].getPropulsionVelocity()) ? Math.PI : 0),
                modules[0].getRadius(),
                modules[1].getRadius(),
                modules[2].getRadius(),
                modules[3].getRadius(),
                localizer.getLocalVelocity().getX(),
                localizer.getLocalVelocity().getY(),
                modules[0].getWheelPosition().getX(),
                modules[0].getWheelPosition().getY(),
                modules[1].getWheelPosition().getX(),
                modules[1].getWheelPosition().getY(),
                modules[2].getWheelPosition().getX(),
                modules[2].getWheelPosition().getY(),
                modules[3].getWheelPosition().getX(),
                modules[3].getWheelPosition().getY()
        );

        for (int i = 0; i < 3; i++)
            list.add(new LinearConstraint(A[i], Relationship.EQ, c[i][0]));

        return new LinearConstraintSet(list);
    }

    private static LinearConstraint oneVariableConstraint(int numVars, int index, Relationship relationship, double bound) {
        double[] coefficients = new double[numVars];
        coefficients[index] = 1;
        return new LinearConstraint(coefficients, relationship, bound);
    }

    public void setTargetWrench(Transform targetWrench) {
        this.targetWrench = targetWrench;
    }

    @Override
    public void periodic() {
        if (targetWrench.approxEquals(Transform.ZERO)) {
            for (Module module : modules) {
                module.setSteerVelocity(0);
                module.setPropulsionAcceleration(0);
            }
            return;
        }
        if (localizer.getLocalVelocity().normSq(1) < 0.01) {
            // ai
            double[] angleDeltas = new double[modules.length];
            double[] driveSigns = new double[modules.length];
            double[] idealSpeeds = new double[modules.length];
            double maxIdealSpeed = 0.0;
            double maxAlignTime = 0.0;

            for (int module = 0; module < modules.length; module++) {
                Transform idealVelocity = targetWrench.lateral().add(
                        modules[module].getWheelPosition().perpendicular().scaleLateral(targetWrench.getTheta())
                );

                double speed = idealVelocity.norm();
                idealSpeeds[module] = speed;
                maxIdealSpeed = Math.max(maxIdealSpeed, speed);

                if (Beaver.isApproxZero(speed)) {
                    angleDeltas[module] = 0.0;
                    driveSigns[module] = 1.0;
                    continue;
                }

                double idealAngle = idealVelocity.heading();
                double angleDelta = Transform.normalizeAngle(idealAngle - modules[module].getAngle());

                // Shortest-path steering (never turn more than 90 deg)
                double driveSign = 1.0;
                if (Math.abs(angleDelta) > Math.PI / 2.0) {
                    angleDelta = Transform.normalizeAngle(angleDelta + Math.PI);
                    driveSign = -1.0;
                }

                angleDeltas[module] = angleDelta;
                driveSigns[module] = driveSign;

                double maxSteerSpeed = angleDelta >= 0
                        ? modules[module].getMaxSteerSpeed()
                        : modules[module].getMinSteerSpeed();

                maxAlignTime = Math.max(maxAlignTime, angleDelta / maxSteerSpeed);
            }

            // Clamps near-zero error to P-control and prevents 0/0 when already aligned
            double steerDuration = Math.max(maxAlignTime, 0.5);

            for (int module = 0; module < modules.length; module++) {
                modules[module].setSteerVelocity(angleDeltas[module] / steerDuration);

                if (maxIdealSpeed < 1e-6) {
                    modules[module].setPropulsionAcceleration(0.0);
                } else {
                    // cos^2 alignment weighting: minimal drive while turning, full drive once aligned
                    double alignWeight = Math.pow(Math.cos(angleDeltas[module]), 2);
                    double speedRatio = idealSpeeds[module] / maxIdealSpeed;
                    double directionalMaxAcc = driveSigns[module] > 0
                            ? modules[module].getMaxPropulsionAcceleration()
                            : modules[module].getMinPropulsionAcceleration();

                    // TODO slow down at the start
                    modules[module].setPropulsionAcceleration(
                            alignWeight * speedRatio * directionalMaxAcc
                    );
                }
            }
            return;
        }

        LinearConstraintSet constraints = buildConstraints();
        double[] result = solver.optimize(objective, constraints, GoalType.MAXIMIZE, new NonNegativeConstraint(false)).getPoint();
        for (int module = 0; module < modules.length; module++) {
            double propulsionVelocity = modules[module].getPropulsionVelocity();

            double steerVelocity          = result[2 * module + 0];
            double propulsionAcceleration = result[2 * module + 1];
            modules[module].setSteerVelocity(steerVelocity);
            modules[module].setPropulsionAcceleration(Beaver.signumZero(propulsionVelocity) * propulsionAcceleration);
        }
    }

    @Override
    public Set<Subsystem> getDependencies() {
        return new HashSet<>(Arrays.asList(modules));
    }
}
