package org.firstinspires.ftc.teamcode.subsystems.swerve;

import org.apache.commons.math3.optim.linear.LinearConstraint;
import org.apache.commons.math3.optim.linear.LinearConstraintSet;
import org.apache.commons.math3.optim.linear.LinearObjectiveFunction;
import org.apache.commons.math3.optim.linear.NonNegativeConstraint;
import org.apache.commons.math3.optim.linear.Relationship;
import org.apache.commons.math3.optim.linear.SimplexSolver;
import org.apache.commons.math3.optim.nonlinear.scalar.GoalType;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;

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

    private Transform currentTwist;
    private Transform targetWrench;

    public Control(Module... modules) {
        this(Transform.FORWARD, modules);
    }

    public Control(Transform initial, Module... modules) {
        this.modules = modules.clone();
        this.currentTwist = initial;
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
            list.add(oneVariableConstraint(xSize, 2 * module + 0, Relationship.LEQ, modules[module].getMaxSteerSpeed()));
            list.add(oneVariableConstraint(xSize, 2 * module + 0, Relationship.GEQ, modules[module].getMinSteerSpeed()));
            list.add(oneVariableConstraint(xSize, 2 * module + 1, Relationship.LEQ, modules[module].getMaxPropulsionAcceleration()));
            list.add(oneVariableConstraint(xSize, 2 * module + 1, Relationship.GEQ, modules[module].getMinPropulsionAcceleration()));
        }

        double[][] A = ControlMath.A(
                    modules[0].getContactPatchLength(),
                    modules[1].getContactPatchLength(),
                    modules[2].getContactPatchLength(),
                    modules[3].getContactPatchLength(),
                    currentTwist.getTheta(),
                    targetWrench.getTheta(),
                    modules[0].getSpringConstantParallel(),
                    modules[0].getSpringConstantPerpendicular(),
                    modules[1].getSpringConstantParallel(),
                    modules[1].getSpringConstantPerpendicular(),
                    modules[2].getSpringConstantParallel(),
                    modules[2].getSpringConstantPerpendicular(),
                    modules[3].getSpringConstantParallel(),
                    modules[3].getSpringConstantPerpendicular(),
                    modules[0].getPropulsionVelocity(),
                    modules[1].getPropulsionVelocity(),
                    modules[2].getPropulsionVelocity(),
                    modules[3].getPropulsionVelocity(),
                    modules[0].getAngle(),
                    modules[1].getAngle(),
                    modules[2].getAngle(),
                    modules[3].getAngle(),
                    modules[0].getRadius(),
                    modules[1].getRadius(),
                    modules[2].getRadius(),
                    modules[3].getRadius(),
                    targetWrench.getX(),
                    targetWrench.getY(),
                    currentTwist.getX(),
                    currentTwist.getY(),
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
                currentTwist.getTheta(),
                b,
                modules[0].getSpringConstantParallel(),
                modules[0].getSpringConstantPerpendicular(),
                modules[1].getSpringConstantParallel(),
                modules[1].getSpringConstantPerpendicular(),
                modules[2].getSpringConstantParallel(),
                modules[2].getSpringConstantPerpendicular(),
                modules[3].getSpringConstantParallel(),
                modules[3].getSpringConstantPerpendicular(),
                modules[0].getPropulsionVelocity(),
                modules[1].getPropulsionVelocity(),
                modules[2].getPropulsionVelocity(),
                modules[3].getPropulsionVelocity(),
                modules[0].getAngle(),
                modules[1].getAngle(),
                modules[2].getAngle(),
                modules[3].getAngle(),
                modules[0].getRadius(),
                modules[1].getRadius(),
                modules[2].getRadius(),
                modules[3].getRadius(),
                currentTwist.getX(),
                currentTwist.getY(),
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
        LinearConstraintSet constraints = buildConstraints();
        double[] result = solver.optimize(objective, constraints, GoalType.MAXIMIZE, new NonNegativeConstraint(false)).getPoint();
        for (int i = 0; i < modules.length; i++) {
            double steerVelocity          = result[2 * i + 0];
            double propulsionAcceleration = result[2 * i + 1];
            modules[i].setSteerVelocity(steerVelocity);
            modules[i].setPropulsionAcceleration(propulsionAcceleration);
        }
    }

    @Override
    public Set<Subsystem> getDependencies() {
        return new HashSet<>(Arrays.asList(modules));
    }
}
