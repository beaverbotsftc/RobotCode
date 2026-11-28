package org.firstinspires.ftc.teamcode.subsystems.swerve;

import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedCRServo;
import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedMotor;
import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Beaver;
import org.firstinspires.ftc.teamcode.beaver.util.DoubleRing;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;

public class Module implements Subsystem {
    private static final String[] STEER_ACTUATOR_NAMES =   {"front left swervo",         "front right swervo",         "back left swervo",         "back right swervo"        };
    private static final String[] STEER_ENCODER_NAMES = {"front left swervo encoder", "front right swervo encoder", "back left swervo encoder", "back right swervo encoder"};
    private static final String[] PROPULSION_ACTUATOR_NAMES = {"front left drive", "front right drive", "back left drive", "back right drive"};

    private static final double[] STEER_ENCODER_OFFSETS = {0, 0, 0, 0};
    private static final double[] STEER_POWER_COEFFICIENTS = {1, 1, 1, 1};
    private static final double[] STEER_LATENCY = {0.034235675, 0.0475571875, 0.0404850625, 0.0364667125};
    private static final double[] STEER_POWER_TOLERANCE = {0.01, 0.01, 0.01, 0.01};
    private static final double[] PROPULSION_POWER_TOLERANCE = {0.01, 0.01, 0.01, 0.01};
    private static final double[] PROPULSION_POWER_COEFFICIENTS = {0.01, 0.01, 0.01, 0.01};
    private static final Transform[] WHEEL_POSITIONS = {
            Transform.FORWARD_LEFT,
            Transform.FORWARD_RIGHT,
            Transform.BACKWARD_LEFT,
            Transform.BACKWARD_RIGHT,
    };
    private static final double[] MASS_LOAD = {0.25, 0.25, 0.25, 0.25};
    private static final double[] CONTACT_PATCH_LENGTH = {1, 1, 1, 1};
    private static final double[] SPRING_CONSTANT_PARALLEL = {1, 1, 1, 1};
    private static final double[] SPRING_CONSTANT_PERPENDICULAR = {1, 1, 1, 1};
    private static final double[] RADIUS = {1, 1, 1, 1};

    private static final double[] ENCODER_ANGLE_COEFFICIENT = {1.95079477029, 1.95932798727, 1.95810950893, 1.95055824555};
    private static final double[] ENCODER_ANGLE_OFFSET = {-1.79842950985, -3.07398813953, -4.32566015554, -4.91776510616};


    private final CachedCRServo steerActuator;
    private final CachedMotor propultionActuator;
    private final AnalogInput steerEncoder;

    private final int i;

    private DoubleRing steerEncoderHistory;
    private DoubleRing steerVelocityHistory;
    private DoubleRing timeHistory;

    private double steerVelocity;



    public Module(int i) {
        this.i = i;

        steerActuator = new CachedCRServo(HardwareManager.claim(STEER_ACTUATOR_NAMES[i]), STEER_POWER_TOLERANCE[i]);
        steerEncoder = HardwareManager.claim(STEER_ENCODER_NAMES[i]);
        propultionActuator = new CachedMotor(HardwareManager.claim(PROPULSION_ACTUATOR_NAMES[i]), PROPULSION_POWER_TOLERANCE[i]);

        int history = (int) Math.ceil(2 * STEER_LATENCY[i] / CommandOpMode.getAverageDt());
        steerEncoderHistory = new DoubleRing(history);
        steerVelocityHistory = new DoubleRing(history);
        timeHistory = new DoubleRing(history);
    }

    public Transform getWheelPosition() {
        return WHEEL_POSITIONS[i];
    }

    public double getMassLoad() {
        return MASS_LOAD[i];
    }

    // rad/s
    public double getMaxSteerSpeed() {
        return 1 / STEER_POWER_COEFFICIENTS[i];
    }

    // rad/s
    public double getMinSteerSpeed() {
        return -1 / STEER_POWER_COEFFICIENTS[i];
    }

    // rad/s^2
    public double getMaxPropulsionAcceleration() {
        return 1 / PROPULSION_POWER_COEFFICIENTS[i];
    }

    // rad/s^2
    public double getMinPropulsionAcceleration() {
        return -1 / PROPULSION_POWER_COEFFICIENTS[i];
    }

    public double getContactPatchLength() {
        return CONTACT_PATCH_LENGTH[i];
    }
    public double getRadius() { return RADIUS[i]; }

    public double getSpringConstantParallel() {
        return SPRING_CONSTANT_PARALLEL[i];
    }

    public double getSpringConstantPerpendicular() {
        return SPRING_CONSTANT_PERPENDICULAR[i];
    }

    public double getPropulsionVelocity() {
        return propultionActuator.getVelocity();
    }

    public void setPropulsionAcceleration(double propulsionAcceleration) {
        propultionActuator.setPower(propulsionAcceleration * PROPULSION_POWER_COEFFICIENTS[i]);
    }

    private double getAngleFromEncoder() {
        return Beaver.modulus(ENCODER_ANGLE_COEFFICIENT[i] * steerEncoder.getVoltage() + ENCODER_ANGLE_OFFSET[i], 2 * Math.PI);
    }

    public double getAngle() {
        // TODO: Perhaps use an interpolated lookup table here
        return Beaver.modulus(
                steerEncoderHistory.get(-1) * 2 * Math.PI + STEER_ENCODER_OFFSETS[i]
                        + getPastSteerVelocity(CommandOpMode.getElapsed() - STEER_LATENCY[i]) * STEER_LATENCY[i],
                2 * Math.PI
        );
    }

    public void setSteerVelocity(double velocity) {
        steerVelocity = velocity;
        steerVelocityHistory.set(-1, velocity);
    }

    public double getSteerVelocity() {
        return steerVelocity;
    }

    public double getPastSteerVelocity(double time) {
        int index = timeHistory.binarySearch(time);
        if (index == timeHistory.getCount()) return steerVelocity;

        double before = timeHistory.get(index);
        double after = timeHistory.get(index + 1);
        if (index == timeHistory.getStoredCount() - 1) return steerVelocityHistory.get(index);

        double t = (time - before) / (after - before);

        return steerVelocityHistory.get(index + 1) * t + steerVelocityHistory.get(index) * (1 - t);
    }


    public void periodic() {
        // TODO: Voltage correction
        steerActuator.setPower(steerVelocity * STEER_POWER_COEFFICIENTS[i]);

        steerEncoderHistory.append(steerEncoder.getVoltage() / steerEncoder.getMaxVoltage());
        steerVelocityHistory.append(steerVelocity);
        timeHistory.append(CommandOpMode.getElapsed());
    }
}
