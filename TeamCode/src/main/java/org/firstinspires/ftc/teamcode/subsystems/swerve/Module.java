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
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;

public class Module implements Subsystem {
    private static final String[] STEER_ACTUATOR_NAME =   {"front left swervo",         "front right swervo",         "back left swervo",         "back right swervo"        };
    private static final String[] STEER_ENCODER_NAME = {"front left swervo encoder", "front right swervo encoder", "back left swervo encoder", "back right swervo encoder"};
    private static final String[] PROPULSION_ACTUATOR_NAME = {"front left drive", "front right drive", "back left drive", "back right drive"};


    // From https://www.desmos.com/calculator/u6bq0cdtqv
    // a in a/(2000pi/v-c)+b
    private static final double[] STEER_POWER_SCALAR = {40.4547549829, 43.0674282162, 42.4319912052, 57.7170659849};
    // b in a/(2000pi/v-c)+b
    private static final double[] STEER_POWER_AT_MIN_VELOCITY = {0.0412335069004, 0.0443593023531, 0.0426460907687, 0.0465615481391};
    // c in a/(2000pi/v-c)+b
    private static final double[] STEER_POWER_MIN_PERIOD = {402.005864068, 416.392676787, 392.68937457, 402.868365719};

    // From https://www.desmos.com/calculator/q65uumhjfm
    private static final double[] STEER_LATENCY = {0.034235675, 0.0475571875, 0.0404850625, 0.0364667125};

    private static final double[] STEER_POWER_TOLERANCE = {0.01, 0.01, 0.01, 0.01};

    private static final double[] PROPULSION_POWER_TOLERANCE = {0.01, 0.01, 0.01, 0.01};

    // eta in V = (G * J * R / k_t) * Omega_dot + G * (k_e + b * R / k_t) * Omega + (R / (eta * G * k_t)) * tau
    private static final double[] PROPULSION_POWER_GEARBOX_EFFICIENCY = {1, 1, 1, 1};
    // G in V = (G * J * R / k_t) * Omega_dot + G * (k_e + b * R / k_t) * Omega + (R / (eta * G * k_t)) * tau
    private static final double[] PROPULSION_POWER_GEAR_RATIO = {58, 58, 58, 58};
    // R in V = (G * J * R / k_t) * Omega_dot + G * (k_e + b * R / k_t) * Omega + (R / (eta * G * k_t)) * tau
    private static final double[] PROPULSION_POWER_RESISTANCE = {1.09, 1.09, 1.09, 1.09};
    // k_e in V = (G * J * R / k_t) * Omega_dot + G * (k_e + b * R / k_t) * Omega + (R / (eta * G * k_t)) * tau
    private static final double[] PROPULSION_POWER_BACK_EMF = {0.0189, 0.0189, 0.0189, 0.0189};
    // k_t in V = (G * J * R / k_t) * Omega_dot + G * (k_e + b * R / k_t) * Omega + (R / (eta * G * k_t)) * tau
    private static final double[] PROPULSION_POWER_TORQUE = {0.0178, 0.0178, 0.0178, 0.0178};
    // b in V = (G * J * R / k_t) * Omega_dot + G * (k_e + b * R / k_t) * Omega + (R / (eta * G * k_t)) * tau
    private static final double[] PROPULSION_POWER_DRAG = {0.0000086, 0.0000086, 0.0000086, 0.0000086};
    // I in V = (G * J * R / k_t) * Omega_dot + G * (k_e + b * R / k_t) * Omega + (R / (eta * G * k_t)) * tau
    private static final double[] PROPULSION_POWER_INERTIA = {0.0000065, 0.0000065, 0.0000065, 0.0000065};

    private static final double[] PROPULSION_TICKS_PER_REVOLUTION = {28, 28, 28, 28};

    private static final Transform[] WHEEL_POSITIONS = {
            Transform.FORWARD_LEFT.scaleLateral(0.127),
            Transform.FORWARD_RIGHT.scaleLateral(0.127),
            Transform.BACKWARD_LEFT.scaleLateral(0.127),
            Transform.BACKWARD_RIGHT.scaleLateral(0.127),
    };

    private static final double[] MASS_LOAD = {1.22, 1.22, 1.22, 1.22};

    private static final double[] CONTACT_PATCH_LENGTH = {0.01905, 0.01905, 0.01905, 0.01905};

    private static final double[] SPRING_CONSTANT_PARALLEL = {1, 1, 1, 1};
    private static final double[] SPRING_CONSTANT_PERPENDICULAR = {1, 1, 1, 1};

    private static final double[] RADIUS = {0.063/2, 0.063/2, 0.063/2, 0.063/2};

    // From https://www.desmos.com/calculator/epqxgvjcss
    private static final double[] ENCODER_ANGLE_COEFFICIENT = {1.95079477029, 1.95932798727, 1.95810950893, 1.95055824555};
    private static final double[] ENCODER_ANGLE_OFFSET = {-1.79842950985, -3.07398813953, -4.32566015554, -4.91776510616};


    private final CachedCRServo steerActuator;
    private final CachedMotor propultionActuator;
    private final AnalogInput steerEncoder;

    private final Localizer localizer;
    private final VoltageSensor voltageSensor;

    private final int i;

    private DoubleRing steerEncoderHistory;
    private DoubleRing steerVelocityHistory;
    private DoubleRing timeHistory;

    private double steerVelocity;
    private double propulsionAcceleration;




    public Module(int i, Localizer localizer, VoltageSensor voltageSensor) {
        this.i = i;

        steerActuator = new CachedCRServo(HardwareManager.claim(STEER_ACTUATOR_NAME[i]), STEER_POWER_TOLERANCE[i]);
        steerEncoder = HardwareManager.claim(STEER_ENCODER_NAME[i]);
        propultionActuator = new CachedMotor(HardwareManager.claim(PROPULSION_ACTUATOR_NAME[i]), PROPULSION_POWER_TOLERANCE[i]);

        int history = (int) Math.ceil(5 * STEER_LATENCY[i] / CommandOpMode.getAverageDt());
        steerEncoderHistory = new DoubleRing(history);
        steerVelocityHistory = new DoubleRing(history);
        timeHistory = new DoubleRing(history);

        this.localizer = localizer;
        this.voltageSensor = voltageSensor;
    }

    public Transform getWheelPosition() {
        return WHEEL_POSITIONS[i];
    }

    public double getMassLoad() {
        return MASS_LOAD[i];
    }

    // rad/s
    public double getMaxSteerSpeed() {
        return 2000 * Math.PI / (STEER_POWER_SCALAR[i] / (1 - STEER_POWER_AT_MIN_VELOCITY[i]) + STEER_POWER_MIN_PERIOD[i]);
    }

    // rad/s
    public double getMinSteerSpeed() {
        return -getMaxSteerSpeed();
    }

    // rad/s^2
    public double getMaxPropulsionAcceleration() {
        return getPropulsionAcceleration(voltageSensor.getVoltage());
    }

    // rad/s^2
    public double getMinPropulsionAcceleration() {
        return getPropulsionAcceleration(-voltageSensor.getVoltage());
    }

    public double getPropulsionVelocity() {
        return 2 * Math.PI * propultionActuator.getVelocity() / PROPULSION_TICKS_PER_REVOLUTION[i] / PROPULSION_POWER_GEAR_RATIO[i];
    }

    public double getLoadTorque() {
        // https://colab.research.google.com/drive/1ofWlZbAvxW8pC9NSe1fARY5IW9xyu1W2#scrollTo=g0MjlaaSlYRJ
        // The wheels act like springs, so forces $\vec{F}_i$ are generated on each one. Assume that the displacement $x$ along the wheel relative to the ground is $\vec{d}_i(x)$ (in the local wheel frame). Define $v_i^\ast=\omega_i r_i$ to be how quickly the wheel is spinning (this could be different from $v_\parallel$). Know that it takes $t(x) = \frac{x}{v^\ast}$ to get there relative to the wheel from $x=0$. Therefore, $\vec{\delta}(x) = t(x) (\vec{v}' - v^\ast \hat{\imath})$, and ${\vec{F}_s}_i' = -\displaystyle\int_0^L \vec{\delta}_i(x) \circ \vec{k}_i \mathrm{d} x$ ($\circ$ represents the Hadamard product). Translating it back into the robot's frame yields ${\vec{F}_s}_i = \mathbf{R}_{\phi_i} {\vec{F}_s}_i'$.

        double omegaWheel = getPropulsionVelocity(); // rad/s (output shaft)
        double r = RADIUS[i];
        double vStarAbs = Math.abs(omegaWheel) * r;

        double phi = getAngle() + (omegaWheel < 0 ? Math.PI : 0.0);
        double cos = Math.cos(phi);
        double sin = Math.sin(phi);

        // Velocity of this wheel hub in the robot frame: v_hub = v_robot + omega_robot x p_wheel
        Transform pos = getWheelPosition();
        double vxRobot = localizer.getLocalVelocity().getX() - localizer.getLocalVelocity().getTheta() * pos.getY();
        double vyRobot = localizer.getLocalVelocity().getY() + localizer.getLocalVelocity().getTheta() * pos.getX();

        // Rotate hub velocity into the local wheel frame (R_{-phi} * v_hub)
        double vParallel = cos * vxRobot + sin * vyRobot;

        double L = CONTACT_PATCH_LENGTH[i];
        double fParallelLocal = -(L * L) /  Beaver.nonzero(2.0 * vStarAbs, 0.01)
                * SPRING_CONSTANT_PARALLEL[i] * (vParallel - vStarAbs);

        // Resisting torque felt by the drive motor output shaft (N*m)
        return Beaver.signumZero(omegaWheel) * r * fParallelLocal;
    }

    public double getRequiredPropulsionVoltage(double acceleration) {
        double eta = PROPULSION_POWER_GEARBOX_EFFICIENCY[i];
        double G = PROPULSION_POWER_GEAR_RATIO[i];
        double R = PROPULSION_POWER_RESISTANCE[i];
        double k_e = PROPULSION_POWER_BACK_EMF[i];
        double k_t = PROPULSION_POWER_TORQUE[i];
        double b = PROPULSION_POWER_DRAG[i];
        double J = PROPULSION_POWER_INERTIA[i];

        double omega = getPropulsionVelocity();
        double tau = getLoadTorque();

        return (G * J * R / k_t) * acceleration
                + G * (k_e + b * R / k_t) * omega
                + (R / (eta * G * k_t)) * tau;
    }

    public double getPropulsionAcceleration(double voltage) {
        double eta = PROPULSION_POWER_GEARBOX_EFFICIENCY[i];
        double G = PROPULSION_POWER_GEAR_RATIO[i];
        double R = PROPULSION_POWER_RESISTANCE[i];
        double k_e = PROPULSION_POWER_BACK_EMF[i];
        double k_t = PROPULSION_POWER_TORQUE[i];
        double b = PROPULSION_POWER_DRAG[i];
        double J = PROPULSION_POWER_INERTIA[i];

        double omega = getPropulsionVelocity();
        double tau = getLoadTorque();

        return (voltage - G * (k_e + b * R / k_t) * omega - (R / (eta * G * k_t)) * tau)
                / (G * J * R / k_t);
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

    private double getAngleFromVoltage(double voltage) {
        return Beaver.modulus(ENCODER_ANGLE_COEFFICIENT[i] * voltage + ENCODER_ANGLE_OFFSET[i], 2 * Math.PI);
    }

    public double getAngle() {
        // TODO: Account for latency
        return Beaver.modulus(
                getAngleFromVoltage(steerEncoder.getVoltage()),
                2 * Math.PI
        );
    }

    public void setSteerVelocity(double velocity) {
        steerVelocity = velocity;
        steerVelocityHistory.set(-1, velocity);
    }

    public void setPropulsionAcceleration(double acceleration) {
        propulsionAcceleration = acceleration;
    }

    public double getSteerVelocity() {
        return steerVelocity;
    }

    public double getPastSteerVelocity(double time) {
        int index = timeHistory.binarySearch(time);
        if (index == timeHistory.getCount()) return steerVelocity;
        if (index == timeHistory.getStoredCount() - 1) return steerVelocityHistory.get(index);

        double before = timeHistory.get(index);
        double after = timeHistory.get(index + 1);

        double t = (time - before) / (after - before);

        return steerVelocityHistory.get(index + 1) * t + steerVelocityHistory.get(index) * (1 - t);
    }


    public void periodic() {
        if (Beaver.isApproxZero(steerVelocity))
            steerActuator.setPower(0);
        else
            steerActuator.setPower(0.3 * Math.copySign(STEER_POWER_SCALAR[i] / (2000 * Math.PI / Math.abs(steerVelocity) - STEER_POWER_MIN_PERIOD[i]) + STEER_POWER_AT_MIN_VELOCITY[i], steerVelocity));
        propultionActuator.setPower(0.5 * getRequiredPropulsionVoltage(propulsionAcceleration) / voltageSensor.getVoltage());

        steerEncoderHistory.append(steerEncoder.getVoltage());
        steerVelocityHistory.append(steerVelocity);
        timeHistory.append(CommandOpMode.getElapsed());
    }
}
