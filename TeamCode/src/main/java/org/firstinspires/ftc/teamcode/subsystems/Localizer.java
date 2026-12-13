package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Assets;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;

public class Localizer implements Subsystem {
    private OctoQuad octoquad;

    private static final int DEADWHEEL_PORT_X = 6;
    private static final int DEADWHEEL_PORT_Y = 7;
    private static final OctoQuad.EncoderDirection DEADWHEEL_X_DIR = OctoQuad.EncoderDirection.REVERSE;
    private static final OctoQuad.EncoderDirection DEADWHEEL_Y_DIR = OctoQuad.EncoderDirection.FORWARD;
    private static final float X_TICKS_PER_MM = 19.89436789f;
    private static final float Y_TICKS_PER_MM = 19.89436789f;
    private static final float TCP_OFFSET_X_MM = 0f;
    private static final float TCP_OFFSET_Y_MM = -110f;
    private static final float IMU_SCALAR = 1.0183f;

    private static boolean resetOnInit = true;

    private Limelight3A limelight;
    private LLResult lastResult;

    private Transform rawPosition = Transform.ZERO;
    private Transform rawVelocity = Transform.ZERO;

    private Transform position = Transform.ZERO;
    private Transform velocity = Transform.ZERO;

    private Transform offset = Transform.ZERO;

    private double redAngle;
    private double blueAngle;
    private boolean useRed;
    private boolean useBlue;

    public Localizer() {
        octoquad = HardwareManager.claim("octoquad");

        octoquad.setSingleEncoderDirection(DEADWHEEL_PORT_X, DEADWHEEL_X_DIR);
        octoquad.setSingleEncoderDirection(DEADWHEEL_PORT_Y, DEADWHEEL_Y_DIR);
        octoquad.setLocalizerPortX(DEADWHEEL_PORT_X);
        octoquad.setLocalizerPortY(DEADWHEEL_PORT_Y);
        octoquad.setLocalizerCountsPerMM_X(X_TICKS_PER_MM);
        octoquad.setLocalizerCountsPerMM_Y(Y_TICKS_PER_MM);
        octoquad.setLocalizerTcpOffsetMM_X(TCP_OFFSET_X_MM);
        octoquad.setLocalizerTcpOffsetMM_Y(TCP_OFFSET_Y_MM);
        octoquad.setLocalizerImuHeadingScalar(IMU_SCALAR);
        octoquad.setLocalizerVelocityIntervalMS((int) (CommandOpMode.getAverageDt() * 1000));
        octoquad.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);

        if (resetOnInit) reset();
        yesResetOnInit();

        limelight = HardwareManager.claim("localization limelight");
        limelight.uploadPython(Assets.read("localization.py"), 9);
        limelight.pipelineSwitch(9);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    public boolean isReady() {
        return octoquad.getLocalizerStatus() == OctoQuad.LocalizerStatus.RUNNING;
    }

    public void setHiveAngles(double redAngle, double blueAngle, boolean useRed, boolean useBlue) {
        this.redAngle = redAngle;
        this.blueAngle = blueAngle;
        this.useRed = useRed;
        this.useBlue = useBlue;
    }

    public void periodic() {
        if (!isReady()) return;

        OctoQuad.LocalizerDataBlock localizerData = octoquad.readLocalizerData();
        if (!localizerData.crcOk) {
            double dt = CommandOpMode.getDt();
            rawPosition = rawPosition.add(rawVelocity.scale(dt));
            position = position.add(velocity.scale(dt));
            return;
        }

        rawPosition = new Transform(
                (double) localizerData.posX_mm / 1000,
                (double) localizerData.posY_mm / 1000,
                localizerData.heading_rad
        );
        rawVelocity = new Transform(
                (double) localizerData.velX_mmS / 1000,
                (double) localizerData.velY_mmS / 1000,
                localizerData.velHeading_radS
        );

        position = offset.compose(rawPosition);
        velocity = rawVelocity.toGlobalVelocity(offset);

        if (useRed || useBlue) {
            limelight.updatePythonInputs(getPosition().getTheta() + Math.PI, redAngle, blueAngle, (useRed ? 0b01 : 0) + (useBlue ? 0b10 : 0), 0, 0, 0, 0);
            LLResult result = limelight.getLatestResult();
            if (result == lastResult) return;
            lastResult = result;

            double[] output = result.getPythonOutput();
            if (output == null || output.length != 8) return;

            double chi2 = output[6];
            if (chi2 > 3 || chi2 < 0.5) return;

            Transform observed = new Transform(output[0], output[1]).add(Transform.FORWARD.rotate(getPosition().getTheta()).scale(6.06711).withTheta(Math.PI)).add(getVelocity().scale(result.getStaleness() / 1000.0));
            double k = 0.99999999999999999;
            setPosition(getPosition().lateral().scale(k).add(observed.scale(1 - k)).withTheta(getPosition().getTheta()));
        }
    }

    public Transform getPosition() {
        return position;
    }

    public Transform getVelocity() {
        // TODO: predict latency
        return velocity;
    }

    public Transform getLocalVelocity() {
        return velocity.toLocalVelocity(position);
    }

    public void setPosition(Transform position) {
        offset = position.compose(rawPosition.inverse());
        this.position = position;
        this.velocity = rawVelocity.toGlobalVelocity(offset);
    }

    public void reset() {
        octoquad.resetLocalizerAndCalibrateIMU();
        rawPosition = Transform.ZERO;
        rawVelocity = Transform.ZERO;
        position = offset;
        velocity = Transform.ZERO;
    }

    public static void noResetOnInit() {
        resetOnInit = false;
    }

    public static void yesResetOnInit() {
        resetOnInit = true;
    }
}