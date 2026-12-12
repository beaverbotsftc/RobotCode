package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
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

    private Transform rawPosition = Transform.ZERO;
    private Transform rawVelocity = Transform.ZERO;

    private Transform position = Transform.ZERO;
    private Transform velocity = Transform.ZERO;

    private Transform offset = Transform.ZERO;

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
    }

    public boolean isReady() {
        return octoquad.getLocalizerStatus() == OctoQuad.LocalizerStatus.RUNNING;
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
}