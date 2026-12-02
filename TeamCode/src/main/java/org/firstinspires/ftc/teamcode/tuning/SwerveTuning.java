package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.photon.PhotonCore;

import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedCRServo;
import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedMotor;
import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;

import java.util.ArrayList;
import java.util.Locale;

@Autonomous
public class SwerveTuning extends CommandOpMode {
    private enum State {
        PRESET,
        MOTORS_ONLY,
        MOTORS_AND_SWERVOS,
        DONE
    }

    private static final String LOG_TAG = "SwerveTuning";
    private static final String LOG_PREFIX = "[SWERVE_TUNE]";
    private static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};

    private static final double POWER_STEP = 0.05;
    private static final double STICK_ADJUST_RATE = 0.5;
    private static final double STICK_DEADZONE = 0.30;
    private static final double CACHE_DELTA = 0.001;

    private static final int MAX_LOG_LINE_CHARS = 1400;
    private static final int LOG_LINES_PER_LOOP = 5;

    CachedCRServo swervo1;
    CachedCRServo swervo2;
    CachedCRServo swervo3;
    CachedCRServo swervo4;

    AnalogInput swervoEncoder1;
    AnalogInput swervoEncoder2;
    AnalogInput swervoEncoder3;
    AnalogInput swervoEncoder4;

    CachedMotor swerveDrive1;
    CachedMotor swerveDrive2;
    CachedMotor swerveDrive3;
    CachedMotor swerveDrive4;

    ArrayList<Double> x;
    ArrayList<Double> y;
    ArrayList<Double> theta;

    ArrayList<Double> dx;
    ArrayList<Double> dy;
    ArrayList<Double> dtheta;

    ArrayList<Double> swervo1Voltage;
    ArrayList<Double> swervo2Voltage;
    ArrayList<Double> swervo3Voltage;
    ArrayList<Double> swervo4Voltage;

    ArrayList<Double> swerveWheel1TPS;
    ArrayList<Double> swerveWheel2TPS;
    ArrayList<Double> swerveWheel3TPS;
    ArrayList<Double> swerveWheel4TPS;

    ArrayList<Double> elapsedTime;

    static final int DEADWHEEL_PORT_X = 7;
    static final int DEADWHEEL_PORT_Y = 0;
    static final OctoQuad.EncoderDirection DEADWHEEL_X_DIR = OctoQuad.EncoderDirection.REVERSE;
    static final OctoQuad.EncoderDirection DEADWHEEL_Y_DIR = OctoQuad.EncoderDirection.FORWARD;
    static final float X_TICKS_PER_MM = 19.89436789f;
    static final float Y_TICKS_PER_MM = 19.89436789f;
    static final float TCP_OFFSET_X_MM = 0f;
    static final float TCP_OFFSET_Y_MM = -110f;
    static final float IMU_SCALAR = 1.0201f;

    // 5ms velocity averaging interval
    OctoQuad oq;
    private final OctoQuad.LocalizerDataBlock localizer = new OctoQuad.LocalizerDataBlock();

    private CachedCRServo[] swervos;
    private AnalogInput[] swervoEncoders;
    private CachedMotor[] swerveDrives;

    private final double[] presetDrivePowers = {0.0, 0.0, 0.0, 0.0};
    private final double[] presetSwervoPowers = {0.0, 0.0, 0.0, 0.0};

    private State state = State.PRESET;
    private int selectedModule = 0;
    private boolean editAllModules = false;

    private double recordStartTime = 0.0;
    private int swervoEngagedIndex = -1;
    private double swervoEngagedTime = Double.NaN;
    private int badPacketCount = 0;

    private int runId = 0;
    private boolean dumpHeaderSent = false;
    private boolean dumpComplete = false;
    private int dumpRowIndex = 0;
    private int dumpBatchSeq = 0;

    @Override
    public void onInit() {
        PhotonCore.experimental.setMaximumParallelCommands(8);
        PhotonCore.enable();

        bulkReadWaitControlHub = 1;
        bulkReadOffsetControlHub = 0;
        telemetryUpdateWait = 1;
        telemetryUpdateOffset = 0;

        CRServo rawSwervo1 = HardwareManager.claim(CRServo.class, "front left swervo");
        CRServo rawSwervo2 = HardwareManager.claim(CRServo.class, "front right swervo");
        CRServo rawSwervo3 = HardwareManager.claim(CRServo.class, "back left swervo");
        CRServo rawSwervo4 = HardwareManager.claim(CRServo.class, "back right swervo");

        rawSwervo1.setPower(0);
        rawSwervo2.setPower(0);
        rawSwervo3.setPower(0);
        rawSwervo4.setPower(0);

        swervo1 = new CachedCRServo(rawSwervo1, CACHE_DELTA);
        swervo2 = new CachedCRServo(rawSwervo2, CACHE_DELTA);
        swervo3 = new CachedCRServo(rawSwervo3, CACHE_DELTA);
        swervo4 = new CachedCRServo(rawSwervo4, CACHE_DELTA);

        swervoEncoder1 = HardwareManager.claim(AnalogInput.class, "front left swervo encoder");
        swervoEncoder2 = HardwareManager.claim(AnalogInput.class, "front right swervo encoder");
        swervoEncoder3 = HardwareManager.claim(AnalogInput.class, "back left swervo encoder");
        swervoEncoder4 = HardwareManager.claim(AnalogInput.class, "back right swervo encoder");

        DcMotorEx rawDrive1 = HardwareManager.claim(DcMotorEx.class, "front left drive");
        DcMotorEx rawDrive2 = HardwareManager.claim(DcMotorEx.class, "front right drive");
        DcMotorEx rawDrive3 = HardwareManager.claim(DcMotorEx.class, "back left drive");
        DcMotorEx rawDrive4 = HardwareManager.claim(DcMotorEx.class, "back right drive");

        for (DcMotorEx motor : new DcMotorEx[]{rawDrive1, rawDrive2, rawDrive3, rawDrive4}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0);
        }

        swerveDrive1 = new CachedMotor(rawDrive1, CACHE_DELTA);
        swerveDrive2 = new CachedMotor(rawDrive2, CACHE_DELTA);
        swerveDrive3 = new CachedMotor(rawDrive3, CACHE_DELTA);
        swerveDrive4 = new CachedMotor(rawDrive4, CACHE_DELTA);

        swervos = new CachedCRServo[]{swervo1, swervo2, swervo3, swervo4};
        swervoEncoders = new AnalogInput[]{swervoEncoder1, swervoEncoder2, swervoEncoder3, swervoEncoder4};
        swerveDrives = new CachedMotor[]{swerveDrive1, swerveDrive2, swerveDrive3, swerveDrive4};

        initLists();

        oq = HardwareManager.claim(OctoQuad.class, "octoquad");
        oq.setSingleEncoderDirection(DEADWHEEL_PORT_X, DEADWHEEL_X_DIR);
        oq.setSingleEncoderDirection(DEADWHEEL_PORT_Y, DEADWHEEL_Y_DIR);
        oq.setLocalizerPortX(DEADWHEEL_PORT_X);
        oq.setLocalizerPortY(DEADWHEEL_PORT_Y);
        oq.setLocalizerCountsPerMM_X(X_TICKS_PER_MM);
        oq.setLocalizerCountsPerMM_Y(Y_TICKS_PER_MM);
        oq.setLocalizerTcpOffsetMM_X(TCP_OFFSET_X_MM);
        oq.setLocalizerTcpOffsetMM_Y(TCP_OFFSET_Y_MM);
        oq.setLocalizerImuHeadingScalar(IMU_SCALAR);
        oq.setLocalizerVelocityIntervalMS(5);
        oq.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
        oq.resetLocalizerAndCalibrateIMU();
    }

    @Override
    public void initPeriodic() {
        addData("OctoQuad Status", oq.getLocalizerStatus());
        for (int i = 0; i < 4; i++) {
            addData(MODULE_NAMES[i] + " Enc (V)", String.format(Locale.US, "%.4f", swervoEncoders[i].getVoltage()));
        }
    }

    @Override
    public void onStart() {
        bulkReadWaitControlHub = 1;
        bulkReadOffsetControlHub = 0;
        telemetryUpdateWait = 1;
        telemetryUpdateOffset = 0;

        stopActuators();
        state = State.PRESET;
    }

    @Override
    public void periodic() {
        switch (state) {
            case PRESET:
                handlePresetState();
                break;
            case MOTORS_ONLY:
                handleMotorsOnlyState();
                break;
            case MOTORS_AND_SWERVOS:
                handleMotorsAndSwervosState();
                break;
            case DONE:
                handleDoneState();
                break;
        }
    }

    @Override
    public void onStop() {
        stopActuators();
    }

    private void handlePresetState() {
        stopActuators();

        if (gamepad.getDpadRightJustPressed()) {
            selectedModule = (selectedModule + 1) % 4;
        }
        if (gamepad.getDpadLeftJustPressed()) {
            selectedModule = (selectedModule + 3) % 4;
        }
        if (gamepad.getYJustPressed()) {
            editAllModules = !editAllModules;
        }

        double driveDelta = 0.0;
        if (gamepad.getDpadUpJustPressed()) driveDelta += POWER_STEP;
        if (gamepad.getDpadDownJustPressed()) driveDelta -= POWER_STEP;
        telemetry.addData("lefty", gamepad.getLeftY());
        driveDelta += applyStickDeadzone(gamepad.getLeftY()) * getDt() * STICK_ADJUST_RATE;

        double swervoDelta = 0.0;
        if (gamepad.getRightBumperJustPressed()) swervoDelta += POWER_STEP;
        if (gamepad.getLeftBumperJustPressed()) swervoDelta -= POWER_STEP;
        swervoDelta += applyStickDeadzone(gamepad.getRightY()) * getDt() * STICK_ADJUST_RATE;

        if (driveDelta != 0.0) {
            adjustPreset(presetDrivePowers, driveDelta, gamepad.getDpadUpJustPressed() || gamepad.getDpadDownJustPressed());
        }
        if (swervoDelta != 0.0) {
            adjustPreset(presetSwervoPowers, swervoDelta, gamepad.getRightBumperJustPressed() || gamepad.getLeftBumperJustPressed());
        }

        if (gamepad.getLeftStickJustPressed()) {
            zeroPreset(presetDrivePowers);
        }
        if (gamepad.getRightStickJustPressed()) {
            zeroPreset(presetSwervoPowers);
        }

        oq.readLocalizerData(localizer);

        addData("State", "PRESET (Swervos unpowered - adjust by hand)");
        addData("Selected", MODULE_NAMES[selectedModule] + (editAllModules ? " [EDITING ALL]" : " [SINGLE]"));
        if (localizer.crcOk) {
            addData("Pose", String.format(Locale.US, "x=%d mm y=%d mm th=%.2f deg (%s)",
                    localizer.posX_mm, localizer.posY_mm, Math.toDegrees(localizer.heading_rad), localizer.localizerStatus));
        } else {
            addData("Pose", "CRC BAD (" + oq.getLocalizerStatus() + ")");
        }
        for (int i = 0; i < 4; i++) {
            String marker = (editAllModules || i == selectedModule) ? "> " : "  ";
            addLine(String.format(Locale.US, "%s%s | Drive: %+.2f | Swervo: %+.2f | Enc: %.3fV",
                    marker, MODULE_NAMES[i], presetDrivePowers[i], presetSwervoPowers[i], swervoEncoders[i].getVoltage()));
        }
        addLine();
        addLine("D-Pad L/R: Module | Y: Toggle ALL | L3/R3: Zero");
        addLine("D-Pad U/D or L-Stick: Drive | LB/RB or R-Stick: Swervo");
        addLine("[A]: Apply MOTORS ONLY & Record");

        if (gamepad.getAJustPressed()) {
            startRecordingRun();
            applyDrivePowers();
            applyZeroSwervoPowers();
            recordSample();
            state = State.MOTORS_ONLY;
        }
    }

    private void handleMotorsOnlyState() {
        applyDrivePowers();
        applyZeroSwervoPowers();
        recordSample();

        addData("State", "MOTORS_ONLY (Recording)");
        addData("Samples", elapsedTime.size());
        addData("Bad CRC", badPacketCount);
        addLine("[B]: Engage SWERVOS | [X]: STOP & Go to DONE");

        if (gamepad.getBJustPressed()) {
            swervoEngagedIndex = elapsedTime.size();
            swervoEngagedTime = getElapsed() - recordStartTime;
            applySwervoPowers();
            state = State.MOTORS_AND_SWERVOS;
        } else if (gamepad.getXJustPressed()) {
            enterDoneState();
        }
    }

    private void handleMotorsAndSwervosState() {
        applyDrivePowers();
        applySwervoPowers();
        recordSample();

        addData("State", "MOTORS_AND_SWERVOS (Recording)");
        addData("Samples", elapsedTime.size());
        addData("Bad CRC", badPacketCount);
        addLine("[X]: STOP & Go to DONE");

        if (gamepad.getXJustPressed()) {
            enterDoneState();
        }
    }

    private void handleDoneState() {
        stopActuators();

        if (!dumpComplete) {
            dumpNextBatch(LOG_LINES_PER_LOOP);
            addData("State", "DONE - DUMPING LOGS");
            addData("Run ID", runId);
            addData("Progress", dumpRowIndex + " / " + elapsedTime.size());
        } else {
            addData("State", "DONE (Logs dumped to RobotLog)");
            addData("Run ID", runId);
            addData("Total Samples", elapsedTime.size());
            addData("Bad CRC Packets", badPacketCount);
            addData("Swervo Engaged Idx", swervoEngagedIndex);
            addLine("[Y]: Return to PRESET");

            if (gamepad.getYJustPressed()) {
                state = State.PRESET;
            }
        }
    }

    private void startRecordingRun() {
        clearLists();
        badPacketCount = 0;
        swervoEngagedIndex = -1;
        swervoEngagedTime = Double.NaN;
        recordStartTime = getElapsed();

        // Slow telemetry updates to once every 50 loops once data collection begins
        telemetryUpdateWait = 50;
        telemetryUpdateOffset = 0;
    }

    private void enterDoneState() {
        stopActuators();
        telemetryUpdateWait = 1;
        telemetryUpdateOffset = 0;

        runId++;
        dumpHeaderSent = false;
        dumpComplete = false;
        dumpRowIndex = 0;
        dumpBatchSeq = 0;
        state = State.DONE;
    }

    private void dumpNextBatch(int maxLines) {
        if (!dumpHeaderSent) {
            RobotLog.ii(LOG_TAG, String.format(Locale.US, "%s BEGIN %d", LOG_PREFIX, runId));
            RobotLog.ii(LOG_TAG, String.format(Locale.US,
                    "%s META %d drive=%.4f,%.4f,%.4f,%.4f swervo=%.4f,%.4f,%.4f,%.4f engaged_idx=%d engaged_time=%.6f total_samples=%d bad_crc=%d",
                    LOG_PREFIX,
                    runId,
                    presetDrivePowers[0], presetDrivePowers[1], presetDrivePowers[2], presetDrivePowers[3],
                    presetSwervoPowers[0], presetSwervoPowers[1], presetSwervoPowers[2], presetSwervoPowers[3],
                    swervoEngagedIndex, swervoEngagedTime, elapsedTime.size(), badPacketCount));
            RobotLog.ii(LOG_TAG, String.format(Locale.US,
                    "%s HEADER %d idx,elapsed_s,x_mm,y_mm,theta_rad,dx_mm_s,dy_mm_s,dtheta_rad_s,swervo1_v,swervo2_v,swervo3_v,swervo4_v,wheel1_tps,wheel2_tps,wheel3_tps,wheel4_tps",
                    LOG_PREFIX, runId));
            dumpHeaderSent = true;
        }

        int linesSent = 0;
        int totalRows = elapsedTime.size();

        while (dumpRowIndex < totalRows && linesSent < maxLines) {
            StringBuilder sb = new StringBuilder(MAX_LOG_LINE_CHARS + 256);
            sb.append(LOG_PREFIX).append(" DATA ").append(runId).append(' ').append(dumpBatchSeq).append(' ');

            boolean firstInBatch = true;
            while (dumpRowIndex < totalRows) {
                String row = formatRow(dumpRowIndex);
                if (!firstInBatch && sb.length() + 1 + row.length() > MAX_LOG_LINE_CHARS) {
                    break;
                }
                if (!firstInBatch) {
                    sb.append(';');
                }
                sb.append(row);
                firstInBatch = false;
                dumpRowIndex++;
            }

            RobotLog.ii(LOG_TAG, sb.toString());
            dumpBatchSeq++;
            linesSent++;
        }

        if (dumpRowIndex >= totalRows) {
            RobotLog.ii(LOG_TAG, String.format(Locale.US, "%s END %d %d", LOG_PREFIX, runId, totalRows));
            dumpComplete = true;
        }
    }

    private String formatRow(int i) {
        return String.format(Locale.US,
                "%d,%.6f,%.4f,%.4f,%.6f,%.4f,%.4f,%.6f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f",
                i,
                elapsedTime.get(i),
                x.get(i), y.get(i), theta.get(i),
                dx.get(i), dy.get(i), dtheta.get(i),
                swervo1Voltage.get(i), swervo2Voltage.get(i), swervo3Voltage.get(i), swervo4Voltage.get(i),
                swerveWheel1TPS.get(i), swerveWheel2TPS.get(i), swerveWheel3TPS.get(i), swerveWheel4TPS.get(i));
    }

    private void recordSample() {
        elapsedTime.add(getElapsed() - recordStartTime);

        oq.readLocalizerData(localizer);
        if (localizer.crcOk) {
            x.add((double) localizer.posX_mm);
            y.add((double) localizer.posY_mm);
            theta.add((double) localizer.heading_rad);
            dx.add((double) localizer.velX_mmS);
            dy.add((double) localizer.velY_mmS);
            dtheta.add((double) localizer.velHeading_radS);
        } else {
            badPacketCount++;
            x.add(Double.NaN);
            y.add(Double.NaN);
            theta.add(Double.NaN);
            dx.add(Double.NaN);
            dy.add(Double.NaN);
            dtheta.add(Double.NaN);
        }

        swervo1Voltage.add(swervoEncoder1.getVoltage());
        swervo2Voltage.add(swervoEncoder2.getVoltage());
        swervo3Voltage.add(swervoEncoder3.getVoltage());
        swervo4Voltage.add(swervoEncoder4.getVoltage());

        swerveWheel1TPS.add(swerveDrive1.getVelocity());
        swerveWheel2TPS.add(swerveDrive2.getVelocity());
        swerveWheel3TPS.add(swerveDrive3.getVelocity());
        swerveWheel4TPS.add(swerveDrive4.getVelocity());
    }

    private static double applyStickDeadzone(double value) {
        if (Math.abs(value) < STICK_DEADZONE) {
            return 0.0;
        }
        return Math.signum(value) * ((Math.abs(value) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE));
    }

    private void adjustPreset(double[] array, double delta, boolean roundToStep) {
        if (editAllModules) {
            for (int i = 0; i < array.length; i++) {
                array[i] = clampAndMaybeRound(array[i] + delta, roundToStep);
            }
        } else {
            array[selectedModule] = clampAndMaybeRound(array[selectedModule] + delta, roundToStep);
        }
    }

    private void zeroPreset(double[] array) {
        if (editAllModules) {
            for (int i = 0; i < array.length; i++) {
                array[i] = 0.0;
            }
        } else {
            array[selectedModule] = 0.0;
        }
    }

    private static double clampAndMaybeRound(double value, boolean roundToStep) {
        double clamped = Math.max(-1.0, Math.min(1.0, value));
        if (roundToStep) {
            return Math.round(clamped * 100.0) / 100.0;
        }
        return clamped;
    }

    private void applyDrivePowers() {
        for (int i = 0; i < 4; i++) {
            swerveDrives[i].setPower(presetDrivePowers[i]);
        }
    }

    private void applySwervoPowers() {
        for (int i = 0; i < 4; i++) {
            swervos[i].setPower(presetSwervoPowers[i]);
        }
    }

    private void applyZeroSwervoPowers() {
        for (CachedCRServo s : swervos) {
            s.setPower(0);
        }
    }

    private void stopActuators() {
        if (swerveDrives != null) {
            for (CachedMotor m : swerveDrives) {
                m.setPower(0);
            }
        }
        if (swervos != null) {
            for (CachedCRServo s : swervos) {
                s.setPower(0);
            }
        }
    }

    private void initLists() {
        x = new ArrayList<>();
        y = new ArrayList<>();
        theta = new ArrayList<>();

        dx = new ArrayList<>();
        dy = new ArrayList<>();
        dtheta = new ArrayList<>();

        swervo1Voltage = new ArrayList<>();
        swervo2Voltage = new ArrayList<>();
        swervo3Voltage = new ArrayList<>();
        swervo4Voltage = new ArrayList<>();

        swerveWheel1TPS = new ArrayList<>();
        swerveWheel2TPS = new ArrayList<>();
        swerveWheel3TPS = new ArrayList<>();
        swerveWheel4TPS = new ArrayList<>();

        elapsedTime = new ArrayList<>();
    }

    private void clearLists() {
        x.clear();
        y.clear();
        theta.clear();

        dx.clear();
        dy.clear();
        dtheta.clear();

        swervo1Voltage.clear();
        swervo2Voltage.clear();
        swervo3Voltage.clear();
        swervo4Voltage.clear();

        swerveWheel1TPS.clear();
        swerveWheel2TPS.clear();
        swerveWheel3TPS.clear();
        swerveWheel4TPS.clear();

        elapsedTime.clear();
    }
}