package org.firstinspires.ftc.teamcode.experiments;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

import java.util.Locale;

@Autonomous(name = "Localizer Experiment")
public class LocalizerExperiment extends CommandOpMode {
    private Localizer localizer;
    private boolean zeroedOnStart = false;

    @Override
    public void onInit() {
        localizer = new Localizer();
        register(localizer);
    }

    @Override
    public void initPeriodic() {
        addData("Localizer Ready", localizer.isReady());
        addData("Heading (deg)", String.format(Locale.US, "%.2f", Math.toDegrees(localizer.getPosition().getTheta())));
    }

    @Override
    public void onStart() {
        zeroedOnStart = false;
        if (localizer.isReady()) {
            localizer.setPosition(Transform.ZERO);
            zeroedOnStart = true;
        }
    }

    @Override
    public void periodic() {
        if (!localizer.isReady()) {
            addData("Status", "Waiting for OctoQuad IMU calibration...");
            return;
        }

        if (!zeroedOnStart) {
            localizer.setPosition(Transform.ZERO);
            zeroedOnStart = true;
        }

        if (gamepad.getAJustPressed()) {
            localizer.setPosition(Transform.ZERO);
        }

        Transform pos = localizer.getPosition();
        Transform globalVel = localizer.getVelocity();
        Transform localVel = localizer.getLocalVelocity();

        addData("Global Pos (m, deg)", String.format(Locale.US, "x=%.4f  y=%.4f  th=%.2f",
                pos.getX(), pos.getY(), Math.toDegrees(pos.getTheta())));
        addData("Global Vel (m/s, deg/s)", String.format(Locale.US, "vx=%.3f  vy=%.3f  w=%.1f",
                globalVel.getX(), globalVel.getY(), Math.toDegrees(globalVel.getTheta())));
        addData("Local Vel  (m/s, deg/s)", String.format(Locale.US, "vx=%.3f  vy=%.3f  w=%.1f",
                localVel.getX(), localVel.getY(), Math.toDegrees(localVel.getTheta())));
        addLine();
        addLine("Checks (robot local frame):");
        addLine("  Push FORWARD -> X & local vx should be +");
        addLine("  Push LEFT    -> Y & local vy should be +");
        addLine("  Spin CCW     -> th & w should be + (and x,y stay ~0)");
        addLine("[A] Zero pose");
    }
}
