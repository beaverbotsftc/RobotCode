package org.firstinspires.ftc.teamcode.subsystems.scoring;

import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedServo;
import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Transform;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

public class Turret implements Subsystem {
    private static final double TURRET_TOLERANCE = 0.01;
    private static final double OFFSET = Math.PI - 0.6457718232;
    private static final double GEAR_RATIO = 60.0 / 100.0;

    private CachedServo turret;

    public Turret() {
        turret = new CachedServo(HardwareManager.get("turret"), TURRET_TOLERANCE);
    }

    public void setAngle(double angle) {
        CommandOpMode.addData("a-O", angle - OFFSET);
        if (Math.abs(Transform.normalizeAngle(angle - Math.PI)) > Math.PI / 4) return;
        turret.setPosition((Transform.normalizeAngle(-angle - OFFSET) / GEAR_RATIO / (355.0 / 360.0 /* Axon MAX+ */) / Math.PI) / 2 + 0.5);
    }
}
