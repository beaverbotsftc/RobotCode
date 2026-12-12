package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;

public class VoltageSensor implements Subsystem {
    private com.qualcomm.robotcore.hardware.VoltageSensor sensor1;
    private com.qualcomm.robotcore.hardware.VoltageSensor sensor2;

    private final int readFrequency;
    private final int readOffset;

    private double voltage;

    public VoltageSensor(int readFrequency, int readOffset) {
        this.readFrequency = readFrequency;
        this.readOffset = readOffset;

        sensor1 = HardwareManager.get(com.qualcomm.robotcore.hardware.VoltageSensor.class, "Control Hub");
        try {
            sensor2 = HardwareManager.get(com.qualcomm.robotcore.hardware.VoltageSensor.class, "Expansion Hub 2");
        } catch (RuntimeException e) {
            sensor2 = null;
            RobotLog.ee("VoltageSensor", "Expansion Hub not found.");
        }
    }

    public VoltageSensor() {
        this(1, 0);
    }

    public void periodic() {
        if (CommandOpMode.checkLoop(readFrequency, readOffset)) {
            // Sensor 2 is unnecessary
            //if (sensor2 != null)
            //    voltage = Math.min(sensor1.getVoltage(), sensor2.getVoltage());
            //else
                voltage = sensor1.getVoltage();
        }
    }

    public double getVoltage() {
        return Math.max(voltage, 5); // Just to prevent division by zero errors, should never spike below 7, let alone 5.
    }

    public double getPowerScale() {
        double currentDraw = (13 /* Nominal voltage */ - getVoltage()) / (0.15 /* Internal resistance */);
        if (currentDraw < 16) return 1;
        return 1 / ((currentDraw - 16) / 10 + 1);
    }
}