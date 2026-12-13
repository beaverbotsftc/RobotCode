package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;

@Autonomous
public class Setup extends CommandOpMode {
    private double internalResistance = 0;

    public void periodic() {
        addData("Internal Resistance", internalResistance);
        internalResistance += gamepad.getLeftX() * getDt() * 0.01;
        VoltageSensor.setInternalResistance(internalResistance);
    }
}
