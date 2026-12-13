package org.firstinspires.ftc.teamcode.experiments;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.scoring.Turret;

@Autonomous
public class OneMotorExperiment extends CommandOpMode {
    DcMotorEx motor;

    public void onInit() {
        motor = HardwareManager.claim("front left drive");
    }

    public void periodic() {
        motor.setPower(gamepad.getRightX());
    }
}
