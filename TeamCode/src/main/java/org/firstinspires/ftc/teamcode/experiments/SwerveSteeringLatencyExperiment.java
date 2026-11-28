package org.firstinspires.ftc.teamcode.experiments;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.premade.First;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Instant;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Repeat;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Sequential;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Wait;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;

@Autonomous
public class SwerveSteeringLatencyExperiment extends CommandOpMode {
    CRServo x;
    AnalogInput y;

    double e1;
    double t1;

    public void onInit() {
        x = HardwareManager.claim("front left swervo");
        y = HardwareManager.claim("front left swervo encoder");
    }

    public void onStart() {
        x.setPower(0);
    }
    double t2 = 0;

    public void periodic() {
        double v = y.getVoltage();
        addData("a", getDt() * 1000);
        if (gamepad.getAJustPressed()) {
            e1=v;
            x.setPower(1);
            t1=getElapsed();
            t2=-1;
        }
        if (Math.abs(v - e1) > 0.008 && t2 == -1) {
            t2 = getElapsed();
            schedule(
                    new Sequential(
                            new First(
                            new Repeat(() -> addData("time", (t2 - t1) * 1000)),
            new Wait(1)),
            new Instant(() -> requestOpModeStop())
            )
            );
        }
    }
}
