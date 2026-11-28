package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.beaver.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Instant;
import org.firstinspires.ftc.teamcode.beaver.command.premade.Sequential;
import org.firstinspires.ftc.teamcode.beaver.command.premade.WaitUntil;
import org.firstinspires.ftc.teamcode.subsystems.VoltageSensor;

@Autonomous
public class SwervoTuning extends CommandOpMode {
    String[] swervoNames = {
            "front left swervo",
            "front right swervo",
            "back left swervo",
            "back right swervo"
    };
    CRServo[] servos = new CRServo[swervoNames.length];
    AnalogInput[] encoders = new AnalogInput[swervoNames.length];
    int swervoIndex = 0;

    CRServo servo;
    AnalogInput encoder;

    double startTime;
    double initialVoltage;
    double endTime;

    double power;
    double ddt;

    boolean displayToggle = true;

    public void onInit() {
        for (int i = 0; i < swervoNames.length; i++) {
            servos[i] = HardwareManager.claim(swervoNames[i]);
            ((PwmControl) servos[i]).setPwmRange(
                    new PwmControl.PwmRange(500, 2500, 5000)
            );
            encoders[i] = HardwareManager.claim(swervoNames[i] + " encoder");
        }
        servo = servos[swervoIndex];
        encoder = encoders[swervoIndex];

        telemetryUpdateOffset = 20;
    }
    public void onStart() {
        servo.setPower(0);
    }
    public void periodic() {
        if (gamepad.getDpadRightJustPressed()) {
            swervoIndex = (swervoIndex + 1) % swervoNames.length;
            servo = servos[swervoIndex];
            encoder = encoders[swervoIndex];
        }
        if (gamepad.getDpadLeftJustPressed()) {
            swervoIndex = (swervoIndex - 1 + swervoNames.length) % swervoNames.length;
            servo = servos[swervoIndex];
            encoder = encoders[swervoIndex];
        }
        if (displayToggle) {
            telemetry.addData("Swervo", swervoNames[swervoIndex]);
            telemetry.addData("dt (ms)", ddt * 1000);
            telemetry.addData("Delta (ms)", (endTime - startTime) * 1000);
            telemetry.addData("Power", power);
            telemetry.addData("Current encoder", encoder.getVoltage());
        }
        if (gamepad.getAJustPressed()) {
            displayToggle = false;
            initialVoltage = encoder.getVoltage();
            servo.setPower(1);
            startTime = getElapsed();

            schedule(
                    new Sequential(
                            new WaitUntil(() -> encoder.getVoltage() > initialVoltage + 0.0025),
                            new Instant(() -> {
                                endTime = getElapsed();
                                ddt = getDt();
                                displayToggle = true;
                                servo.setPower(0);
                            }
                            )
                    )
            );
        }
        power += (gamepad.getRightTrigger() - gamepad.getLeftTrigger()) * getDt() * 0.2;
        if (gamepad.getBJustPressed()) {
            displayToggle = false;
            servo.setPower(power);
            initialVoltage = encoder.getVoltage();
            startTime = getElapsed();

            schedule(
                    new Sequential(
                            new WaitUntil(() -> encoder.getVoltage() > initialVoltage + 1),
                            new WaitUntil(() -> encoder.getVoltage() < initialVoltage + 0.5 && encoder.getVoltage() > initialVoltage),
                            new Instant(() ->
                                    startTime = getElapsed()
                            ),
                            new WaitUntil(() -> encoder.getVoltage() > initialVoltage + 1),
                            new WaitUntil(() -> encoder.getVoltage() < initialVoltage + 0.5 && encoder.getVoltage() > initialVoltage),
                            new Instant(() -> {
                                endTime = getElapsed();
                                ddt = getDt();
                                displayToggle = true;
                                servo.setPower(0);
                            }
                            )
                    )
            );
        }
    }
}