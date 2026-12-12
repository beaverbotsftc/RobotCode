package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous
public class ServoZeroer extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Servo servo = (Servo) hardwareMap.get("servo");
        servo.setPosition(0);
        while (!isStopRequested()) {}
    }
}
