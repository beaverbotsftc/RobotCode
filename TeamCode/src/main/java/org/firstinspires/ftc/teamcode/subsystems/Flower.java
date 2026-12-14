package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.beaver.cachedhardware.CachedServo;
import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;

public class Flower implements Subsystem {
    CachedServo flower;
    boolean out = false;

    public Flower() {
        flower = new CachedServo(HardwareManager.claim("flower"), 0);
    }

    public void setOut(boolean out) {
        this.out = out;
    }

    public void periodic() {
        flower.setPosition(out ? 0.573 - 0.03 : 0.36);
    }
}
