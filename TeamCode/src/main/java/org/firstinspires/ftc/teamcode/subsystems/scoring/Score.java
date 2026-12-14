package org.firstinspires.ftc.teamcode.subsystems.scoring;

import org.firstinspires.ftc.teamcode.beaver.command.Command;
import org.firstinspires.ftc.teamcode.beaver.command.Subsystem;
import org.firstinspires.ftc.teamcode.beaver.util.Stopwatch;

import java.util.Arrays;
import java.util.Collections;
import java.util.Set;

public class Score implements Command {
    Stopwatch stopwatch;
    Transfer transfer;

    public Score(Transfer transfer) {
        this.transfer = transfer;
    }

    @Override
    public Set<Subsystem> getImmediateDependencies() {
        return Set.of(transfer);
    }

    @Override
    public void start() {
        stopwatch = new Stopwatch();
        transfer.setStopper(false);
    }

    @Override
    public void stop() {
        transfer.setStopper(true);
    }

    @Override
    public boolean periodic() {
        transfer.setSpeed(Math.sin(1.5 * 2 * Math.PI * stopwatch.getElapsed()) / 1.3 + 0.3);
        return false;
    }
}
