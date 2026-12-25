package org.firstinspires.ftc.teamcode.firecontrol;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.robot.Mechanism;

public class NewShooterLeds implements Mechanism {
    private static final double TOLERANCE = 0.05; // green within 5% of target RPM

    private static final RevBlinkinLedDriver.BlinkinPattern NOT_READY_PATTERN =
            RevBlinkinLedDriver.BlinkinPattern.VIOLET;
    private static final RevBlinkinLedDriver.BlinkinPattern READY_PATTERN =
            RevBlinkinLedDriver.BlinkinPattern.GREEN;

    private RevBlinkinLedDriver blinkin;
    private BioBuzzFlywheelShooter shooter;
    private RevBlinkinLedDriver.BlinkinPattern lastPattern = null;

    public void init(HardwareMap hardwareMap, BioBuzzFlywheelShooter shooter) {
        this.shooter = shooter;
        blinkin = hardwareMap.tryGet(RevBlinkinLedDriver.class, "blinkin");
        lastPattern = null;
        setPattern(NOT_READY_PATTERN);
    }

    @Override
    public void periodic() {
        Mechanism.super.periodic();
        update();
    }

    public void update() {
        if (blinkin == null || shooter == null) return;

        double target = shooter.getTargetRpm();
        boolean ready = shooter.isSpinning()
                && Math.abs(target - shooter.getCurrentRpm()) <= TOLERANCE * target;

        setPattern(ready ? READY_PATTERN : NOT_READY_PATTERN);
    }

    private void setPattern(RevBlinkinLedDriver.BlinkinPattern pattern) {
        if (blinkin != null && pattern != lastPattern) {
            blinkin.setPattern(pattern);
            lastPattern = pattern;
        }
    }
}