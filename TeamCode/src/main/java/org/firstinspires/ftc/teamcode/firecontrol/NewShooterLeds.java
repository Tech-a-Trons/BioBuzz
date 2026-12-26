package org.firstinspires.ftc.teamcode.firecontrol;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import dev.nextftc.robot.Mechanism;

public class NewShooterLeds implements Mechanism {
    private static final double TOLERANCE = 0.05; // green within 5% of target RPM
    private static final double NOT_READY = 0.722; // violet
    private static final double READY = 0.500;     // green

    private Servo light;
    private BioBuzzFlywheelShooter shooter;

    public void init(HardwareMap hardwareMap, BioBuzzFlywheelShooter shooter) {
        this.shooter = shooter;
        light = hardwareMap.tryGet(Servo.class, "blinkin");
        if (light != null) light.setPosition(NOT_READY);
    }

    @Override
    public void periodic() {
        Mechanism.super.periodic();
        update();
    }

    public void update() {
        if (light == null || shooter == null) return;

        double target = shooter.getTargetRpm();
        boolean ready = shooter.isSpinning()
                && Math.abs(target - shooter.getCurrentRpm()) <= TOLERANCE * target;

        light.setPosition(ready ? READY : NOT_READY);
    }
}