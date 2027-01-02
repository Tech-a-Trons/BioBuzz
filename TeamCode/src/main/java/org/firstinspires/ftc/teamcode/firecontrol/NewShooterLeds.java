package org.firstinspires.ftc.teamcode.firecontrol;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import dev.nextftc.robot.Mechanism;

public class NewShooterLeds implements Mechanism {
    private static final double TOLERANCE = 0.05; // purple within 5% of target RPM
    private static final double NOT_READY = 1.0;  // white
    private static final double READY = 0.722;    // purple (violet)

    private Servo light;
    private BioBuzzFlywheelShooter shooter;
    private double sent = -1;

    public void init(HardwareMap hardwareMap, BioBuzzFlywheelShooter shooter) {
        this.shooter = shooter;
        light = hardwareMap.tryGet(Servo.class, "blinkin");
        sent = -1;
        set(NOT_READY);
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
                && target > 0
                && Math.abs(target - shooter.getCurrentRpm()) <= TOLERANCE * target;

        set(ready ? READY : NOT_READY);
    }

    // Only write when the color changes
    private void set(double position) {
        if (light == null || position == sent) return;
        light.setPosition(position);
        sent = position;
    }
}