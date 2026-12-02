package org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.ShooterLeds;
import org.firstinspires.ftc.teamcode.Season.SensorStuff.Limelight.hiveTip;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.Drivetrain;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.FlywheelShooter;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.HoodGate;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.IntakeTransfer;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.GoalSelector;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.Ramp;

import java.util.Set;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

public class ProtoBot implements NextRobot {
    public final ShooterLeds leds = new ShooterLeds();
    public final Drivetrain drive = new Drivetrain();
    public final IntakeTransfer intakeTransfer = new IntakeTransfer();
    public final HoodGate hoodGate = new HoodGate();
    public final GoalSelector goal = new GoalSelector();
    public final FlywheelShooter shooter = new FlywheelShooter();
    public final hiveTip tip = new hiveTip();

    public final Ramp flowerRamp = new Ramp();

    /**
     * The new subsystems grab their hardware in init(hardwareMap), so call this once
     * from the OpMode instead of relying on the framework to do it.
     */
    public void init(HardwareMap hardwareMap, Follower follower, String alliance) {
        goal.setAlliance(alliance);
        drive.init(hardwareMap);
        intakeTransfer.init(hardwareMap);
        shooter.init(hardwareMap, follower, goal);
        hoodGate.init(hardwareMap, shooter);

        leds.init(hardwareMap, shooter);
        flowerRamp.init(hardwareMap);
        tip.init(hardwareMap);
    }

    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(drive, intakeTransfer, hoodGate, shooter, tip, flowerRamp, leds);
    }
}