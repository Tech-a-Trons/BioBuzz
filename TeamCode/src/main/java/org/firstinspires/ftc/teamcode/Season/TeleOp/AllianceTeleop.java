package org.firstinspires.ftc.teamcode.Season.TeleOp;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import java.util.List;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;

public abstract class AllianceTeleop extends NextOpMode {

    private static final Pose FALLBACK_BLUE = new Pose(70.75, 70.75, Math.toRadians(-90));

    private static final Pose START_BLUE = new Pose(70.75, 8.6, Math.toRadians(270));
    private static final Pose START_RED  = new Pose(55, 8, Math.toRadians(90));

    private static final double DRIVER_FORWARD = Math.toRadians(270);
    private static final long GATE_OPEN_DELAY_MS = 250; // same as TurretOp GATE_FEED_DELAY_SEC (0.25 s)
    private static final long TELEMETRY_PERIOD_MS = 100;

    private static final boolean MANUAL_BULK_CACHING = true;

    private final ProtoBot robot;
    private final String alliance;
    private Follower follower;
    private List<LynxModule> hubs;

    private boolean initialized = false;   // true once setup() has run (happens during INIT)
    private boolean lastTrigger;
    private boolean lastShooterTrigger;
    private boolean feedPending = false;
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    protected AllianceTeleop(ProtoBot robot, String alliance) {
        super(robot);
        this.robot = robot;
        this.alliance = alliance;
    }

    /**
     * Everything that touches hardware and sets starting positions. Runs once, on the first INIT loop
     * (start() calls it too as a safety net). Nothing here drives a motor.
     */
    private void setup() {
        if (initialized) return;

        if (MANUAL_BULK_CACHING) {
            hubs = hardwareMap.getAll(LynxModule.class);
            for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        Pose fallback = "BLUE".equals(alliance) ? FALLBACK_BLUE : START_RED;
        follower.setPose(PoseStorage.pose != null ? PoseStorage.pose : fallback);

        robot.init(hardwareMap, follower, alliance);
        robot.shooter.setLeds(robot.leds);

        robot.hoodGate.initPositions();
        robot.flowerRamp.up().schedule();
        initialized = true;
    }

    @Override
    public void disabledPeriodic() {
        setup();
        if (MANUAL_BULK_CACHING && hubs != null) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
        }
        Telemetry.log("Status", "Init - robot ready");
    }

    @Override
    public void start() {
        Telemetry.log("Status", "Start");

        setup();   // no-op if INIT already ran it

        robot.drive.setHeadingSource(() -> follower.pose().heading());
        robot.drive.setForwardHeading(DRIVER_FORWARD);
        robot.drive.startDrive(gamepad1);

        CommandGamepad gp1 = new CommandGamepad(gamepad1);

        gp1.a().onTrue(robot.intakeTransfer.collect());
        gp1.a().onTrue(instant(() -> feedPending = false));
        gp1.rightBumper().onTrue(robot.intakeTransfer.feedSlow());
        gp1.rightBumper().onTrue(robot.hoodGate.closeGate());   // TurretOp sets gate to 0.22 (closed) here
        gp1.leftBumper().onTrue(robot.intakeTransfer.stop());
        gp1.leftBumper().onTrue(robot.hoodGate.closeGate());
        gp1.leftBumper().onTrue(instant(() -> feedPending = false));
        gp1.leftBumper().onTrue(robot.flowerRamp.up());

        gp1.dpadLeft().onTrue(robot.hoodGate.presetUp());
        gp1.dpadDown().onTrue(robot.flowerRamp.down());
        gp1.dpadDown().onTrue(robot.hoodGate.presetDown());

        gp1.dpadRight().onTrue(instant(() ->
                follower.setPose("BLUE".equals(alliance) ? START_BLUE : START_RED)));

        loopTimer.reset();
    }

    @Override
    public void periodic() {
        boolean trigger = gamepad1.left_trigger_pressed;
        boolean triggerJustPressed = trigger && !lastTrigger;   // rising edge only
        lastTrigger = trigger;

        if (triggerJustPressed && !feedPending) {
            robot.hoodGate.openGate().schedule();   // TurretOp: gate.setPosition(0)
            feedTimer.reset();
            feedPending = true;
        }

        if (feedPending && feedTimer.milliseconds() >= GATE_OPEN_DELAY_MS) {
            robot.intakeTransfer.feed().schedule(); // TurretOp: transfer -1, intake 1
            feedPending = false;
        }
        if (MANUAL_BULK_CACHING) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
        }
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        follower.update();

        boolean shooterTrigger = gamepad1.right_trigger_pressed;
        if (shooterTrigger != lastShooterTrigger) {          // only on press / release
            robot.shooter.setSpinning(shooterTrigger).schedule();
            lastShooterTrigger = shooterTrigger;
        }

        if (telemetryTimer.milliseconds() >= TELEMETRY_PERIOD_MS) {
            telemetryTimer.reset();
            Telemetry.log("Status", "Running " + alliance);
            Pose pose = follower.pose();
            Telemetry.log("Pose", String.format("x=%.1f y=%.1f h=%.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            Telemetry.log("Goal", String.format("(%.0f, %.0f) %s", robot.goal.x(), robot.goal.y(), robot.goal.isUpper() ? "upper" : "lower"));
            Telemetry.log("Gate pos", String.format("%.2f", robot.hoodGate.getGatePosition()));
            Telemetry.log("Loop ms", String.format("%.1f", loopMs));
            Telemetry.log("Hood pos", String.format("%.3f", robot.hoodGate.getHoodPosition()));
            Telemetry.log("Hood comp", String.format("%.3f", robot.hoodGate.getLastCompensation()));
            Telemetry.log("Target RPM", String.format("%.1f", robot.shooter.getTargetRpm()));
            Telemetry.log("Current RPM", String.format("%.1f", robot.shooter.getCurrentRpm()));
            Telemetry.log("At speed", String.valueOf(robot.shooter.atSpeed()));
            Telemetry.log("Reached speed", String.valueOf(robot.hoodGate.getReachedSpeed()));
            Telemetry.log("Dip %", String.format("%.3f", robot.hoodGate.getDipPct()));
            Telemetry.log("Peak dip %", String.format("%.3f", robot.hoodGate.getPeakDipPct()));
        }
    }

    @Override
    public void end() {
        Telemetry.log("Status", "End");
        robot.shooter.setSpinning(false).schedule();
        robot.intakeTransfer.stop().schedule();
    }
}