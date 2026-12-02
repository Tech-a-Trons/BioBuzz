package org.firstinspires.ftc.teamcode.Season.TeleOp;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import java.util.List;
import java.util.Locale;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;

public abstract class AllianceTeleop extends NextOpMode {

    private static final Pose FALLBACK_BLUE = new Pose(70.75, 70.75, Math.toRadians(-90));

    private static final Pose START_BLUE = new Pose(70.75, 8.6, Math.toRadians(270));
    private static final Pose START_RED  = new Pose(55, 8, Math.toRadians(90));

    private static final double DRIVER_FORWARD_BLUE = Math.toRadians(270);
    private static final double DRIVER_FORWARD_RED  = Math.toRadians(270);
    private static final long GATE_OPEN_DELAY_MS = 250; // delay after opening gate before feeding intake/transfer
    private static final long TELEMETRY_PERIOD_MS = 100;
    private static final boolean MANUAL_BULK_CACHING = true;

    private final ProtoBot robot;
    private final String alliance;
    private Follower follower;
    private List<LynxModule> hubs;

    private boolean initialized = false;   // true once setup() has run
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
     * Initializes hardware, follower, mechanisms, and default servo positions.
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
        super.disabledPeriodic();
        setup();
        if (MANUAL_BULK_CACHING && hubs != null) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
        }
        Telemetry.log("Status", "Init - robot ready (" + alliance + ")");
    }

    @Override
    public void start() {
        Telemetry.log("Status", "Start (" + alliance + ")");

        setup();   // no-op if disabledPeriodic already ran it

        double driverForward = "BLUE".equals(alliance) ? DRIVER_FORWARD_BLUE : DRIVER_FORWARD_RED;
        robot.drive.setHeadingSource(() -> follower.pose().heading());
        robot.drive.setForwardHeading(driverForward);
        robot.drive.startDrive(gamepad1);

        // Driver 1 Bindings
        CommandGamepad gp1 = new CommandGamepad(gamepad1);

        gp1.a().onTrue(robot.intakeTransfer.collect());
        gp1.a().onTrue(instant(() -> feedPending = false));
        gp1.x().onTrue(robot.intakeTransfer.transfer());
        gp1.b().onTrue(robot.intakeTransfer.repel());

        gp1.rightBumper().onTrue(robot.intakeTransfer.feedSlow());
        gp1.rightBumper().onTrue(robot.hoodGate.closeGate());

        gp1.leftBumper().onTrue(robot.intakeTransfer.stop());
        gp1.leftBumper().onTrue(robot.hoodGate.closeGate());
        gp1.leftBumper().onTrue(instant(() -> feedPending = false));
        gp1.leftBumper().onTrue(robot.flowerRamp.up());

        gp1.dpadUp().onTrue(robot.hoodGate.presetUp());
        gp1.dpadUp().onTrue(robot.flowerRamp.up());
        gp1.dpadLeft().onTrue(robot.hoodGate.presetUp());
        gp1.dpadDown().onTrue(robot.flowerRamp.down());
        gp1.dpadDown().onTrue(robot.hoodGate.presetDown());

        gp1.dpadRight().onTrue(instant(() ->
                follower.setPose("BLUE".equals(alliance) ? START_BLUE : START_RED)));
        gp1.back().onTrue(instant(() ->
                follower.setPose("BLUE".equals(alliance) ? START_BLUE : START_RED)));

        // Operator (Driver 2) Bindings
        CommandGamepad gp2 = new CommandGamepad(gamepad2);

        gp2.a().onTrue(robot.intakeTransfer.collect());
        gp2.a().onTrue(instant(() -> feedPending = false));
        gp2.x().onTrue(robot.intakeTransfer.transfer());
        gp2.b().onTrue(robot.intakeTransfer.repel());

        gp2.rightBumper().onTrue(robot.intakeTransfer.feedSlow());
        gp2.rightBumper().onTrue(robot.hoodGate.closeGate());

        gp2.leftBumper().onTrue(robot.intakeTransfer.stop());
        gp2.leftBumper().onTrue(robot.hoodGate.closeGate());
        gp2.leftBumper().onTrue(instant(() -> feedPending = false));
        gp2.leftBumper().onTrue(robot.flowerRamp.up());

        gp2.dpadUp().onTrue(robot.hoodGate.presetUp());
        gp2.dpadUp().onTrue(robot.flowerRamp.up());
        gp2.dpadDown().onTrue(robot.flowerRamp.down());
        gp2.dpadDown().onTrue(robot.hoodGate.presetDown());
        gp2.dpadLeft().onTrue(robot.hoodGate.openGate());
        gp2.dpadRight().onTrue(robot.hoodGate.closeGate());

        loopTimer.reset();
    }

    @Override
    public void periodic() {
        super.periodic();
        // Left trigger: open gate, wait delay, then start intake/transfer feed
        boolean trigger = (gamepad1.left_trigger > 0.2) || gamepad1.left_trigger_pressed
                       || (gamepad2.left_trigger > 0.2) || gamepad2.left_trigger_pressed;
        boolean triggerJustPressed = trigger && !lastTrigger;
        lastTrigger = trigger;

        if (triggerJustPressed && !feedPending) {
            robot.hoodGate.openGate().schedule();
            feedTimer.reset();
            feedPending = true;
        }

        if (feedPending && feedTimer.milliseconds() >= GATE_OPEN_DELAY_MS) {
            robot.intakeTransfer.feed().schedule();
            feedPending = false;
        }

        if (MANUAL_BULK_CACHING && hubs != null) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
        }
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        follower.update();

        // Right trigger: hold to spin shooter flywheel
        boolean shooterTrigger = (gamepad1.right_trigger > 0.2) || gamepad1.right_trigger_pressed
                              || (gamepad2.right_trigger > 0.2) || gamepad2.right_trigger_pressed;
        if (shooterTrigger != lastShooterTrigger) {
            robot.shooter.setSpinning(shooterTrigger).schedule();
            lastShooterTrigger = shooterTrigger;
        }

        if (telemetryTimer.milliseconds() >= TELEMETRY_PERIOD_MS) {
            telemetryTimer.reset();
            Telemetry.log("Status", "Running " + alliance);
            Pose pose = follower.pose();
            Telemetry.log("Pose", String.format(Locale.US, "x=%.1f y=%.1f h=%.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            Telemetry.log("Goal", String.format(Locale.US, "(%.0f, %.0f) %s", robot.goal.x(), robot.goal.y(), robot.goal.isUpper() ? "upper" : "lower"));
            Telemetry.log("Gate pos", String.format(Locale.US, "%.2f", robot.hoodGate.getGatePosition()));
            Telemetry.log("Hood pos", String.format(Locale.US, "%.3f", robot.hoodGate.getHoodPosition()));
            Telemetry.log("Hood comp", String.format(Locale.US, "%.3f", robot.hoodGate.getLastCompensation()));
            Telemetry.log("Target RPM", String.format(Locale.US, "%.1f", robot.shooter.getTargetRpm()));
            Telemetry.log("Current RPM", String.format(Locale.US, "%.1f", robot.shooter.getCurrentRpm()));
            Telemetry.log("Battery V", String.format(Locale.US, "%.2f", robot.shooter.getVoltage()));
            Telemetry.log("At speed", String.valueOf(robot.shooter.atSpeed()));
            Telemetry.log("Reached speed", String.valueOf(robot.hoodGate.getReachedSpeed()));
            Telemetry.log("Dip %", String.format(Locale.US, "%.3f", robot.hoodGate.getDipPct()));
            Telemetry.log("Peak dip %", String.format(Locale.US, "%.3f", robot.hoodGate.getPeakDipPct()));
            Telemetry.log("Loop ms", String.format(Locale.US, "%.1f", loopMs));
        }
    }

    @Override
    public void end() {
        Telemetry.log("Status", "End");
        robot.shooter.setSpinning(false).schedule();
        robot.intakeTransfer.stop().schedule();
    }
}