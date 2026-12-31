/*
 * BioBuzzAllianceFireControlTeleOp.java - Single Controller Alliance TeleOp with BioBuzz Fire Control SOTM
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol.Teleops;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;
import org.firstinspires.ftc.teamcode.Season.TeleOp.Comp1.PoseStorage;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFireControl;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.ShotCalculator;
import org.firstinspires.ftc.teamcode.firecontrol.ShotLUT;

import java.util.List;
import java.util.Locale;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Shared one-driver TeleOp setup for red and blue alliances using the fixed shooter.
 * Concrete alliance opmodes supply the alliance identifier.
 */
public abstract class BioBuzzAllianceFireControlTeleOp extends NextOpMode {

    private static final Pose FALLBACK_BLUE = new Pose(72.0, 72.0, Math.toRadians(-90)); // Used if no saved blue pose exists
    private static final Pose START_BLUE = new Pose(70.75, 8.6, Math.toRadians(270)); // Blue field pose used by the reset controls
    private static final Pose START_RED  = new Pose(55, 8, Math.toRadians(90)); // Red field pose used by reset and fallback

    private static final double DRIVER_FORWARD_BLUE = Math.toRadians(270); // Field heading considered forward for blue driver controls
    private static final double DRIVER_FORWARD_RED  = Math.toRadians(270); // Field heading considered forward for red driver controls
    private static final long GATE_OPEN_DELAY_MS = 250; // Delay between opening the gate and starting feed (milliseconds)
    private static final long TELEMETRY_PERIOD_MS = 100; // Minimum time between telemetry refreshes (milliseconds)
    private static final boolean MANUAL_BULK_CACHING = true; // Enable explicit hub cache clearing once per loop

    // Fixed front-facing shooter location relative to robot center (inches)
    private static final double LAUNCHER_FORWARD_OFFSET_INCHES = -1.43995; // -36.574625 mm, behind robot center
    private static final double LAUNCHER_LEFT_OFFSET_INCHES = 0.0; // Positive means left

    private final ProtoBot robot;
    private final String alliance;
    private Follower follower;
    private List<LynxModule> hubs;

    private BioBuzzFireControl fireControl;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFlywheelShooter bioBuzzFlywheelShooter;

    private boolean initialized = false;
    private boolean lastTrigger;
    private boolean lastShooterTrigger;
    private boolean feedPending = false;
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    protected BioBuzzAllianceFireControlTeleOp(ProtoBot robot, String alliance) {
        super(robot);
        this.robot = robot;
        this.alliance = alliance;
    }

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

        // Setup Fire Control System with Front-Facing configuration (0.0 rad offset)
        ShotCalculator.Config config = new ShotCalculator.Config();
        config.launcherOffsetX = LAUNCHER_FORWARD_OFFSET_INCHES;
        config.launcherOffsetY = LAUNCHER_LEFT_OFFSET_INCHES;
        config.shooterAngleOffsetRad = 0.0; // Front-facing launcher (0 rad offset)

        ShotCalculator calculator = new ShotCalculator(config);
        calculator.loadShotLUT(ShotLUT.createBioBuzzDefaultTable());

        fireControl = new BioBuzzFireControl(calculator);
        goalSelector = new BioBuzzGoalSelector();
        goalSelector.setAlliance(alliance);

        bioBuzzFlywheelShooter = new BioBuzzFlywheelShooter();
        bioBuzzFlywheelShooter.init(hardwareMap, follower, goalSelector);
        bioBuzzFlywheelShooter.setFireControl(fireControl);

        robot.hoodGate.initPositions();
        initialized = true;
    }

    @Override
    public void disabledPeriodic() {
        super.disabledPeriodic();
        setup();
        if (MANUAL_BULK_CACHING && hubs != null) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
        }
        Telemetry.log("Status", "Init - Single Controller FireControl ready (" + alliance + ")");
    }

    @Override
    public void start() {
        Telemetry.log("Status", "Start (" + alliance + ")");
        setup();

        double driverForward = "BLUE".equals(alliance) ? DRIVER_FORWARD_BLUE : DRIVER_FORWARD_RED;
        robot.drive.setHeadingSource(() -> follower.pose().heading());
        robot.drive.setForwardHeading(driverForward);
        robot.drive.startDrive(gamepad1);

        // Single Driver Controls (Gamepad 1 Only)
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

        // Button Y: Toggle/Confirm upward CELL selection
        gp1.y().onTrue(instant(() -> goalSelector.toggleUpperCellUp()));

        // D-Pad Left: Opens hood gate
        gp1.dpadLeft().onTrue(robot.hoodGate.openGate());

        // D-Pad Right / Back: Pose reset
        gp1.dpadRight().onTrue(instant(() ->
                follower.setPose("BLUE".equals(alliance) ? START_BLUE : START_RED)));
        gp1.back().onTrue(instant(() ->
                follower.setPose("BLUE".equals(alliance) ? START_BLUE : START_RED)));

        // Live Flywheel RPM Trim (+/- 25 RPM) via Stick Clicks
        gp1.rightStickButton().onTrue(instant(() -> fireControl.getShotCalculator().adjustOffset(25)));
        gp1.leftStickButton().onTrue(instant(() -> fireControl.getShotCalculator().adjustOffset(-25)));

        loopTimer.reset();
    }

    @Override
    public void periodic() {
        super.periodic();
        double dtSeconds = loopTimer.seconds();
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        follower.update();
        Pose pose = follower.pose();
        goalSelector.update(pose.y());

        // Front Shooter Fire Control SOTM calculation & update
        BioBuzzFireControl.Solution solution = fireControl.calculate(
                pose,
                dtSeconds,
                goalSelector.x(),
                goalSelector.y(),
                LAUNCHER_FORWARD_OFFSET_INCHES,
                LAUNCHER_LEFT_OFFSET_INCHES
        );
        bioBuzzFlywheelShooter.update(solution);
        if (solution.isValid()) robot.hoodGate.setDynamicHoodPosition(solution.hoodPosition());
        boolean canFire = goalSelector.canFire(solution, pose.y());

        // Left trigger: open gate, wait delay, then start intake/transfer feed (Gamepad 1 Only)
        boolean trigger = (gamepad1.left_trigger > 0.2) || gamepad1.left_trigger_pressed;
        boolean triggerJustPressed = trigger && !lastTrigger;
        lastTrigger = trigger;

        if (triggerJustPressed && !feedPending && canFire) {
            robot.hoodGate.openGate().schedule();
            feedTimer.reset();
            feedPending = true;
        }
        if (feedPending && !canFire) {
            feedPending = false;
            robot.hoodGate.closeGate().schedule();
        }

        if (feedPending && feedTimer.milliseconds() >= GATE_OPEN_DELAY_MS) {
            robot.intakeTransfer.feed().schedule();
            feedPending = false;
        }

        if (MANUAL_BULK_CACHING && hubs != null) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
        }

        // Right trigger: hold to spin shooter flywheel with Fire Control SOTM Target RPM (Gamepad 1 Only)
        boolean shooterRequested = (gamepad1.right_trigger > 0.2) || gamepad1.right_trigger_pressed;
        boolean shooterTrigger = shooterRequested && canFire;
        if (shooterTrigger != lastShooterTrigger) {
            bioBuzzFlywheelShooter.setSpinning(shooterTrigger).schedule();
            lastShooterTrigger = shooterTrigger;
        }

        if (telemetryTimer.milliseconds() >= TELEMETRY_PERIOD_MS) {
            telemetryTimer.reset();
            double launcherX = pose.x() + LAUNCHER_FORWARD_OFFSET_INCHES * Math.cos(pose.heading()) - LAUNCHER_LEFT_OFFSET_INCHES * Math.sin(pose.heading());
            double launcherY = pose.y() + LAUNCHER_FORWARD_OFFSET_INCHES * Math.sin(pose.heading()) + LAUNCHER_LEFT_OFFSET_INCHES * Math.cos(pose.heading());
            double rpmError = bioBuzzFlywheelShooter.getTargetRpm() - bioBuzzFlywheelShooter.getCurrentRpm();

            Telemetry.log("Status", "Single Controller FireControl " + alliance);
            Telemetry.log("1. Alliance", alliance);
            Telemetry.log("2. CELL Selection", goalSelector.selectedCellLabel());
            Telemetry.log("3. Confirmation / Override", "Confirmed=" + goalSelector.isCellStateConfirmed() + " | Manual=" + goalSelector.isManualOverride());
            Telemetry.log("4. Robot Pose", String.format(Locale.US, "x=%.1f in, y=%.1f in, h=%.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            Telemetry.log("5. Launcher Position", String.format(Locale.US, "x=%.1f in, y=%.1f in", launcherX, launcherY));
            Telemetry.log("6. Launcher-to-Goal Distance", String.format(Locale.US, "%.1f in (%.2f m)", solution.launcherDistanceInches(), solution.launcherDistanceInches() * 0.0254));
            Telemetry.log("7. Aim Bearing", String.format(Locale.US, "%.1f°", Math.toDegrees(solution.fieldHeadingRadians())));
            Telemetry.log("8. RPM Error", String.format(Locale.US, "%+.1f RPM (Target=%.0f, Current=%.0f)", rpmError, bioBuzzFlywheelShooter.getTargetRpm(), bioBuzzFlywheelShooter.getCurrentRpm()));
            Telemetry.log("9. Hood Target Position", String.format(Locale.US, "%.3f (95°=0.00, 60°=0.40)", solution.hoodPosition()));
            Telemetry.log("10. Flight Time", String.format(Locale.US, "%.3f s", solution.timeOfFlightSeconds()));
            Telemetry.log("11. Battery Voltage", String.format(Locale.US, "%.2f V", bioBuzzFlywheelShooter.getVoltage()));
            Telemetry.log("12. Solution Validity", solution.isValid() ? "VALID" : "INVALID");
            Telemetry.log("13. Blocking Reasons", canFire ? "NONE (READY TO FIRE)" : goalSelector.shotBlockReason(solution, pose.y()));
            Telemetry.log("14. System Status", String.format(Locale.US, "AtSpeed=%s | Loop=%.1f ms", bioBuzzFlywheelShooter.atSpeed(), loopMs));
        }
    }

    @Override
    public void end() {
        Telemetry.log("Status", "End");
        bioBuzzFlywheelShooter.setSpinning(false).schedule();
        bioBuzzFlywheelShooter.update(null);
        robot.shooter.setSpinning(false).schedule();
        robot.intakeTransfer.stop().schedule();
    }
}
