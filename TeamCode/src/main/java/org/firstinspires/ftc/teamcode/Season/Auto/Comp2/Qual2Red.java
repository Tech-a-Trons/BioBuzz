package org.firstinspires.ftc.teamcode.Season.Auto.Comp2;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.Season.Subsystems.BioBuzzCommon.GATE_CLOSED;
import static org.firstinspires.ftc.teamcode.Season.Subsystems.BioBuzzCommon.GATE_OPEN;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.BioBuzzCommon;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;
import org.firstinspires.ftc.teamcode.Season.TeleOp.Comp1.PoseStorage;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous(name = "Qual2 Red", group = "Q2")
public class Qual2Red extends NextOpMode {
    ProtoBot robot;
    public Qual2Red(ProtoBot robot) { super(robot); this.robot = robot; }

    // ---------------- Auto timing (tune these) ----------------
    private static final double SPINUP_TIMEOUT_MS = 2000;
    private static final double GATE_DELAY_MS = 250;
    private static final double FEED_MS = 2500;        // same feed time as SoloRed
    private static final double PULSE_TOTAL_MS = 100;
    private static final double GATE_PULSE_MS = 100;

    // ---------------- Shot tuning (CHANGE THESE) ----------------
    // RPM trim: + shoots farther. Hood trim: + is a flatter shot, - is a higher arc.
    private static final double SHOT1_RPM_TRIM = 0, SHOT1_HOOD_TRIM = 0;      // preload
    private static final double SHOT2_RPM_TRIM = 250, SHOT2_HOOD_TRIM = 0.03;   // after garden
    private static final double SHOT3_RPM_TRIM = 0, SHOT3_HOOD_TRIM = 0.03;   // after flower

    // ---------------- Hardware and state ----------------
    private Follower follower;
    private BioBuzzCommon common;
    private BioBuzzGoalSelector redGoal;
    private BioBuzzTurret redTurret;
    private final boolean rampIsUp = true;   // ramp stays up (position 1) for the whole auto

    private boolean initialized = false;
    private boolean feeding = false;
    private boolean gatePulsing = false;
    private long pulseStart;
    private double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;

    // ---------------- Points ----------------
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(31, 8, 180);
    private final Pose garden = poseFactory.of(9, 4.5901, 185);
    private final Pose special = poseFactory.of(16.72, 5.09, 185);
    private final Pose point4Start = poseFactory.of(8.6416, 4.5901, 180);
    private final Pose point4 = poseFactory.of(48.7, 129, 270);
    private final Pose point4Control1 = poseFactory.of(21.9819, 122.0783, 0);
    private final Pose point4Control2 = poseFactory.of(59.0194, 112.8552, 0);
    private final Pose point5 = poseFactory.of(43.068, 112.3914, 90);
    private final Pose point6 = poseFactory.of(43.2944, 129.4933, 90);
    private final Pose jig = poseFactory.of(43.31, 119.61, 90);
    private final Pose jig2 = poseFactory.of(43.31, 123.21, 90);
    private final Pose point7 = poseFactory.of(43.1226, 106.4734, 90);
    private final Pose point8Start = poseFactory.of(43.1226, 112.4734, 90);
    private final Pose point8 = poseFactory.of(54.938, 112.6384, 260);
    private final Pose point9 = poseFactory.of(54.9036, 130, 270);
    private final Pose point10 = poseFactory.of(54.8896, 112.6602, 270);
    private final Pose point11 = poseFactory.of(11.5767, 112.6181, 270);

    // ---------------- Paths ----------------
    private Path toGarden() { return Paths.line(start, garden).linear(start, garden); }
    private Path special() { return Paths.line(garden, special).constant(special); }
    private Path special2() { return Paths.line(special, garden).constant(garden); }
    private Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4).linear(point4Start, point4);
    }
    private Path path5() { return Paths.line(point4, point5).linear(point4, point5); }
    private Path path6() { return Paths.line(point5, point6).constant(point6); }
    private Path jig1() { return Paths.line(point6, jig).constant(jig); }
    private Path jig2() { return Paths.line(jig, jig2).constant(jig2); }
    private Path path7() { return Paths.line(jig2, point7).constant(point7); }
    private Path path8() { return Paths.line(point8Start, point8).linear(point8Start, point8); }
    private Path path9() { return Paths.line(point8, point9).constant(point9); }
    private Path path10() { return Paths.line(point9, point10).constant(point10); }
    private Path path11() { return Paths.line(point10, point11).constant(point11); }

    // ---------------- Commands ----------------

    /** Spin up, wait for speed, open gate, feed, then close and stop. */
    private Command shoot(double rpmTrim, double hoodTrim) {
        return sequential(
                instant(() -> {
                    common.rpmTrim = rpmTrim;
                    common.hoodTrim = hoodTrim;
                    common.startSpin();
                }),
                race(waitUntil(() -> common.shooterReady() && canFeed()), waitMs(SPINUP_TIMEOUT_MS)),
                instant(() -> {
                    if (canFeed()) gatePos = GATE_OPEN;
                }),
                waitMs(GATE_DELAY_MS),
                instant(() -> {
                    if (canFeed()) {
                        feeding = true;
                        intakePower = 1;
                        transferPower = -1;
                    }
                }),
                waitMs(FEED_MS),
                instant(() -> {
                    gatePulsing = true;
                    pulseStart = System.currentTimeMillis();
                }),
                waitMs(PULSE_TOTAL_MS),
                setFeed(0, 0),   // also closes the gate
                instant(() -> common.stopSpin())
        );
    }

    private Command intake() { return setFeed(1, 1); }

    private Command stopIntake() { return setFeed(0, 0); }

    /** The preload should tip the HIVE, so the other CELL is now up. */
    private Command toggleUpperCell() {
        return instant(() -> common.goal.toggleUpperCellUp());
    }

    // ---------------- Helpers ----------------

    private Command setFeed(double intake, double transfer) {
        return instant(() -> {
            gatePulsing = false;
            feeding = false;
            intakePower = intake;
            transferPower = transfer;
            gatePos = GATE_CLOSED;
        });
    }

    private boolean canFeed() {
        return common.canFeed(follower.pose());
    }

    private void applyMechanisms() {
        // Stop feeding if we leave the selected side
        if (feeding && !canFeed()) {
            feeding = false;
            intakePower = 0;
            transferPower = 0;
            gatePos = GATE_CLOSED;
        }
        if (gatePulsing && feeding) {
            long step = (long) ((System.currentTimeMillis() - pulseStart) / GATE_PULSE_MS);
            gatePos = step % 2 == 0 ? GATE_CLOSED : GATE_OPEN;
        }
        common.setMechanisms(intakePower, transferPower, gatePos, rampIsUp);
    }

    private void initHardware() {
        if (initialized) return; // disabledPeriodic loops, so only do this once
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        common = new BioBuzzCommon(hardwareMap, follower);
        common.goal.setAlliance("RED");

        // Separate turret tied to a red-only goal
        redGoal = new BioBuzzGoalSelector();
        redGoal.setAlliance("RED");
        redTurret = new BioBuzzTurret();
        redTurret.init(hardwareMap, follower, redGoal);
        redTurret.setFireControl(null); // aim only

        initialized = true;
    }

    // ---------------- Routine ----------------

    private Command autoRoutine() {
        return sequential(
                // Preload, from the start position
                shoot(SHOT1_RPM_TRIM, SHOT1_HOOD_TRIM),
                toggleUpperCell(),

                // Garden
                intake(),
                follow(follower, toGarden().with(Constants.foresightConfig.maxPathSpeed.at(.75))),
                waitMs(1500),
                follow(follower, special().with(Constants.foresightConfig.maxPathSpeed.at(.7))),
                follow(follower, special2().with(Constants.foresightConfig.maxPathSpeed.at(.7))),
                waitMs(500),
                stopIntake(),
                follow(follower, path4()),
                shoot(SHOT2_RPM_TRIM, SHOT2_HOOD_TRIM),

                // Flower
                follow(follower, path5()),
                intake(),
                follow(follower, path6().with(Constants.foresightConfig.maxPathSpeed.at(1.0))),
                waitMs(700),
                follow(follower, jig1().with(Constants.foresightConfig.maxPathSpeed.at(1.0))),
                follow(follower, jig2().with(Constants.foresightConfig.maxPathSpeed.at(1.0))),
                follow(follower, path7().with(Constants.foresightConfig.maxPathSpeed.at(1.0))),
                stopIntake(),
                follow(follower, path8()),
                follow(follower, path9()),
                shoot(SHOT3_RPM_TRIM, SHOT3_HOOD_TRIM),

                // Park
                follow(follower, path10()),
                follow(follower, path11())
        );
    }

    // ---------------- OpMode ----------------

    @Override
    public void disabledPeriodic() {
        initHardware();
        Telemetry.log("Status", "Init");
    }

    @Override
    public void start() {
        initHardware();
        Telemetry.log("Status", "Start");
        schedule(autoRoutine());
    }

    @Override
    public void periodic() {
        follower.update();
        Pose pose = follower.pose();
        common.goal.update(pose.y());
        redGoal.update(pose.y());

        Scheduler.execute();          // commands set what we want
        common.updateShooter(pose);   // then the hardware follows
        applyMechanisms();
        redTurret.update();           // last, so nothing else overrides the aim

        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading", Math.toDegrees(pose.heading()));
        telemetry.addData("RPM", "%.0f / %.0f", common.shooter.getCurrentRpm(), common.shooter.getTargetRpm());
        telemetry.addData("Can feed", canFeed());
        telemetry.addData("Turret goal", "x %.1f  y %.1f", redTurret.getGoalX(), redTurret.getGoalY());
        telemetry.update();
    }

    @Override
    public void end() {
        Telemetry.log("Status", "End");
        if (!initialized) return;
        PoseStorage.pose = follower.pose(); // teleop starts from here
        common.stop();
    }
}