package org.firstinspires.ftc.teamcode.Season.Auto.Comp2;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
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

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous(name = "First Tip Partner V1", group = "Q2")
public class RedFirstTipPartnerQ2 extends NextOpMode {
    ProtoBot robot;
    public RedFirstTipPartnerQ2(ProtoBot robot) { super(robot); this.robot = robot; }

    // ---------------- Auto timing (tune these) ----------------
    private static final double SPINUP_TIMEOUT_MS = 2000;
    private static final double GATE_DELAY_MS = 250;
    private static final double FEED_MS = 1000;
    private static final double AFTER_CLOSE_MS = 500;
    private static final double PULSE_TOTAL_MS = 100; // how long the gate flaps
    private static final double GATE_PULSE_MS = 100;   // time open, then time closed

    // ---------------- Hardware and state ----------------
    private Follower follower;
    private BioBuzzCommon common;

    private boolean initialized = false;
    private boolean feeding = false;
    private boolean gatePulsing = false;
    private long pulseStart;
    private boolean rampIsUp = false;
    private double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;

    // ---------------- Points ----------------
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(31, 8, 90);
    private final Pose path1 = poseFactory.of(9, 5, 180);
    private final Pose point2 = poseFactory.of(27.6766, 128.8514, 180);
    private final Pose point2Control1 = poseFactory.of(33.2432, 38.1736, 0);
    private final Pose point3 = poseFactory.of(24.8954, 46.6555, 180);
    private final Pose point3Control1 = poseFactory.of(30.397, 74.177, 0);
    private final Pose point4 = poseFactory.of(10.3438, 44, 180);

    private final Pose point5 = poseFactory.of(24.9322, 46.5533, 180);
    private final Pose point6 = poseFactory.of(31.241, 17.533, 180);

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    // ================= Commands you can call in autoRoutine =================

    /** Starts the flywheel. Call while the robot is still, so the voltage reading is accurate. */
    private Command spinUp() {
        return instant(() -> common.startSpin());
    }

    private Command stopShooter() {
        return instant(() -> common.stopSpin());
    }

    /** Spin up, wait for speed, open gate, feed, then close and stop. */
    private Command shoot() {
        return sequential(
                spinUp(),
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
                stopIntake(),   // also closes the gate
                stopShooter()
        );
    }

    private Command intake() {
        return setFeed(1, 1);
    }

    private Command repel() {
        return setFeed(-1, -1);
    }

    private Command outtake() {
        return setFeed(-1, 1);
    }

    private Command reverseTransfer() {
        return setFeed(0, -1);
    }

    /** Teleop R1: intake in while the transfer pushes back. */
    private Command intakeHoldBack() {
        return setFeed(1, -0.8);
    }

    private Command stopIntake() {
        return setFeed(0, 0);
    }

    private Command shootd() {return waitMs(4000);}

    /** Ignored if the robot is inside a flower zone. */
    private Command rampUp() {
        return instant(() -> {
            if (!BioBuzzCommon.nearFlower(follower.pose())) rampIsUp = true;
        });
    }

    private Command rampDown() {
        return instant(() -> rampIsUp = false);
    }

    private Command toggleUpperCell() {
        return instant(() -> common.goal.toggleUpperCellUp());
    }

    // ================= Helpers =================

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
        // Same safety as teleop: stop feeding if we leave the selected side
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

        initialized = true;
    }

    // ================= Routine =================

    private Command autoRoutine() {
        return sequential(
                rampUp(),
                shoot(),// preload, robot still
                stopShooter(),
                //shootd(),
                intake(),
                follow(follower, path1(). with(Constants.foresightConfig.maxPathSpeed.at(.75))),
                //repel(), //temp
                stopIntake(),
                follow(follower, path2()),
                //shootd(),
                shoot(),
stopShooter(),
                follow(follower, path3()),
rampDown(),
intake(),
                follow(follower, path4(). with(Constants.foresightConfig.maxPathSpeed.at(.75))),
                follow(follower, path5(). with(Constants.foresightConfig.maxPathSpeed.at(.75))),
rampUp(),
stopIntake(),
follow(follower,path6()),


// ramp down here

                shoot(),
stopShooter()

//                intake(),
//                follow(follower, path1()),
//                stopIntake(),
//                shoot()
        );
    }

    // ================= OpMode =================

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
        common.turret.update();

        Scheduler.execute();          // commands set what we want
        common.updateShooter(pose);   // then the hardware follows
        applyMechanisms();

        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading", Math.toDegrees(pose.heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("RPM", "%.0f / %.0f", common.shooter.getCurrentRpm(), common.shooter.getTargetRpm());
        telemetry.addData("Spin-up voltage", "%.2f V", common.spinVolts());
        telemetry.addData("Can feed", canFeed());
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