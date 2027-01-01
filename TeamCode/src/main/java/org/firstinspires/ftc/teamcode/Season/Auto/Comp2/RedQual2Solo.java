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

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.BaseSubsystemExamples.Simplenextrobot;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;
import org.firstinspires.ftc.teamcode.Season.TeleOp.Comp1.PoseStorage;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.firecontrol.NewShooterLeds;
import org.firstinspires.ftc.teamcode.firecontrol.VoltageCompensation;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous(name = "Red Solo Q2", group = "Q2")
public class RedQual2Solo extends NextOpMode {
    ProtoBot robot;
    public RedQual2Solo(ProtoBot robot) { super(robot); this.robot = robot; }

    // ---------------- Shooter calibration (same values as the teleop) ----------------
    private static final double WALL_X = 58.0, WALL_Y = 8.0, WALL_SHOT_RPM = 3055, WALL_SHOT_VOLTS = 13.31, WALL_SHOT_HOOD = 0.137+0.11;
    private static final double CLOSE_X = 59.0, CLOSE_Y = 22, CLOSE_SHOT_RPM = 3154, CLOSE_SHOT_VOLTS = 12.36, CLOSE_SHOT_HOOD = 0.091+0.11;
    private static final double CLOSEST_X = 58.16, CLOSEST_Y = 29, CLOSEST_SHOT_RPM = 3115, CLOSEST_SHOT_VOLTS = 12.18, CLOSEST_SHOT_HOOD = 0.035+0.11;

    private static final double WALL_RPM_PER_VOLT = -104.4;
    private static final double CLOSE_RPM_PER_VOLT = -111.9;
    private static final double CLOSEST_RPM_PER_VOLT = -261.2;

    private static final double KP = 0.00024;
    private static final double HOOD_MIN = 0.0, HOOD_MAX = 0.29;

    private static final double HOOD_PER_RPM = 0;             // same as teleop: off
    private static final double ASSIST_DEADBAND_RPM = 20;
    private static final double MAX_HOOD_ASSIST = 0.03;
    private static final double SETTLED_ERROR_RPM = 0;

    // ---------------- Mechanisms ----------------
    private static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.15;
    private static final double RAMP_DOWN = 0.0, RAMP_UP = 1.0;

    // The ramp cannot be raised inside these: {minX, maxX, minY, maxY}
    private static final double[][] FLOWER_ZONES = {
            {0, 29, 34, 61},             // left
            {34, 61, 112.5, 141.5},      // top
            {112.5, 141.5, 80.5, 107.5}, // right
            {80.5, 107.5, 0, 29}         // bottom
    };

    // ---------------- Auto timing (tune these) ----------------
    private static final double SPINUP_TIMEOUT_MS = 3000;
    private static final double GATE_DELAY_MS = 250;
    private static final double FEED_MS = 1000;
    private static final double AFTER_CLOSE_MS = 500;
    private static final double PULSE_TOTAL_MS = 1000; // how long the gate flaps
    private static final double GATE_PULSE_MS = 100;   // time open, then time closed

    // ---------------- Hardware and state ----------------
    private Follower follower;
    private BioBuzzGoalSelector goal;
    private BioBuzzFlywheelShooter shooter;
    private BioBuzzTurret turret;
    private NewShooterLeds leds;
    private VoltageSensor battery;
    private DcMotor intakeMotor, transferMotor;
    private Servo rampServo, gateServo, hoodServo;

    private boolean initialized = false;
    private boolean spinRequested = false, lastSpin = false;
    private boolean feeding = false;
    private boolean gatePulsing = false;
    private long pulseStart;
    private boolean rampIsUp = false;
    private double spinVolts, shooterScale;
    private double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;
    private double wallDist, closeDist, closestDist;

    // ---------------- Points ----------------
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55, 8, 180);
    private final Pose path1 = poseFactory.of(13.8984, 8, 180);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    // ================= Commands you can call in autoRoutine =================

    /** Starts the flywheel. Call while the robot is still, so the voltage reading is accurate. */
    private Command spinUp() {
        return instant(() -> {
            if (!spinRequested) spinVolts = battery.getVoltage();
            spinRequested = true;
        });
    }

    private Command stopShooter() {
        return instant(() -> spinRequested = false);
    }

    /** Spin up, wait for speed, open gate, feed, then close and stop. */
    private Command shoot() {
        return sequential(
                spinUp(),
                race(waitUntil(() -> shooterReady() && canFeed()), waitMs(SPINUP_TIMEOUT_MS)),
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

    /** Ignored if the robot is inside a flower zone. */
    private Command rampUp() {
        return instant(() -> {
            if (!nearFlower(follower.pose())) rampIsUp = true;
        });
    }

    private Command rampDown() {
        return instant(() -> rampIsUp = false);
    }

    private Command toggleUpperCell() {
        return instant(() -> goal.toggleUpperCellUp());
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
        return goal.isRobotOnSelectedCellSide(follower.pose().y());
    }

    private boolean shooterReady() {
        double target = shooter.getTargetRpm();
        return lastSpin && Math.abs(target - shooter.getCurrentRpm()) <= 0.05 * target;
    }

    private static boolean nearFlower(Pose p) {
        for (double[] z : FLOWER_ZONES) {
            if (p.x() >= z[0] && p.x() <= z[1] && p.y() >= z[2] && p.y() <= z[3]) return true;
        }
        return false;
    }

    private static double rpmAtVolts(double volts, double shotRpm, double shotVolts, double rpmPerVolt) {
        return shotRpm + rpmPerVolt * (volts - shotVolts);
    }

    // Quadratic through the three calibration shots, held at the end values outside that range
    private double fitByDistance(double d, double wall, double close, double closest) {
        d = Range.clip(d, Math.min(wallDist, closestDist), Math.max(wallDist, closestDist));
        return wall * (d - closeDist) * (d - closestDist) / ((wallDist - closeDist) * (wallDist - closestDist))
                + close * (d - wallDist) * (d - closestDist) / ((closeDist - wallDist) * (closeDist - closestDist))
                + closest * (d - wallDist) * (d - closeDist) / ((closestDist - wallDist) * (closestDist - closeDist));
    }

    /** Runs every loop: distance + voltage to RPM and hood. */
    private void updateShooter(Pose pose) {
        double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());

        double targetRpm = fitByDistance(distance,
                rpmAtVolts(spinVolts, WALL_SHOT_RPM, WALL_SHOT_VOLTS, WALL_RPM_PER_VOLT),
                rpmAtVolts(spinVolts, CLOSE_SHOT_RPM, CLOSE_SHOT_VOLTS, CLOSE_RPM_PER_VOLT),
                rpmAtVolts(spinVolts, CLOSEST_SHOT_RPM, CLOSEST_SHOT_VOLTS, CLOSEST_RPM_PER_VOLT));
        targetRpm = Range.clip(targetRpm, 200, 6000);

        double hoodPos = Range.clip(
                fitByDistance(distance, WALL_SHOT_HOOD, CLOSE_SHOT_HOOD, CLOSEST_SHOT_HOOD),
                HOOD_MIN, HOOD_MAX);

        shooter.setKp(KP);
        // Undo the scale the shooter applied last loop, so its final target equals targetRpm
        double command = targetRpm / shooterScale;
        shooter.setManualTargetRpm(command);
        if (spinRequested != lastSpin) {
            shooter.setSpinning(spinRequested).schedule();
            lastSpin = spinRequested;
        }
        shooter.update();

        double applied = shooter.getTargetRpm();
        if (spinRequested && applied > 0) shooterScale = Range.clip(applied / command, 0.8, 1.2);

        if (spinRequested) {
            double shortfall = shooter.getTargetRpm() - shooter.getCurrentRpm() - SETTLED_ERROR_RPM;
            double excess = Math.max(0, Math.abs(shortfall) - ASSIST_DEADBAND_RPM);
            double assist = Range.clip(Math.signum(shortfall) * excess * HOOD_PER_RPM,
                    -MAX_HOOD_ASSIST, MAX_HOOD_ASSIST);
            hoodPos = Range.clip(hoodPos + assist, HOOD_MIN, HOOD_MAX);
        }

        if (hoodServo != null) hoodServo.setPosition(hoodPos);
        leds.update();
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
        if (intakeMotor != null) intakeMotor.setPower(intakePower);
        if (transferMotor != null) transferMotor.setPower(transferPower);
        if (gateServo != null) gateServo.setPosition(gatePos);
        if (rampServo != null) rampServo.setPosition(rampIsUp ? RAMP_UP : RAMP_DOWN);
    }

    private void initHardware() {
        if (initialized) return; // disabledPeriodic loops, so only do this once
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        goal = new BioBuzzGoalSelector();
        goal.setAlliance("RED");
        goal.update(WALL_Y);
        wallDist = Math.hypot(goal.x() - WALL_X, goal.y() - WALL_Y);
        closeDist = Math.hypot(goal.x() - CLOSE_X, goal.y() - CLOSE_Y);
        closestDist = Math.hypot(goal.x() - CLOSEST_X, goal.y() - CLOSEST_Y);

        shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goal);
        leds = new NewShooterLeds();
        leds.init(hardwareMap, shooter);
        turret = new BioBuzzTurret();
        turret.init(hardwareMap, follower, goal);
        turret.setFireControl(null); // aim only: this OpMode controls the hood

        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intake");
        transferMotor = hardwareMap.tryGet(DcMotor.class, "transfer");
        if (transferMotor != null) transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        rampServo = hardwareMap.tryGet(Servo.class, "ramp");
        gateServo = hardwareMap.tryGet(Servo.class, "gate");
        hoodServo = hardwareMap.tryGet(Servo.class, "hood");

        battery = hardwareMap.voltageSensor.iterator().next();
        spinVolts = battery.getVoltage();
        shooterScale = VoltageCompensation.rpmScale(spinVolts);

        initialized = true;
    }

    // ================= Routine =================

    private Command autoRoutine() {
        return sequential(
                shoot()//,                  // preload, robot still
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
        goal.update(pose.y());
        turret.update();

        Scheduler.execute();   // commands set what we want
        updateShooter(pose);   // then the hardware follows
        applyMechanisms();

        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading", Math.toDegrees(pose.heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("RPM", "%.0f / %.0f", shooter.getCurrentRpm(), shooter.getTargetRpm());
        telemetry.addData("Spin-up voltage", "%.2f V", spinVolts);
        telemetry.addData("Can feed", canFeed());
        telemetry.update();
    }

    @Override
    public void end() {
        Telemetry.log("Status", "End");
        if (!initialized) return;
        PoseStorage.pose = follower.pose(); // teleop starts from here
        shooter.setSpinning(false).schedule();
        shooter.update();
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
        if (gateServo != null) gateServo.setPosition(GATE_CLOSED);
    }
}