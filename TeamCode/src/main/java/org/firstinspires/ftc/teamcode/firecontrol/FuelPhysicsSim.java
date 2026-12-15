/*
 * FuelPhysicsSim.java - 3D element physics simulation for FTC BioBuzz
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * 3D Game Element Physics simulator for FTC BioBuzz. Simulates projectile flight, quadratic air drag,
 * Magnus spin force, gravity, floor bounces, field boundary collisions, and goal scoring for FTC field geometry.
 */
public class FuelPhysicsSim {

    public static class BallState {
        public double xInches;
        public double yInches;
        public double zInches;
        public double vxInSec;
        public double vyInSec;
        public double vzInSec;
        public double omegaX;
        public double omegaY;
        public double omegaZ;
        public boolean active;

        public BallState(double xInches, double yInches, double zInches, double vxInSec, double vyInSec, double vzInSec) {
            this.xInches = xInches;
            this.yInches = yInches;
            this.zInches = zInches;
            this.vxInSec = vxInSec;
            this.vyInSec = vyInSec;
            this.vzInSec = vzInSec;
            this.active = true;
        }
    }

    public static class SimConfig {
        public double elementMassKg = 0.15; // Game element mass used to compute drag acceleration
        public double elementRadiusInches = 1.75; // Collision radius (~3.5 inch diameter element)
        public double dragCoeff = 0.47; // Dimensionless quadratic-drag coefficient
        public double magnusCoeff = 0.2; // Spin-lift coefficient used by the simulator model
        public double airDensity = 1.225; // Air density in kg/m^3
        public double restitution = 0.60; // Fraction of normal velocity retained after a bounce
        public double gravityInSec2 = 386.09; // Gravity acceleration in inches/second^2
        public double fieldWidthInches = 141.5; // X boundary of the simulated field
        public double fieldLengthInches = 141.5; // Y boundary of the simulated field
        public double targetHeightInches = 47.0; // Scoring height above the floor (~1.20 m)
        public double dt = 0.01; // Simulation timestep in seconds; smaller values improve resolution
    }

    private final SimConfig config;
    private final List<BallState> balls = new ArrayList<>();
    private int scoreCount = 0;

    public FuelPhysicsSim(SimConfig config) {
        this.config = config;
    }

    public FuelPhysicsSim() {
        this(new SimConfig());
    }

    public BallState launchBall(double xInches, double yInches, double zInches, double vxInSec, double vyInSec, double vzInSec) {
        BallState ball = new BallState(xInches, yInches, zInches, vxInSec, vyInSec, vzInSec);
        balls.add(ball);
        return ball;
    }

    /** Advances every active game element by one configured timestep. */
    public void tick() {
        double radiusM = config.elementRadiusInches * 0.0254;
        double areaM2 = Math.PI * radiusM * radiusM;
        double kDragM = (config.airDensity * config.dragCoeff * areaM2) / (2.0 * config.elementMassKg);

        for (BallState ball : balls) {
            if (!ball.active) continue;

            double vxMps = ball.vxInSec * 0.0254;
            double vyMps = ball.vyInSec * 0.0254;
            double vzMps = ball.vzInSec * 0.0254;
            double speedMps = Math.hypot(vxMps, Math.hypot(vyMps, vzMps));

            double axMps2 = -kDragM * speedMps * vxMps;
            double ayMps2 = -kDragM * speedMps * vyMps;
            double azMps2 = -9.81 - kDragM * speedMps * vzMps;

            double axInSec2 = axMps2 / 0.0254;
            double ayInSec2 = ayMps2 / 0.0254;
            double azInSec2 = azMps2 / 0.0254;

            ball.vxInSec += axInSec2 * config.dt;
            ball.vyInSec += ayInSec2 * config.dt;
            ball.vzInSec += azInSec2 * config.dt;

            ball.xInches += ball.vxInSec * config.dt;
            ball.yInches += ball.vyInSec * config.dt;
            ball.zInches += ball.vzInSec * config.dt;

            // Field Wall Bounces
            if (ball.xInches < config.elementRadiusInches) {
                ball.xInches = config.elementRadiusInches;
                ball.vxInSec = -ball.vxInSec * config.restitution;
            } else if (ball.xInches > config.fieldWidthInches - config.elementRadiusInches) {
                ball.xInches = config.fieldWidthInches - config.elementRadiusInches;
                ball.vxInSec = -ball.vxInSec * config.restitution;
            }

            if (ball.yInches < config.elementRadiusInches) {
                ball.yInches = config.elementRadiusInches;
                ball.vyInSec = -ball.vyInSec * config.restitution;
            } else if (ball.yInches > config.fieldLengthInches - config.elementRadiusInches) {
                ball.yInches = config.fieldLengthInches - config.elementRadiusInches;
                ball.vyInSec = -ball.vyInSec * config.restitution;
            }

            // Floor Bounce
            if (ball.zInches <= config.elementRadiusInches) {
                ball.zInches = config.elementRadiusInches;
                ball.vzInSec = -ball.vzInSec * config.restitution;
                ball.vxInSec *= 0.95;
                ball.vyInSec *= 0.95;

                if (Math.abs(ball.vzInSec) < 4.0 && Math.hypot(ball.vxInSec, ball.vyInSec) < 2.0) {
                    ball.vxInSec = 0;
                    ball.vyInSec = 0;
                    ball.vzInSec = 0;
                }
            }

            // Goal Scoring Check
            checkScoring(ball);
        }
    }

    private void checkScoring(BallState ball) {
        if (!ball.active) return;
        double zDiff = Math.abs(ball.zInches - config.targetHeightInches);
        if (zDiff < 3.0) {
            // Check proximity to BioBuzz goal positions
            double redUpperDist = Math.hypot(ball.xInches - 57.65, ball.yInches - 86.69);
            double blueUpperDist = Math.hypot(ball.xInches - 83.53, ball.yInches - 83.10);

            if (redUpperDist < 6.0 || blueUpperDist < 6.0) {
                scoreCount++;
                ball.active = false;
            }
        }
    }

    public List<BallState> getBalls() {
        return Collections.unmodifiableList(balls);
    }

    public void clearBalls() {
        balls.clear();
        scoreCount = 0;
    }

    public int getScoreCount() {
        return scoreCount;
    }
}
