/*
 * BioBuzzBlueTurretTeleOp.java - Blue Alliance Turret TeleOp with SOTM
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol.TurretTeleops;

import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import dev.nextftc.robot.opmode.NextTeleop;

/** Registers the shared turret fire-control TeleOp for the blue alliance. */
@NextTeleop(name = "Blue Alliance Turret FireControl TeleOp")
public class BioBuzzBlueTurretTeleOp extends BioBuzzAllianceTurretTeleOp {
    public BioBuzzBlueTurretTeleOp(ProtoBot robot) {
        super(robot, "BLUE");
    }
}
