/*
 * BioBuzzRedTurretTeleOp.java - Red Alliance Turret TeleOp with SOTM
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol.TurretTeleops;

import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import dev.nextftc.robot.opmode.NextTeleop;

/** Registers the shared turret fire-control TeleOp for the red alliance. */
@NextTeleop(name = "Red Alliance Turret FireControl TeleOp")
public class BioBuzzRedTurretTeleOp extends BioBuzzAllianceTurretTeleOp {
    public BioBuzzRedTurretTeleOp(ProtoBot robot) {
        super(robot, "RED");
    }
}
