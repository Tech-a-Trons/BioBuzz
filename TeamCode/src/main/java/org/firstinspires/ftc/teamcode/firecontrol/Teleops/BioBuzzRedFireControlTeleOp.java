/*
 * BioBuzzRedFireControlTeleOp.java - Red Alliance TeleOp with BioBuzz Fire Control SOTM
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol.Teleops;

import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Red Alliance FireControl TeleOp")
public class BioBuzzRedFireControlTeleOp extends BioBuzzAllianceFireControlTeleOp {
    public BioBuzzRedFireControlTeleOp(ProtoBot robot) {
        super(robot, "RED");
    }
}
