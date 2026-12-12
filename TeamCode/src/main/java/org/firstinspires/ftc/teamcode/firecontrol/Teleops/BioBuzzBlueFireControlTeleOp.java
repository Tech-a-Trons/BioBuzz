/*
 * BioBuzzBlueFireControlTeleOp.java - Blue Alliance TeleOp with BioBuzz Fire Control SOTM
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol.Teleops;

import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Blue Alliance FireControl TeleOp")
public class BioBuzzBlueFireControlTeleOp extends BioBuzzAllianceFireControlTeleOp {
    public BioBuzzBlueFireControlTeleOp(ProtoBot robot) {
        super(robot, "BLUE");
    }
}
