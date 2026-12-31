package org.firstinspires.ftc.teamcode.Season.TeleOp.Comp1;

import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Red Alliance TeleOp")
public class RedTeleop extends AllianceTeleop {
    public RedTeleop(ProtoBot robot) { super(robot, "RED"); }
}