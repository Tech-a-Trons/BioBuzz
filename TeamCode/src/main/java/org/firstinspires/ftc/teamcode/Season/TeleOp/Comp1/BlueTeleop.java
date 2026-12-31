package org.firstinspires.ftc.teamcode.Season.TeleOp.Comp1;

import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Robot.ProtoBot;

import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "Blue Alliance TeleOp")
public class BlueTeleop extends AllianceTeleop {
    public BlueTeleop(ProtoBot robot) { super(robot, "BLUE"); }
}