package org.firstinspires.ftc.teamcode.Season.TeleOp.Comp2;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@TeleOp(name = "BioBuzz Blue")
public class BioBuzzBlueTeleOp extends BioBuzzTeleOpBase {
    @Override
    protected String alliance() { return "BLUE"; }

    @Override
    protected Pose startPose() { return new Pose(86.5, 133.5, Math.toRadians(270)); }
}