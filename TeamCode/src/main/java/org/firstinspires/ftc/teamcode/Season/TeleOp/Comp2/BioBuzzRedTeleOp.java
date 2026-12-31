package org.firstinspires.ftc.teamcode.Season.TeleOp.Comp2;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@TeleOp(name = "BioBuzz Red")
public class BioBuzzRedTeleOp extends BioBuzzTeleOpBase {
    @Override
    protected String alliance() { return "RED"; }

    @Override
    protected Pose startPose() { return new Pose(55.0, 8.0, Math.toRadians(90)); }
}