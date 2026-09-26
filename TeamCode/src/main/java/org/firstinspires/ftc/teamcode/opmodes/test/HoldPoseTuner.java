package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierPoint;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp
public class HoldPoseTuner extends OpMode {
    private Follower follower;
    public static double translationalP;
    public static double translationalF;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        BezierPoint start = new BezierPoint(new Pose());
        follower.followPath(new Path(start));
        follower.drivetrain.startTeleopDrive();
    }

    @Override
    public void loop() {
        follower.setTranslationalPIDFCoefficients(new PIDFCoefficients(translationalP, 0, 0, translationalF));
        follower.update();
    }
}
