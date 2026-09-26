package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.data.Pair;
import org.firstinspires.ftc.teamcode.utils.math.MathUtil;
import org.firstinspires.ftc.teamcode.utils.math.calc.Vector2D;

import java.util.Stack;

@Config
@TeleOp
public class HeadingFitter extends OpMode {
    private record Twist(double vx, double vy, double omega) {
        Twist(Vector linear, double omega) {
            this(linear.getXComponent(), linear.getYComponent(), omega);
        }
    }

    public static double POWER = 0.3;
    public static double TRIAL_RUNTIME = 3;
    private final ElapsedTime timer = new ElapsedTime();
    private final Stack<Pair<Pose, Twist>> poses = new Stack<>();
    private Follower follower;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose());
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        //follower.update();
        follower.startTeleOpDrive();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        follower.update();

        if (timer.seconds() < TRIAL_RUNTIME) {
            follower.setTeleOpDrive(0, 0, POWER, false);
            poses.push(new Pair<>(follower.getPose(),
                    new Twist(follower.getVelocity().transform(MathUtil.rotMatrix(-follower.getHeading())), follower.getAngularVelocity())));
        } else {
            follower.setTeleOpDrive(0, 0, 0);
        }

        poses.forEach(p -> telemetry.addLine(p.toString()));
        telemetry.update();
    }
}
