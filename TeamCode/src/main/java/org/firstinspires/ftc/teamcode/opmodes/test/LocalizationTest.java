package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp
public class LocalizationTest extends OpMode {
    private Follower follower;

    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.update();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    public void loop() {
        follower.update();
        telemetry.addData("pose", follower.getPose());
        telemetry.addData("totalHeading", follower.getTotalHeading());
        telemetry.update();
        telemetry.update();
    }
}
