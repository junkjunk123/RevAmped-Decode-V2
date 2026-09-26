package org.firstinspires.ftc.teamcode.opmodes.test;

import org.firstinspires.ftc.teamcode.ivy.commands.Infinite;
import org.firstinspires.ftc.teamcode.ivy.commands.Instant;
import org.firstinspires.ftc.teamcode.ivy.groups.Parallel;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.opmodes.OpModeCommand;
import org.firstinspires.ftc.teamcode.utils.commands.channel.Channel;
import org.firstinspires.ftc.teamcode.utils.commands.channel.Channels;

@Disabled
@TeleOp
public class AutomatedTest extends OpModeCommand {
    @Override
    public void initialize() {
        Robot robot = new Robot(hardwareMap);
        Channel<String> channel = Channels.stream();

        schedule(
                new Instant(robot.hood::near),
                new Parallel(
                        robot.intake.intakeMotor.test().subscribe(channel),
                        //robot.turret.test().subscribe(channel),
                        robot.flywheel.test().subscribe(channel)
                ),
                new Infinite(() -> {
                            int i = -1;
                            for (String line : channel.getStream()) {
                                i++;
                                telemetry.addData(String.valueOf(i), line);
                            }
                            telemetry.update();
                        }
                )
        );
    }

    @Override
    public void initializeLoop() {
        telemetry.addData("Automated Test", "Press play to begin");
        telemetry.update();
    }
}
