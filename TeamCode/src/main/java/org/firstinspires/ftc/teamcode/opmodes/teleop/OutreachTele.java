package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import org.firstinspires.ftc.teamcode.ivy.commands.Infinite;
import org.firstinspires.ftc.teamcode.ivy.commands.Instant;
import org.firstinspires.ftc.teamcode.ivy.commands.Wait;
import org.firstinspires.ftc.teamcode.ivy.commands.WaitUntil;
import org.firstinspires.ftc.teamcode.ivy.groups.Parallel;
import org.firstinspires.ftc.teamcode.ivy.groups.Sequential;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.RobotStateHandler;
import org.firstinspires.ftc.teamcode.mechanisms.TeleOpStateHandler;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeDistanceSensors;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.FlywheelController;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.TrackingThread;
import org.firstinspires.ftc.teamcode.opmodes.OpModeCommand;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.commands.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.commands.Conditional;
import org.firstinspires.ftc.teamcode.utils.commands.GamepadEx;
import org.firstinspires.ftc.teamcode.utils.data.FloatSupplier;
import org.firstinspires.ftc.teamcode.utils.math.projectile.SimpleShooterMath;

@TeleOp(name = "Outreach TeleOp")
public class OutreachTele extends OpModeCommand {
    private static GamepadEx gamepad_1;
    private static GamepadEx gamepad_2;
    private Robot robot;
    private TeleOpStateHandler tsh;
    public static int rumbleMS;
    public enum SwappableControl {
        GUEST,
        ADMIN
    }
    private SwappableControl driveControl = SwappableControl.GUEST;
    private SwappableControl armControl = SwappableControl.GUEST;


    @Override
    public void initialize() {
        robot = new Robot(hardwareMap);
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(),telemetry);
        gamepad_1 = new GamepadEx(gamepad1);
        gamepad_2 = new GamepadEx(gamepad2);
        tsh = RobotStateHandler.createTeleOpStateHandler(robot);
        gamepad_1.left_trigger_button(FloatSupplier::isPress);
        gamepad_1.right_trigger_button(FloatSupplier::isPress);
        gamepad_2.left_trigger_button(FloatSupplier::isPress);
        gamepad_2.right_trigger_button(FloatSupplier::isPress);

        schedule(new Infinite(() -> {
            robot.update();
            robot.drivetrain.arcadeDrive(driveControl == SwappableControl.GUEST ? gamepad1 : gamepad2);
            telemetry.update();
        }));

        schedule(
            new Sequential(
                new WaitUntil(() -> !opModeInInit()),
                new Instant(robot::initialize),
                new Instant(() -> {
                    IntakeDistanceSensors.useSensors = true;
                    TrackingThread.velocityCompensation = false;
                    TrackingThread.trackHood = false;
                    TrackingThread.trackTurret = false;
                }),
                new Instant(() -> robot.intake(true)),
                new Instant(robot.flywheel::near),
                new Wait(500)
            )
        );
    }

    @Override
    public void execute(){
        //updates
        gamepad_1.update();
        gamepad_2.update();

//        Auto Transfer (Robot is at intake AND the sensors are on AND robot has three)
        if ((armControl == SwappableControl.GUEST ? gamepad_1 : gamepad_2).left_bumper.isRisingEdge() || (robot.intake.distanceSensors.isOn()  && robot.intake.hasThree() && tsh.atState(RobotStateHandler.CycleState.INTAKE))){
            schedule(
                    tsh.runTransition(
                            () -> {
                                schedule(
                                    new Parallel(
                                        robot.transfer(),
                                        new Instant(() -> (driveControl == SwappableControl.GUEST ? gamepad_1 : gamepad_2).rumble(rumbleMS))
                                    )
                                );
                            },
                            RobotStateHandler.CycleState.DRIVE_TO_SHOOT
                    )
            );
        }

        //Stop transfer motor (Robot is at intake AND the sensors are on AND robot has a ball in the transfer)
        if (robot.intake.distanceSensors.isOn() && robot.intake.ballInTransfer() && tsh.atState(RobotStateHandler.CycleState.INTAKE)){
            schedule(new Instant(robot::stopFeeder));
        }

        //====================ROBOT DRIVE CONTROLS===================

        //Hold Shoot
        if ((armControl == SwappableControl.GUEST ? gamepad_1 : gamepad_2).right_bumper.isRisingEdge()){
            schedule(
                new Sequential(
                    new WaitUntil(() -> robot.flywheel.getController().getMode().equals(FlywheelController.Mode.HOLD)),
                    tsh.runTransition(
                        robot.autoShoot(),
                        RobotStateHandler.CycleState.SHOOT
                    )
                )
            );
        }

        //Resolve after hold is done rumbles if too close to goal
        if ((armControl == SwappableControl.GUEST ? gamepad_1 : gamepad_2).right_bumper.isFallingEdge()){
            schedule(
                tsh.runTransition(
                    new Sequential(
                        robot.stopCleanup(),
                        new Instant(() -> robot.intake(true))
                    ),
                    RobotStateHandler.CycleState.INTAKE
                )
            );
        }

        //Near Preset
        if ((armControl == SwappableControl.GUEST ? gamepad_1 : gamepad_2).dpad_down.isRisingEdge()){
            robot.shootNear();
        }
        //Medium Preset
        if ((armControl == SwappableControl.GUEST ? gamepad_1 : gamepad_2).dpad_left.isRisingEdge()){
            robot.shootMedium();
        }
        //Corner Preset
        if ((armControl == SwappableControl.GUEST ? gamepad_1 : gamepad_2).dpad_right.isRisingEdge()){
            robot.shootCorner();
        }

        //====================CONTROL PANEL===================
        //Stop tele for outreach
        if (gamepad_2.back.isRisingEdge()){
            requestOpModeStop();
        }

        if (gamepad_2.left_trigger_button.isRisingEdge()){
            driveControl = driveControl.equals(SwappableControl.ADMIN) ? SwappableControl.GUEST : SwappableControl.ADMIN;
        }

        if (gamepad_2.right_trigger_button.isRisingEdge()){
            armControl = armControl.equals(SwappableControl.ADMIN) ? SwappableControl.GUEST : SwappableControl.ADMIN;
        }


        //Telemetry
        telemetry.addData("Drive",driveControl.name());
        telemetry.addData("Arm",armControl.name());
    }
}