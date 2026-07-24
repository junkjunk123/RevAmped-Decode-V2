package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.math.MathFunctions.quadraticFit;

import android.annotation.SuppressLint;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

@TeleOp
public class HeadingPredictiveTuner extends OpMode {
    private static final double[] TEST_POWERS =
            {1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2};
    private static final double BRAKING_POWER = 0.2;

    private static final int DRIVE_TIME_MS = 1000;

    private enum State {
        START_MOVE,
        WAIT_DRIVE_TIME,
        APPLY_BRAKE,
        WAIT_BRAKE_TIME,
        RECORD,
        DONE
    }

    private static class BrakeRecord {
        double timeMs;
        Pose pose;
        double velocity;

        BrakeRecord(double timeMs, Pose pose, double velocity) {
            this.timeMs = timeMs;
            this.pose = pose;
            this.velocity = velocity;
        }
    }

    private State state = State.START_MOVE;

    private final ElapsedTime timer = new ElapsedTime();

    private int iteration = 0;

    private double startPosition;
    private double measuredVelocity;

    private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
    private final List<BrakeRecord> brakeData = new ArrayList<>();
    
    private Follower follower;
    private Telemetry telemetryM;

    @Override
    public void init() {}

    @Override
    public void init_loop() {
        follower = Constants.createFollower(hardwareMap);
        telemetryM = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetryM.addLine("The robot will move forwards and backwards starting at max speed and slowing down.");
        telemetryM.addLine("Make sure you have enough room. Leave at least 4-5 feet.");
        telemetryM.addLine("After stopping, kFriction and kBraking will be displayed.");
        telemetryM.addLine("Make sure to turn the timer off.");
        telemetryM.addLine("Press B on game pad 1 to stop.");
        telemetryM.update();
        follower.update();
    }

    @Override
    public void start() {
        timer.reset();
        follower.update();
        follower.startTeleOpDrive(true);
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        follower.update();

        if (gamepad1.b) {
            requestOpModeStop();
            return;
        }

        double direction = (iteration % 2 == 0) ? 1 : -1;

        switch (state) {
            case START_MOVE: {
                if (iteration >= TEST_POWERS.length) {
                    state = HeadingPredictiveTuner.State.DONE;
                    break;
                }

                double currentPower = TEST_POWERS[iteration];
                follower.setTeleOpDrive(0, 0, currentPower * direction, true);

                timer.reset();
                state = HeadingPredictiveTuner.State.WAIT_DRIVE_TIME;
                break;
            }

            case WAIT_DRIVE_TIME: {
                if (timer.milliseconds() >= DRIVE_TIME_MS) {
                    measuredVelocity = Math.abs(follower.getAngularVelocity());
                    startPosition = follower.getTotalHeading();
                    state = State.APPLY_BRAKE;
                }
                break;
            }

            case APPLY_BRAKE: {
                follower.setTeleOpDrive(0, 0, -BRAKING_POWER * direction, true);

                timer.reset();
                state = State.WAIT_BRAKE_TIME;
                break;
            }

            case WAIT_BRAKE_TIME: {
                double t = timer.milliseconds();
                Pose currentPose = follower.getPose();
                double currentVelocity = Math.abs(follower.getAngularVelocity());

                brakeData.add(new BrakeRecord(t, currentPose, currentVelocity));

                if (currentVelocity * direction <= 0) {
                    state = State.RECORD;
                }
                break;
            }

            case RECORD: {
                double endPosition = follower.getTotalHeading();
                double brakingDistance = Math.abs(startPosition - endPosition);

                velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

                telemetryM.addData("Test " + iteration,
                        String.format("v=%.3f  d=%.3f", measuredVelocity,
                                brakingDistance));
                telemetryM.update();

                iteration++;
                state = State.START_MOVE;

                break;
            }

            case DONE: {
                follower.setTeleOpDrive(0, 0,0);

                double[] coefficients = quadraticFit(velocityToBrakingDistance);

                telemetryM.addLine("Tuning Complete");
                telemetryM.addLine("Braking Profile:");
                telemetryM.addData("kQuadratic", coefficients[1]);
                telemetryM.addData("kLinear", coefficients[0]);
                telemetryM.update();
                telemetryM.addLine("Tuning Complete");
                telemetryM.addLine("Braking Profile:");
                telemetryM.addData("kQuadraticFriction", coefficients[1]);
                telemetryM.addData("kLinearBraking", coefficients[0]);
                for (HeadingPredictiveTuner.BrakeRecord record : brakeData) {
                    Pose p = record.pose;
                    telemetryM.addLine(String.format("t=%.0f ms, x=%.2f, y=%.2f, θ=%.2f, v=%.2f",
                            record.timeMs, p.getX(), p.getY(),
                            p.getHeading(),
                            record.velocity));
                }
                telemetryM.update();
                break;
            }
        }
    }
}