package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.utils.math.calc.Differentiator;

import java.util.Arrays;

@TeleOp
public class FlywheelLQRTuner extends OpMode {
    private Flywheel flywheel;
    private final double[] u = new double[trials];
    private final double[] v = new double[trials];
    private final double[] a = new double[trials];
    private final double[] t = new double[trials];
    private Differentiator differentiator;
    private int trial = 0;
    private static final int trials = 1000;
    private VoltageSensor sensor;
    private ElapsedTime timer;

    @Override
    public void init() {
        flywheel = new Flywheel(hardwareMap);
        differentiator = new Differentiator(() -> 0.0, flywheel::getVelocity);
        sensor = hardwareMap.voltageSensor.iterator().next();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        timer = new ElapsedTime();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        differentiator.update();

        if (trial < trials) {
            double power = (double) trial / trials;
            flywheel.setPower(power);
            v[trial] = flywheel.getVelocity();
            u[trial] = power * sensor.getVoltage();
            a[trial] = differentiator.calculate();
            t[trial] = timer.seconds();
            trial++;
        } else {
            flywheel.setPower(0);
        }

        telemetry.addData("trial", trial);
        telemetry.addData("vel", Arrays.toString(v));
        telemetry.addData("accel", Arrays.toString(a));
        telemetry.addData("voltage", Arrays.toString(u));
        telemetry.addData("time", Arrays.toString(t));
        telemetry.update();
    }
}
