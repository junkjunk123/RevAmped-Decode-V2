package org.firstinspires.ftc.teamcode.utils.control;
import org.firstinspires.ftc.teamcode.utils.math.calc.Differentiator;

public class FlywheelLQRController {
    public static double kU, kV, kS, kB;
    public static double velTol, integralTol, dTol;
    public static double Rmult, tau_d, velDeadband;
    public static double J, K_t; //J = MOI (calculate it from CAD), K_t = stall_torque / stall_current (motor constant)
    public static double frictionTorque;

    public static final double dt = 0.015;

    private final FirstOrderLowPass lowPass = new FirstOrderLowPass(0.65);
    private final Differentiator differentiator;
    private final FlywheelLQR lqr;
    private double velError;

    public FlywheelLQRController() {
        lqr = new FlywheelLQR(velTol, integralTol, dTol, Rmult, tau_d, dt, kU, kV, kS, kB, velDeadband);
        differentiator = new Differentiator(() -> 0.0, () -> 0.0);
    }

    public void reset() {
        lqr.reset();
        lowPass.reset();
        velError = 0;
    }

    public double getError() {
        return velError;
    }

    private double computeFeedforward() {
        //if any ff seems helpful
        return 0.0;
    }

    private double computeDisturbance(double measuredVelocity, double measuredCurrent) {
        return 2 * K_t * measuredCurrent - J * differentiator.calculate(measuredVelocity) - frictionTorque * measuredVelocity; //2 * K_t to model having 2 motors
    }

    public double update(double measuredVelocity, double measuredCurrent, double targetVelocity) {
        differentiator.update();
        velError = targetVelocity - measuredVelocity;
        double targetAccel = lqr.update(velError, computeDisturbance(measuredVelocity, measuredCurrent));
        targetAccel += computeFeedforward();
        return lqr.computeMotorCommand(targetAccel, measuredVelocity);
    }
}
