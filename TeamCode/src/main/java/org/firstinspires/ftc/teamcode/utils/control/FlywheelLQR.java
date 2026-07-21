package org.firstinspires.ftc.teamcode.utils.control;
import com.pedropathing.math.Matrix;

/**
 * 3-state LQR for flywheel velocity control.
 *
 * State: x = [e; xi; d]
 *   e  = velocity error       = v_target - v
 *   xi = integral of e        (accumulated internally each update())
 *   d  = disturbance torque/J = estimated external load acceleration (e.g. shot impulse)
 *
 * Disturbance is modeled as a decaying (not constant) mode:
 *   d_{k+1} = alpha * d_k,   alpha = exp(-dt / tau_d)
 * This keeps the (e, xi, d) system STABILIZABLE (d is uncontrolled but stable,
 * rather than uncontrolled and marginally-stable), so the DARE has a well-posed
 * stabilizing solution and K_d comes out as a genuinely tuned coefficient instead
 * of degenerating into "always fully cancel d".
 *
 * Dynamics used for discretization (u = commanded acceleration a_cmd):
 *   e_{k+1}  = e_k  - dt*u + dt*d_k
 *   xi_{k+1} = xi_k + dt*e_k
 *   d_{k+1}  = alpha*d_k
 *
 * This class outputs a desired acceleration a_cmd = -K*x. Use computeMotorCommand()
 * separately to invert your empirical voltage-torque model (kU, kV, kS, kB) and turn
 * a_cmd into an actual motor duty cycle, handling the motoring vs. opposing-motion
 * regimes.
 */
public class FlywheelLQR {
    private Matrix A_d, B_d, Q, Rmat, K;
    private final double kU, kV, kS, kB;
    private final double velDeadband;

    private final double dt;
    private double integral = 0.0;
    private double integralClamp = Double.POSITIVE_INFINITY;

    private double uMax = 1.0;
    private double uMin = -0.2;
    private double kb = 1.0;
    private double lastSatError = 0.0;

    /**
     * @param velTol      velocity error tolerance (state weight via Bryson's rule)
     * @param integralTol integral-of-error tolerance (state weight via Bryson's rule)
     * @param dTol        disturbance-state tolerance (state weight via Bryson's rule)
     * @param Rmult       control tolerance (max effective accel authority) via Bryson's rule
     * @param tau_d       expected disturbance decay time constant (s) -- e.g. how long a
     *                    shot's load disturbance is expected to persist
     * @param dt          loop time (s)
     * @param kU, kV, kS, kB  plant inversion constants from your voltage-torque model
     * @param velDeadband speed below which sgn(v) is forced to 0 to prevent chatter
     */
    public FlywheelLQR(double velTol, double integralTol, double dTol, double Rmult,
                       double tau_d, double dt,
                       double kU, double kV, double kS, double kB,
                       double velDeadband) {
        this.dt = dt;
        this.kU = kU;
        this.kV = kV;
        this.kS = kS;
        this.kB = kB;
        this.velDeadband = velDeadband;

        // State weighting Q by Bryson's rule
        Q = new Matrix(3, 3);
        Q.set(0, 0, 1.0 / (velTol * velTol));
        Q.set(1, 1, 1.0 / (integralTol * integralTol));
        Q.set(2, 2, 1.0 / (dTol * dTol));

        // Control weight R (1x1) by Bryson's rule
        double Rval = 1.0 / (Rmult * Rmult);
        Rmat = new Matrix(1, 1);
        Rmat.set(0, 0, Rval);

        double alpha = Math.exp(-dt / tau_d);

        // Discrete A, B (see class doc for derivation)
        A_d = new Matrix(3, 3);
        A_d.set(0, 0, 1);  A_d.set(0, 1, 0);  A_d.set(0, 2, dt);
        A_d.set(1, 0, dt); A_d.set(1, 1, 1);  A_d.set(1, 2, 0);
        A_d.set(2, 0, 0);  A_d.set(2, 1, 0);  A_d.set(2, 2, alpha);

        B_d = new Matrix(3, 1);
        B_d.set(0, 0, -dt);
        B_d.set(1, 0, 0);
        B_d.set(2, 0, 0);

        // Solve DARE by iteration
        Matrix P = new Matrix(Q);
        Matrix At = A_d.transposed();
        for (int i = 0; i < 200; i++) {
            Matrix AtP = Matrix.multiply(At, P);
            Matrix AtPA = Matrix.multiply(AtP, A_d);
            Matrix P_B = Matrix.multiply(P, B_d);
            Matrix BTP = Matrix.multiply(B_d.transposed(), P);
            double BTPB = Matrix.multiply(BTP, B_d).get(0, 0);
            double S = Rval + BTPB;
            double invS = 1.0 / S;

            Matrix AtPB = Matrix.multiply(At, P_B);     // 3x1
            Matrix BTPA = Matrix.multiply(BTP, A_d);    // 1x3
            Matrix term = Matrix.multiply(AtPB, BTPA);  // 3x3
            term.multiply(invS);

            Matrix Pnext = new Matrix(AtPA);
            Pnext.minus(term);
            Pnext.plus(Q);

            double diff = 0;
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    diff += Math.abs(Pnext.get(r, c) - P.get(r, c));
            P = Pnext;
            if (diff < 1e-9) break;
        }

        // Final gain K = (R + B^T P B)^-1 B^T P A_d   (1x3)
        Matrix BTP = Matrix.multiply(B_d.transposed(), P);
        Matrix BTPA = Matrix.multiply(BTP, A_d);
        double denom = Rval + Matrix.multiply(BTP, B_d).get(0, 0);
        double invDen = 1.0 / denom;
        K = new Matrix(BTPA);
        K.multiply(invDen);
    }

    /** Optional: bound the internal integral accumulator for anti-windup. */
    public void setIntegralClamp(double clamp) {
        this.integralClamp = Math.abs(clamp);
    }

    /** Reset the internal integral state (e.g. on mode change / re-enable). */
    public void resetIntegral() {
        integral = 0.0;
        lastSatError = 0.0;
    }

    /**
     * Set actuator output limits, e.g. setOutputLimits(-0.2, 1.0) if reverse power is
     * capped tighter than forward. Feeds directly into both the output clamp and the
     * anti-windup back-calculation.
     */
    public void setOutputLimits(double min, double max) {
        this.uMin = min;
        this.uMax = max;
    }

    /**
     * Back-calculation anti-windup gain: how strongly a saturated actuator pulls back
     * the integral term next cycle. 1.0 (default) fully accounts for the shortfall;
     * 0 disables anti-windup (not recommended with asymmetric limits).
     */
    public void setAntiWindupGain(double kb) {
        this.kb = kb;
    }

    /**
     * Compute desired acceleration command from current velocity error and the
     * externally-estimated disturbance (e.g. dHat = Kt*i - J*omegaDot - frictionTorque(v), in accel units).
     *
     * @param velError = v_target - v
     * @param dHat     current disturbance estimate (accel units, consistent with a_cmd)
     * @return a_cmd, the desired acceleration (NOT yet inverted into a motor duty cycle)
     */
    public double update(double velError, double dHat) {
        // Back-calculation anti-windup: if the actuator was saturated last cycle
        // (lastSatError != 0, e.g. hit the -0.2 reverse limit), pull the integral
        // back proportionally instead of letting it keep winding up on unreachable error.
        integral += dt * (velError + kb * lastSatError);
        if (integral > integralClamp) integral = integralClamp;
        if (integral < -integralClamp) integral = -integralClamp;

        Matrix x = new Matrix(3, 1);
        x.set(0, 0, velError);
        x.set(1, 0, integral);
        x.set(2, 0, dHat);

        Matrix raw = Matrix.multiply(K, x); // 1x1
        return -raw.get(0, 0);
    }

    /**
     * Invert the empirical voltage-torque model to turn a desired acceleration into
     * a motor duty cycle, handling both regimes:
     *   Motoring (u*v > 0):        u = (a + kS*sgn(v)) / (kU - kV*v)
     *   Opposing motion (u*v < 0): u = (kS*sgn(v) + kB*v + a) / kU
     *
     * Since the correct regime depends on sign(u) which isn't known yet, this computes
     * the motoring-regime candidate first and checks self-consistency; falls back to the
     * opposing-regime formula otherwise.
     *
     * @param a desired acceleration (from update(), plus any feedforward you add)
     * @param v current measured velocity
     */
    public double computeMotorCommand(double a, double v) {
        double sgnV = (Math.abs(v) < velDeadband) ? 0.0 : Math.signum(v);

        // Guard against singularity as v approaches free-spin speed (kU - kV*v -> 0)
        double motoringDenom = kU - kV * v;
        double minDenom = 1e-3 * Math.max(kU, 1e-6);
        if (Math.abs(motoringDenom) < minDenom) {
            motoringDenom = Math.copySign(minDenom, motoringDenom == 0 ? 1 : motoringDenom);
        }

        double uMotoring = (a + kS * sgnV) / motoringDenom;

        double uFinal;
        boolean motoringRegime;
        // Self-consistency check: motoring regime assumes sign(u)*sign(v) >= 0
        if (sgnV == 0 || uMotoring * sgnV >= 0) {
            uFinal = uMotoring;
            motoringRegime = true;
        } else {
            // Opposing-motion regime
            uFinal = (kS * sgnV + kB * v + a) / kU;
            motoringRegime = false;
        }

        double uClamped = clamp(uFinal);

        // Back out the acceleration actually achievable at the clamped duty cycle,
        // using the same (regime-consistent) forward model, and record the shortfall
        // so update() can unwind the integral next cycle instead of winding up on it.
        double aApplied = motoringRegime
                ? uClamped * motoringDenom - kS * sgnV
                : uClamped * kU - kS * sgnV - kB * v;
        lastSatError = aApplied - a;

        return uClamped;
    }

    private double clamp(double u) {
        if (u > uMax) return uMax;
        if (u < uMin) return uMin;
        return u;
    }

    public void reset() {
        integral = 0;
        lastSatError = 0;
    }
}