package org.firstinspires.ftc.teamcode.robot.core.control.filters;

import org.firstinspires.ftc.teamcode.robot.MissionControl;

public class AlphaBeta {
    private Parameters params;
    private MissionControl misCtrl = MissionControl.instance();

    private double state, rate;
    private boolean firstPass;

    /* CONSTRUCTORS */

    public AlphaBeta(Parameters parameters) {
        params = parameters; reset();
    }

    /* GETTERS */

    public double state() { return state; }
    public double rate() { return rate; }

    /* FUNCTIONAL METHODS */

    public double update(double measurement) {
        if (firstPass) {
            firstPass = false;
            state = measurement; rate = params.initialRate;
            return state;
        }

        // compute theta
        double theta = Math.exp(params.omega / misCtrl.dt());
        double alpha = 1.0 - theta * theta, beta = (1.0 - theta) * (1.0 - theta);

        // predicted value
        state += rate * misCtrl.dt();
        // predicted rate remains the rate---we assume no change

        // compute residual to update the state/rate
        double residual = measurement - state;
        // update respectively
        state += residual * alpha;
        rate += residual * (beta / misCtrl.dt());

        return state;
    }

    public void reset() { firstPass = true; }

    /* NESTED CLASSES */

    public static class Parameters {
        public double omega, initialRate;

        public Parameters(double omega, double initialRate) {
            this.omega = omega; this.initialRate = initialRate;
        }

        public Parameters(double omega) {
            this(omega, 0.0);
        }
    }
}
