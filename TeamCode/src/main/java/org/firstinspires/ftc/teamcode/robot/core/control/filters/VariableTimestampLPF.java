package org.firstinspires.ftc.teamcode.robot.core.control.filters;

import org.firstinspires.ftc.teamcode.robot.MissionControl;

public class VariableTimestampLPF {
    private Parameters params;
    private MissionControl misCtrl = MissionControl.instance();

    private boolean firstPass;
    private double lastValue;

    public VariableTimestampLPF(Parameters parameters) {
        params = parameters;
    }

    /* FUNCTIONAL METHODS */

    public void reset() {
        firstPass = true;
    }

    public double apply(double measurement) {
        // on first pass, no previous exists
        if (firstPass) {
            firstPass = false;
            lastValue = measurement;
            return lastValue;
        }
        // compute the filtered value
        double alpha = 1.0 - Math.exp(misCtrl.dt() / params.tau);
        lastValue = alpha * measurement + (1 - alpha) * lastValue;
        return lastValue;
    }


    /* NESTED CLASSES */

    public static class Parameters {
        double tau;

        public Parameters(double tau) { this.tau = tau; }
    }
}
