package org.firstinspires.ftc.teamcode.robot.core.control.filters;

import org.firstinspires.ftc.teamcode.robot.MissionControl;

public class LowPassFilter {
    private Parameters params;

    private boolean firstPass;
    private double lastValue;

    public LowPassFilter(Parameters parameters) {
        params = parameters;
    }

    /* FUNCTIONAL METHODS */

    public void reset() { firstPass = true; }

    public double apply(double measurement) {
        // on first pass, no previous exists
        if (firstPass) {
            firstPass = false;
            lastValue = measurement;
            return lastValue;
        }
        // compute the filtered value
        lastValue = params.alpha * measurement + (1 - params.alpha) * lastValue;
        return lastValue;
    }


    /* NESTED CLASSES */

    public static class Parameters {
        double alpha;

        public Parameters(double alpha) { this.alpha = alpha; }
    }
}
