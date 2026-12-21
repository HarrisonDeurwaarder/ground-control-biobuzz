package org.firstinspires.ftc.teamcode.robot.core.control.filters;

public class Hysteresis {
    Parameters params;

    boolean state;

    /* CONSTRUCTORS */

    public Hysteresis(Parameters parameters) { params = parameters; }

    /* FUNCTIONAL METHODS */

    public boolean calculate(double value, double offThreshold, double onThreshold) {
        // don't update state in deadzone
        if      (value <= offThreshold) { state = false; }
        else if (value >= onThreshold)  { state = true; }
        return state;
    }

    public boolean calculate(double value) { return calculate(value, params.defaultOffThresh, params.defaultOnThresh); }

    /* NESTED CLASSES */

    public static class Parameters {
        private double defaultOffThresh, defaultOnThresh;

        public Parameters(double defaultOffThreshold, double defaultOnThreshold) {
            defaultOffThresh = defaultOffThreshold; defaultOnThresh = defaultOnThreshold;
        }
    }
}
