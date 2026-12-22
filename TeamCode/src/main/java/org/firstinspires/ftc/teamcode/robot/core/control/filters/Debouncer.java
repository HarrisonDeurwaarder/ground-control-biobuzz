package org.firstinspires.ftc.teamcode.robot.core.control.filters;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.math.Helpers;

public class Debouncer {
    private Parameters params;
    private MissionControl misCtrl = MissionControl.instance();

    private double bucket;
    private boolean output = false;

    /* CONSTRUCTORS */

    public Debouncer(Parameters parameters) { params = parameters; }

    /* FUNCTIONAL METHODS */

    public boolean calculate(boolean binary) {
        // apply in the correct direction
        // risen
        if (binary == params.posVal) { bucket += misCtrl.dtMillis() / params.rise; }
        // fallen
        else { bucket -= misCtrl.dtMillis() / params.fall; }

        // update output
        if (bucket >= 1.0) { output = true; }
        else if (bucket <= 0.0) { output = false; }

        // clamp bounds
        bucket = Helpers.clamp(bucket, 0.0, 1.0);

        return output;
    }


    /* NESTED CLASSES */

    public static class Parameters {
        double rise, fall;
        boolean posVal;

        public Parameters(long riseMs, long fallMs, boolean positiveValue) {
            rise = riseMs; fall = fallMs; posVal = positiveValue;
        }

        public Parameters(long riseMs, long fallMs) {
            this(riseMs, fallMs, true);
        }
    }
}
