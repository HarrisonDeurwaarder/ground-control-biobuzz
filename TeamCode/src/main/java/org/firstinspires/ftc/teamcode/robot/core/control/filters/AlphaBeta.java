package org.firstinspires.ftc.teamcode.robot.core.control.filters;

public class AlphaBeta {
    Parameters params;



    /* NESTED CLASSES */

    public static class Parameters {
        public double alpha, beta;

        public Parameters(double alpha, double beta) {
            this.alpha = alpha; this.beta = beta;
        }
    }
}
