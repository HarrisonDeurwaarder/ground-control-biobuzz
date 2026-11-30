package org.firstinspires.ftc.teamcode.robot.core.control.controllers;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.math.linalg.Vector;

public class MITController {
    private Parameters params;
    private double vt, pt;

    /* CONSTRUCTORS */

    public MITController(Parameters parameters) { params = parameters; }
    // MITC is a dependent class and as such relies on another class to call its compute()

    /* GETTERS & SETTERS */

    public void velocity(double v) { vt = v; }
    public double velocity() { return vt; }

    public void position(double p) { pt = p; }
    public double position() { return pt; }

    /* FUNCTIONAL METHODS */

    public double torque(double p, double v) {
        return params.kP * (p - pt) + params.kD * (v - vt) + params.ff;
    }

    /* NESTED CLASSES */

    public static class Parameters  {
        public double kP, kD, ff;

        public Parameters(double kP, double kD, double ff) {
            this.kP = kP; this.kD = kD; this.ff = ff;
        }
    }
}
