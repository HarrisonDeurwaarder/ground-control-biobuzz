package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;

public class OctocanumDropPods {
    private Parameters params;
    private AxonSV leftServo, rightServo;

    public enum State { MECANUM, TRACTION }
    private State state;

    private MissionControl misCtrl = MissionControl.instance();

    public OctocanumDropPods(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        leftServo = new AxonSV(params.leftServoParams, false);
        rightServo = new AxonSV(params.rightServoParams, false);

        // conditionally bind instance to a MissionControl Task
        if (autoBind) misCtrl.bind(this::update);
    }

    public OctocanumDropPods(Parameters parameters) { this(parameters, true); }

    /* GETTERS */

    public State state() { return state; }

    public double position() { return (leftServo.position() + rightServo.position()) / 2.0; }
    public double asymmetry() { return Math.abs(leftServo.position() - rightServo.position()); }

    public AxonSV leftServo() { return leftServo; }
    public AxonSV rightServo() { return rightServo; }

    public boolean ready() {
        double p = position();
        // in-position
        boolean inPos;
        if (state == State.MECANUM) { inPos = Math.abs(params.mecanumDeg - p) <= params.readyTol; } // mecanum
        else { inPos = Math.abs(params.tractionDeg - p) <= params.readyTol; } // traction
        // symmetric
        boolean symmetric = asymmetry() <= params.asymTol;

        return inPos && symmetric;
    }

    /* FUNCTIONAL METHODS */

    public void state(State state) {
        if (this.state == state) return; // exit on no change
        this.state = state;
        // use PTP to deploy at similar rates
        if (state == State.MECANUM) {
            leftServo.pointToPoint(params.mecanumDeg, params.degPerSec);
            rightServo.pointToPoint(params.mecanumDeg, params.degPerSec);
        }
        else if (state == State.TRACTION) {
            leftServo.pointToPoint(params.tractionDeg, params.degPerSec);
            rightServo.pointToPoint(params.tractionDeg, params.degPerSec);
        }
    }

    public void update() { leftServo.update(); rightServo.update(); }

    /* NESTED CLASSES */

    public static class Parameters {
        public AxonSV.Parameters leftServoParams, rightServoParams;
        public double mecanumDeg, tractionDeg, readyTol, asymTol, degPerSec;

        public Parameters(AxonSV.Parameters leftServoParameters, AxonSV.Parameters rightServoParameters, double mecanumDegrees, double tractionDegrees, double readyTolerance, double asymmetryTolerance, double deploymentVelocity) {
            leftServoParams = leftServoParameters; rightServoParams = rightServoParameters;
            mecanumDeg = mecanumDegrees; tractionDeg = tractionDegrees;
            degPerSec = deploymentVelocity; readyTol = readyTolerance; asymTol = asymmetryTolerance;
        }
    }
}
