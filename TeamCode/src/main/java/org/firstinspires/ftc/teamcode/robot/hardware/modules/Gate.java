package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;

public class Gate {
    private Parameters params;
    private AxonSV servo;

    public enum State { FEED, HOLD }
    private State state;

    /* CONSTRUCTORS */

    public Gate(Parameters parameters) {
        params = parameters;
        // instantiate devices
        servo = new AxonSV(params.servoParams);

    }

    /* GETTERS */

    public State state() { return state; }

    public AxonSV servo() { return servo; }

    /* FUNCTIONAL METHODS */

    public void state(State state) {
        if (this.state == state) return; // exit on no change
        this.state = state;

        if (state == State.FEED) {
            servo.position(params.feedDeg);
        } else if (state == State.HOLD) {
            servo.position(params.holdDeg);
        }
    }

    public void feed() { state(State.FEED); }

    public void hold() { state(State.HOLD); }

    /* NESTED CLASSES */

    public static class Parameters {
        public AxonSV.Parameters servoParams;
        public double feedDeg, holdDeg;

        public Parameters(AxonSV.Parameters servoParameters, double feedDegrees, double holdDegrees) {
            servoParams = servoParameters; feedDeg = feedDegrees; holdDeg = holdDegrees;
        }
    }
}
