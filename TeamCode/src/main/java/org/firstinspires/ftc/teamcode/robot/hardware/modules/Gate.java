package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;

public class Gate {
    private Parameters params;
    private AxonSV servo;

    public enum State { FEED, HOLD }
    private State state;

    private MissionControl misCtrl = MissionControl.instance();

    /* CONSTRUCTORS */

    public Gate(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        servo = new AxonSV(params.servoParams, false);

        // conditionally bind instance to a MissionControl Task
        if (autoBind) misCtrl.bind(this::update);
    }

    public Gate(Parameters parameters) { this(parameters, true); }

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

    public void update() { servo.update(); }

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
