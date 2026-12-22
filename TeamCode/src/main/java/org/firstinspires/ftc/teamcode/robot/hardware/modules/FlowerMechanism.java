package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;

public class FlowerMechanism {
    private Parameters params;
    private AxonSV servo;

    public enum State { DEPLOYED, STOWED }
    private State state;

    private MissionControl misCtrl = MissionControl.instance();

    /* CONSTRUCTORS */

    public FlowerMechanism(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        servo = new AxonSV(params.servoParams, false);
        state(State.STOWED);

        // conditionally bind instance to a MissionControl Task
        if (autoBind) misCtrl.bind(this::update);
    }

    public FlowerMechanism(Parameters parameters) { this(parameters, true); }

    /* GETTERS */

    public State state() { return state; }

    public AxonSV servo() { return servo; }

    /* FUNCTIONAL METHODS */

    public void state(State state) {
        if (this.state == state) return; // exit on no change

        this.state = state;
        if (state == State.DEPLOYED) {
            servo.position(params.deployedDeg);
        } else if (state == State.STOWED) {
            servo.position(params.stowedDeg);
        }
    }

    public void update() { servo.update(); }

    public void stow() { state(State.STOWED); }

    public void deploy() { state(State.DEPLOYED); }

    public void toggle() {
        state((state == State.DEPLOYED) ? State.STOWED : State.DEPLOYED);
    }

    /* NESTED CLASSES */

    public static class Parameters {
        public AxonSV.Parameters servoParams;
        public double stowedDeg, deployedDeg;

        public Parameters(AxonSV.Parameters servoParameters, double stowedDegrees, double deployedDegrees) {
            servoParams = servoParameters; stowedDeg = stowedDegrees; deployedDeg = deployedDegrees;
        }
    }
}
