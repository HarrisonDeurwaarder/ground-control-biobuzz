package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;

public class FlowerMechanism {
    private Parameters params;
    private AxonSV servo;

    public enum State { DEPLOYED, STOWED }
    private State state;

    /* CONSTRUCTORS */

    public FlowerMechanism(Parameters parameters) {
        params = parameters;
        // instantiate devices
        servo = new AxonSV(params.servoParams);
        servo.controller(params.servoController);
    }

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

    public void stow() { state(State.STOWED); }

    public void deploy() { state(State.DEPLOYED); }

    public void toggle() {
        state((state == State.DEPLOYED) ? State.STOWED : State.DEPLOYED);
    }

    /* NESTED CLASSES */

    public static class Parameters {
        public AxonSV.Parameters servoParams;
        public AxonSV.PositionConfig servoController;
        public double stowedDeg, deployedDeg;

        public Parameters(AxonSV.Parameters servoParameters, AxonSV.PositionConfig servoController, double stowedDegrees, double deployedDegrees) {
            servoParams = servoParameters; this.servoController = servoController; stowedDeg = stowedDegrees; deployedDeg = deployedDegrees;
        }
    }
}
