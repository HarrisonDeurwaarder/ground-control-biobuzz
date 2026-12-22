package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.Hysteresis;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.Motor;
import org.firstinspires.ftc.teamcode.robot.utils.Timer;

public class IntakeStages {
    private Parameters params;
    private Motor motor;
    private JamConfig jamCfg;
    private Timer responseTimer;

    private MissionControl misCtrl = MissionControl.instance();

    public enum State { IDLE, INTAKE, OUTTAKE }
    private State state;
    private Timer stateStaleness = new Timer();

    private boolean jammed = false;

    /* CONSTRUCTORS */

    public IntakeStages(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        motor = new Motor(params.motorParams, false);
        state(State.IDLE);

        if (autoBind) misCtrl.bind(this::update);
    }

    public IntakeStages(Parameters parameters) { this(parameters, true); }

    /* GETTERS & SETTERS */

    public State state() { return state; }
    public void state(State state) { this.state = state; stateStaleness.reset(); }

    public boolean jammed() { return jammed; }

    public Motor motor() { return motor; }
    public long stateStaleness() { return stateStaleness.millis(); }

    /* FUNCTIONAL METHODS */

    public void update() {
        /* catch jams */
        // only run jam detection on intake
        if (jamCfg != null && state == State.INTAKE) {
            // set jammed
            if (responseTimer.millis() >= jamCfg.duration) {
                // three checks: 1) flagged current spike, 2) rpm is below expected, 3) intaking for X millis
                jammed = motor.current() >= jamCfg.currentFlag
                        && Math.abs(motor.velocity()) <= jamCfg.maxRpm
                        && stateStaleness.millis() >= jamCfg.staleness;
                // begin reaction timer
                if (jammed) responseTimer.reset();
            }
            // react to jammed
            if (jammed) {
                motor.torque(jamCfg.torque);
                // skip other commands
                return;
            }
        }

        /* send proper torque command */
        if (state == State.INTAKE) {
            motor.torque(params.intakeTorque);
        }
        else if (state == State.OUTTAKE) {
            motor.torque(params.outtakeTorque);
        }
        else if (state == State.IDLE) {
            motor.idle();
        }

        motor.update();
    }

    public void jamGuard(JamConfig config) {
        jamCfg = config; responseTimer = new Timer(); responseTimer.reset();
    }

    /* NESTED CLASSES */

    public static class Parameters {
        public Motor.Parameters motorParams;
        public double intakeTorque, outtakeTorque;

        public Parameters(Motor.Parameters motorParameters, double intakeTorque, double outtakeTorque) {
            motorParams = motorParameters; this.intakeTorque = intakeTorque; this.outtakeTorque = outtakeTorque;
        }
    }

    public static class JamConfig {
        public long duration, staleness;
        public double currentFlag, torque, maxRpm;

        public JamConfig(double currentFlag, double maxRpm, long requiredStaleness, long responseDuration, double responseTorque) {
            this.currentFlag = currentFlag; this.maxRpm = maxRpm;
            staleness = requiredStaleness; duration = responseDuration; torque = responseTorque;
        }
    }
}
