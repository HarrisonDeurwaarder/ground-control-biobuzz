package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.models.LinearInterpolation;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;

public class Hood {
    private Parameters params;
    private AxonSV servo;

    private MissionControl misCtrl = MissionControl.instance();

    public enum State { IDLE, HOME, TRACK, STOP }
    private State state;
    private double xt;

    /* CONSTRUCTORS */

    public Hood(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        servo = new AxonSV(params.servoParams);

        // conditionally bind instance to a MissionControl Task
        if (autoBind) misCtrl.bind(this::update);
    }

    public Hood(Parameters parameters) { this(parameters, true); }

    /* GETTERS & SETTERS */

    public State state() { return state; }
    public void state(State state) { this.state = state; }

    public double position() { return servo.position(); }
    public double target() { return xt; }

    public AxonSV servo() { return servo; }

    public boolean ready() { return Math.abs(xt - position()) <= params.readyTol; }

    /* FUNCTIONAL METHODS */

    public void update() {
        /* execute tracking */
        if (state == State.HOME || state == State.STOP) { // HOME and STOP perform identically
            // push to both servos
            xt = params.homingAngle;
            servo.position(xt);
        }
        else if (state == State.TRACK) {
            // pull poses and compute distance
            Pose robot = misCtrl.follower().pose();
            Pose goal = misCtrl.goal();
            double d = robot.distance(goal);
            // feed to interpolation (distance -> angle)
            xt = params.interp.infer(d);
            servo.position(xt);
        }
        else { xt = position(); servo.idle(); }

        servo.update();
    }



    /* NESTED CLASSES */

    public static class Parameters {
        public AxonSV.Parameters servoParams;
        public LinearInterpolation interp;
        public double homingAngle, readyTol;

        /* CONSTRUCTORS */

        public Parameters(AxonSV.Parameters servoParameters, LinearInterpolation angleInterpolation, double homingAngle, double readyTolerance) {
            servoParams = servoParameters;
            interp = angleInterpolation;
            this.homingAngle = homingAngle; readyTol = readyTolerance;
        }

        public Parameters(AxonSV.Parameters servo1Parameters, LinearInterpolation angleInterpolation) {
            this(servo1Parameters, angleInterpolation, 180.0, 0.03);
        }
    }
}
