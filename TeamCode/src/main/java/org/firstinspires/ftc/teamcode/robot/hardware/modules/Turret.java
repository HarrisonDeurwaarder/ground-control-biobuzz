package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.models.LinearInterpolation;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.Motor;

public class Turret {
    private Parameters params;
    private AxonSV servo1, servo2;

    private MissionControl misCtrl = MissionControl.instance();

    public enum State { IDLE, HOME, TRACK, STOP }
    private State state;
    private double xt;

    /* CONSTRUCTORS */

    public Turret(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        servo1 = new AxonSV(params.servo1Params, false);
        servo2 = new AxonSV(params.servo2Params, false);

        // conditionally bind instance to a MissionControl Task
        if (autoBind) misCtrl.bind(this::update);
    }

    public Turret(Parameters parameters) { this(parameters, true); }

    /* GETTERS & SETTERS */

    public State state() { return state; }
    public void state(State state) { this.state = state; }

    public double position() { return (servo1.position() + servo2.position()) / 2.0; }

    public AxonSV servo1() { return servo1; }
    public AxonSV servo2() { return servo2; }
    public double target() { return xt; }

    public boolean ready() { return Math.abs(xt - position()) <= params.readyTol; }

    /* FUNCTIONAL METHODS */

    public void update() {
        /* execute tracking */
        if (state == State.HOME || state == State.STOP) { // HOME and STOP perform identically
            // push to both servos
            xt = params.homingAngle;
            servo1.position(xt); servo2.position(xt);
        }
        else if (state == State.TRACK) {
            // pull poses and compute angle
            Pose robot = misCtrl.follower().pose();
            Pose goal = misCtrl.goal();
            xt = Math.atan2(robot.y() - goal.y(), robot.x() - goal.x());
            // clip
            xt = Math.max(params.min, Math.min(xt, params.max));
            // account for the robot's heading
            // Turret expects both servo configs to place turret in line with the pinpoint's "forward"
            // pass as command in POSITION mode
            servo1.position(xt); servo2.position(xt);
        }
        else { // IDLE
            xt = position();
            servo1.idle(); servo2.idle();
        }

        servo1.update();
        servo2.update();
    }

    /* NESTED CLASSES */

    public static class Parameters {
        public AxonSV.Parameters servo1Params, servo2Params;
        public double homingAngle, readyTol, min, max;

        /* CONSTRUCTORS */

        public Parameters(AxonSV.Parameters servo1Parameters, AxonSV.Parameters servo2Parameters, double homingAngle, double readyTolerance, double min, double max) {
            servo1Params = servo1Parameters; servo2Params = servo2Parameters;
            this.homingAngle = homingAngle; readyTol = readyTolerance;
            this.min = min; this.max = max;
        }

        public Parameters(AxonSV.Parameters servo1Parameters, AxonSV.Parameters servo2Parameters, double homingAngle, double readyTolerance) {
            this(servo1Parameters, servo2Parameters, homingAngle, readyTolerance, 0.0, 360.0);
        }

        public Parameters(AxonSV.Parameters servo1Parameters, AxonSV.Parameters servo2Parameters) {
            this(servo1Parameters, servo2Parameters, 180.0, 0.03, 0.0, 360.0);
        }
    }
}
