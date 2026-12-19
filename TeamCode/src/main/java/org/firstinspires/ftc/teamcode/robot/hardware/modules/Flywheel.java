package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.models.LinearInterpolation;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.Motor;

public class Flywheel {
    private Parameters params;
    private Motor leaderMotor;
    private Motor followerMotor;

    private MissionControl misCtrl = MissionControl.instance();

    public enum Tracking { IDLE, FIXED, TRACK }
    private Tracking trackingState;

    /* CONSTRUCTORS */

    public Flywheel(Parameters parameters) {
        params = parameters;
        // instantiate devices
        leaderMotor   = new Motor(params.leaderParams);
        followerMotor = new Motor(params.followerParams);

    }

    /* GETTERS & SETTERS */

    public Tracking tracking() { return trackingState; }

    public void tracking (Tracking state) { trackingState = state; }

    /* FUNCTIONAL METHODS */

    public void update() {
        /* execute tracking */
        if (trackingState == Tracking.FIXED) {
            // push to both motors
            leaderMotor.velocity(params.fixedVel);
            followerMotor.velocity(params.fixedVel);
        }
        else if (trackingState == Tracking.TRACK) {
            // pull inference from linear interpolation model
            Pose pose = misCtrl.follower().pose();
            // compute distance
        }
    }

    /* NESTED CLASSES */

    public static class Parameters {
        private Motor.Parameters leaderParams, followerParams;
        private LinearInterpolation velInterp;
        private double fixedVel;

        /* CONSTRUCTORS */

        public Parameters(Motor.Parameters leaderParameters, Motor.Parameters followerParameters, LinearInterpolation velocityInterpolation, double fixedRpm) {
            leaderParams = leaderParameters;   followerParams = followerParameters;
            velInterp = velocityInterpolation; fixedVel = fixedRpm;
        }
    }
}
