package org.firstinspires.ftc.teamcode.robot.core;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;

public class FieldManager {
    private MissionControl misCtrl = MissionControl.instance();

    public enum Alliance { RED, BLUE }
    private Alliance alliance;

    public FieldManager(Alliance alliance) {
        this.alliance = alliance;
    }

    /* GETTERS */

    public Alliance alliance() { return alliance; }

    public Pose goal() {
        Pose pose = misCtrl.follower().pose();
        // select goal based on ALLIANCE and DISTANCE
        if (alliance == Alliance.RED) {
            return (pose.distance(Constants.Field.RED_GOAL_A) <= pose.distance(Constants.Field.RED_GOAL_B)) ? Constants.Field.RED_GOAL_A : Constants.Field.RED_GOAL_B;
        } else {
            return (pose.distance(Constants.Field.BLUE_GOAL_A) <= pose.distance(Constants.Field.BLUE_GOAL_B)) ? Constants.Field.BLUE_GOAL_A : Constants.Field.BLUE_GOAL_B;
        }
    }
}
