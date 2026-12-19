package org.firstinspires.ftc.teamcode.robot.hardware;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.hardware.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.hardware.subsystems.Shooter;

@Configurable
public class HardwareController {
    private Follower follower;
    private Team team;
    private Intake intake;
    private Shooter shooter;

    // goal poses
    private Pose posRedGoal =  new Pose(0.0, 0.0);
    private Pose negRedGoal =  new Pose(0.0, 0.0);
    private Pose posBlueGoal = new Pose(0.0, 0.0);
    private Pose negBlueGoal = new Pose(0.0, 0.0);

    // declare actuators
    private DcMotorEx leftFront, leftBack, rightFront, rightBack;

    // enums
    public enum Team { BLUE, RED }

    // trackers
    private Pose currentGoalPose;

    private MissionControl mc = MissionControl.instance();

    /**
     * Instantiate devices and set all to default configuration
     *
     * @param hardwareMap HardwareMap object
     */
    public HardwareController(Follower follower, Team team) {
        this.follower = follower;
        this.team = team;
        HardwareMap h = mc.hardwareMap();

        /* DRIVETRAIN */
        leftFront =  h.get(DcMotorEx.class, "leftFront");
        leftBack =   h.get(DcMotorEx.class, "leftBack");
        rightFront = h.get(DcMotorEx.class, "rightFront");
        rightBack =  h.get(DcMotorEx.class, "rightBack");

        //intake = new Intake();
        //shooter = new Shooter();

        setDefaults();
    }

    /* GETTERS AND SETTERS */

    public Intake intake() { return intake; }
    public Shooter shooter() { return shooter; }
    public Team team() { return team; }
    public Pose getGoal() {
        if (team == Team.RED && follower.pose().y() >= 0) { return posRedGoal; }
        else if (team == Team.RED && follower.pose().y() < 0) { return negRedGoal; }
        else if (team == Team.BLUE && follower.pose().y() >= 0) { return posBlueGoal; }
        else { return posRedGoal; }
    }

    public void disable() {
        // DISABLE ALL MECHANISMS
        intake.disable(); shooter.disable();
    }

    /* HELPERS */

    /**
     * Set all devices to default configuration (direction, usage of encoder, etc)
     */
    private void setDefaults() {
        // INTAKE
        intake.setDefaults();
        // SHOOTER
        shooter.setDefaults();
    }
}