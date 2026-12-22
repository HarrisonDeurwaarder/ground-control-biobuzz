package org.firstinspires.ftc.teamcode.robot.hardware;

import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.BeamBreak;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.FlowerMechanism;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Flywheel;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Gate;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Hood;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.IntakeStages;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.OctocanumDropPods;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Turret;

public class Mechanisms {
    private IntakeStages frontIntake, backIntake;
    private FlowerMechanism flowerMech;
    private BeamBreak frontBb, backBb;

    private OctocanumDropPods octoPods;

    private Gate gate;
    private Turret turret;
    private Hood hood;
    private Flywheel flywheel;

    private MissionControl misCtrl = MissionControl.instance();

    private boolean tracking = true;

    /* CONSTRUCTORS */

    public Mechanisms(boolean autoBind) {
        /* instantiate devices */
        frontIntake = new IntakeStages(Constants.Subsystems.FRONT_INTAKE_PARAMETERS);
        backIntake  = new IntakeStages(Constants.Subsystems.BACK_INTAKE_PARAMETERS);
        flowerMech  = new FlowerMechanism(Constants.Subsystems.FLOWER_PARAMETERS);
        frontBb     = new BeamBreak(Constants.Subsystems.FRONT_BEAM_BREAK_PARAMETERS);
        backBb      = new BeamBreak(Constants.Subsystems.BACK_BEAM_BREAK_PARAMETERS);

        octoPods = new OctocanumDropPods(Constants.Subsystems.OCTO_POD_PARAMETERS);

        gate     = new Gate(Constants.Subsystems.GATE_PARAMETERS);
        turret   = new Turret(Constants.Subsystems.TURRET_PARAMETERS);
        hood     = new Hood(Constants.Subsystems.HOOD_PARAMETERS);
        flywheel = new Flywheel(Constants.Subsystems.FLYWHEEL_PARAMETERS);

        /* configure devices */
        frontIntake.jamGuard(Constants.Subsystems.JAM_CONFIG);
        backIntake.jamGuard(Constants.Subsystems.JAM_CONFIG);
        flywheel.shotDetector(Constants.Subsystems.SHOT_DETECTION_CONFIG);

        if (autoBind) misCtrl.bind(this::update);
    }

    /* GETTERS & SETTERS */



    /* FUNCTIONAL METHODS---PROXY FOR MECHANISM ACTIVATIONS */


}
