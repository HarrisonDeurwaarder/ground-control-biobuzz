package org.firstinspires.ftc.teamcode.robot.hardware;

import org.firstinspires.ftc.teamcode.robot.hardware.modules.FlowerMechanism;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Flywheel;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Gate;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Hood;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.IntakeStages;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.OctocanumDropPods;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Turret;
import org.firstinspires.ftc.teamcode.robot.hardware.subsystems.Intake;

public class Mechanisms {
    private IntakeStages frontIntake;
    private IntakeStages backIntake;
    private FlowerMechanism flowerMech;

    private OctocanumDropPods octoPods;

    private Gate gate;
    private Turret turret;
    private Hood hood;
    private Flywheel flywheel;

    /* CONSTRUCTORS */

    public Mechanisms() {

    }
}
