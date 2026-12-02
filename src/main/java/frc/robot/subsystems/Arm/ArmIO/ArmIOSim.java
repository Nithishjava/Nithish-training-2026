package frc.robot.subsystems.Arm.ArmIO;

import org.littletonrobotics.junction.LoggedRobot;

import com.revrobotics.spark.SparkSim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.subsystems.Arm.ArmConstants;

public class ArmIOSim extends ArmIOSpark {
    
    private final SparkSim motorSim;
    private final SingleJointedArmSim pivotSim;


    private final DCMotor motorModel = DCMotor.getNEO(1);
    private final double length = Units.inchesToMeters(14.75);
    private final double moi = 0.62; // kg * m^2


    public ArmIOSim() {
        super();

        this.motorSim = new SparkSim(getMotor(), motorModel);
        this.pivotSim = new SingleJointedArmSim(motorModel, length, length, length, length, moi, false, length);

        motorSim.setPosition(ArmConstants.ARM_INIT_POS);
        motorSim.getVelocity();

    }

    @Override
    public void updateInputs(ArmIOInputs inputs){

        double appliedVolts = motorSim.getAppliedOutput() * RobotController.getBatteryVoltage();


        pivotSim.setInputVoltage(appliedVolts);
        pivotSim.update(LoggedRobot.defaultPeriodSecs);
        // Update motor Simulations
        motorSim.iterate(motorSim.getPosition(),
                        RobotController.getBatteryVoltage(),
                        LoggedRobot.defaultPeriodSecs);
        
        motorSim.setPosition(pivotSim.getAngleRads());
        motorSim.setVelocity(pivotSim.getVelocityRadPerSec());

        inputs.data = new ArmIOData( true,
        motorSim.getPosition(),
        motorSim.getVelocity(),
        appliedVolts,
        motorSim.getMotorCurrent(),
        0.0);
    }
}

