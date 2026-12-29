package frc.team10466.lib.positionMechanisms;


import org.wpilib.driverstation.RobotState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;

public class ArmPositionMechanismIOSim implements PositionMechanismIO{

    private final SingleJointedArmSim sim;
    
    private double appliedVolts;

    public ArmPositionMechanismIOSim(int numMotors, double reduction, double moi, double armLengthMeters, double minAngleDegs, double maxAngleDegs, boolean simulateGravity, double startingAngleDegs){
    this.sim = new SingleJointedArmSim(
        DCMotor.getNEO(numMotors), 
        reduction, 
        moi, 
        armLengthMeters, 
        Math.toRadians(minAngleDegs),
        Math.toRadians(maxAngleDegs),
        simulateGravity, 
        Math.toRadians(startingAngleDegs));
    }
    
    @Override
    public void updateInputs(PositionMechanismIOInputs inputs) {
        sim.update(0.02);

        inputs.position = Math.toDegrees(sim.getAngleRads());
        inputs.velocityMetersPerSec = Math.toDegrees(sim.getVelocityRadPerSec()); 
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = sim.getCurrentDraw();    
    }

    @Override
    public void setVoltage(double volts) {
        appliedVolts = RobotState.isDisabled() ? 0.0 : Math.clamp(volts, -12.0, 12.0);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void stop() {
        setVoltage(0.0);
    }

}
