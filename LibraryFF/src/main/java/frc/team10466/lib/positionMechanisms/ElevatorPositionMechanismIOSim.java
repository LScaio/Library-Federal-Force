package frc.team10466.lib.positionMechanisms;

import org.wpilib.driverstation.RobotState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

public class ElevatorPositionMechanismIOSim implements PositionMechanismIO{
    
    private final ElevatorSim sim;
    
    private double appliedVolts;

    public ElevatorPositionMechanismIOSim(int numMotors, double reduction, int stages, double massKg, double drumRadiusMeters, double minMeters, double maxMeters, boolean simulateGravity, double offset){
        
    this.sim = new ElevatorSim(
    DCMotor.getNEO(numMotors),
    reduction / stages,
    massKg,
    drumRadiusMeters,
    minMeters,
    maxMeters,
    simulateGravity,
    offset
    );
    }


    @Override
    public void updateInputs(PositionMechanismIOInputs inputs){
        sim.update(0.02);

        inputs.position = sim.getPosition();
        inputs.velocityMetersPerSec = sim.getVelocity();
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = sim.getCurrentDraw();
    }

    @Override
    public void setVoltage(double volts){
        appliedVolts = RobotState.isDisabled() ? 0.0 : Math.clamp(volts, -12.0, 12.0);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void stop(){
        setVoltage(0.0);
    }

}
