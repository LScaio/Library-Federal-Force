package frc.team10466.lib.velocityMechanisms;

import org.wpilib.driverstation.RobotState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.math.system.Models;

public class VelocityMechanismIOSim implements VelocityMechanismIO{
    
    private final FlywheelSim sim;
    private double appliedVolts = 0.0;

    public VelocityMechanismIOSim(int numMotors, double reduction, double moi){

        DCMotor motor = DCMotor.getNEO(numMotors);

        this.sim = new FlywheelSim(
            Models.flywheelFromPhysicalConstants(motor, moi, reduction),
            motor
        );  
    }

    @Override
    public void updateInputs(VelocityMechanismIOInputs inputs) {
        sim.update(0.02);

        inputs.velocityRpm = sim.getAngularVelocity() * 60.0 / (2.0 * Math.PI); 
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
