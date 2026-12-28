package frc.team10466.lib.openLoopMechanisms;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;

import frc.team10466.lib.openLoopMechanisms.OpenLoopMechanismIO.OpenLoopMechanismIOInputs;

public class OpenLoopMechanism extends SubsystemBase{

    private final OpenLoopMechanismIO io;
    private final OpenLoopMechanismIOInputs inputs = new OpenLoopMechanismIOInputs();

    public OpenLoopMechanism(OpenLoopMechanismIO io){
        this.io = io;
    }
    
    public void periodic(){
            
        io.updateInputs(inputs);

        if (RobotState.isDisabled()) { 
        io.stop();
        return;
        }
    }

    public void setVoltage(double volts){
        io.setVoltage(volts);
    }

    public void stop(){
        io.stop();
    }

    public Command runVoltageCommand(double volts){
    return runEnd(() -> setVoltage(volts), this::stop);
    }
}
