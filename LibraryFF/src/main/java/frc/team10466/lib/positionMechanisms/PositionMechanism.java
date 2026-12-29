package frc.team10466.lib.positionMechanisms;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import frc.team10466.lib.positionMechanisms.PositionMechanismIO.PositionMechanismIOInputs;

public class PositionMechanism extends SubsystemBase{

    private double p;
    private double i;
    private double d;

    private double positionMax;
    private double positionMin;

    private double tolerance;

    private double offset;

    private double goalMeters;

    private double velocityMax;
    private double accelerationMax;

    private final PositionMechanismIO io;
    private final PositionMechanismIOInputs inputs = new PositionMechanismIOInputs();

    private final ProfiledPIDController pid;
    
    public PositionMechanism(double p, double i, double d, PositionMechanismIO io, double positionMax, double positionMin, double tolerance, double velocityMax, double accelerationMax, double offset){
        this.p = p;
        this.i = i;
        this.d = d;
        
        this.io = io;
        
        this.positionMax = positionMax;
        this.positionMin = positionMin;
        
        this.tolerance = tolerance;

        this.offset = offset;

        this.goalMeters = offset;
        
        this.velocityMax = velocityMax;
        this.accelerationMax = accelerationMax;

        this.pid = new ProfiledPIDController(p, i, d, 
        new TrapezoidProfile.Constraints(velocityMax, accelerationMax));
        this.pid.setTolerance(tolerance);
    }

    public void periodic(){
            
        io.updateInputs(inputs);

        if (RobotState.isDisabled()) {
        goalMeters = inputs.position;  
        pid.reset(inputs.position);
        }
        
        double safeTarget = Math.max(goalMeters, positionMin);
        double pidOutput = pid.calculate(inputs.position, safeTarget);
        double ffOutput = calculateFeedforward(pid.getSetpoint().velocity);

        if (Math.abs(inputs.position - offset) <= tolerance 
        && Math.abs(safeTarget - offset) <= tolerance){
            io.setVoltage(0);
        }else {
            io.setVoltage(pidOutput + ffOutput);
        } 

        
        
    }

    protected double calculateFeedforward(double velocidadeAlvo) { return 0.0; }

    public void setGoal(double newMeters){
        goalMeters = Math.clamp(newMeters, positionMin, positionMax);
    }

    public double getPositionMeters(){
        return
        inputs.position;
    }

    public boolean atGoal() {
    return pid.atGoal() && Math.abs(inputs.position - goalMeters) <= tolerance;
    }

    public Command goToPositionCommand(double positionMeters){
        return
        runOnce(() -> setGoal(positionMeters)).andThen(Commands.waitUntil(this::atGoal)); 
    }


}
