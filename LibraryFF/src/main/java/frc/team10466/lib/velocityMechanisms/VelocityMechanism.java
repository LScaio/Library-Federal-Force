package frc.team10466.lib.velocityMechanisms;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;

import frc.team10466.lib.velocityMechanisms.VelocityMechanismIO.VelocityMechanismIOInputs;

public class VelocityMechanism extends SubsystemBase{

    private double p;
    private double i;
    private double d;

    private double kS;
    private double kV;
    private double kA;

    private double goalVelocity;

    private double tolerance;

    private final VelocityMechanismIO io;
    private final VelocityMechanismIOInputs inputs = new VelocityMechanismIOInputs();

    private final PIDController pid;
    private final SimpleMotorFeedforward ff;

    public VelocityMechanism(VelocityMechanismIO io, double p, double i, double d, double kS, double kV, double kA, double tolerance, double goalVelocity){
        
        this.io = io;

        this.p = p;
        this.i = i;
        this.d = d;

        this.kS = kS;
        this.kV = kV;
        this.kA = kA;

        this.goalVelocity = goalVelocity;

        this.tolerance = tolerance;

        this.pid = new PIDController(p, i, d);
        this.pid.setTolerance(tolerance);

        this.ff = new SimpleMotorFeedforward(kS, kV, kA);
    }

    public void periodic(){
            
        io.updateInputs(inputs);

        if (RobotState.isDisabled()) { 
        pid.reset();
        io.setVoltage(0.0);
        return;
        }
        
        double pidOutput = pid.calculate(inputs.velocityRpm, goalVelocity);
        double ffOutput = ff.calculate(goalVelocity);

        io.setVoltage(pidOutput + ffOutput);

    }

    public boolean atGoal() {
    return pid.atSetpoint();
    }

    public void setGoal(double goalVelocity) {
    this.goalVelocity = goalVelocity;
    }

    public Command setVelocityCommand(double targetVelocityRpm) {
    return runOnce(() -> setGoal(targetVelocityRpm)).andThen(Commands.waitUntil(this::atGoal));
    }

}
