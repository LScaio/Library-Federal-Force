package frc.team10466.lib.openLoopMechanisms;

import org.wpilib.hardware.bus.CANPort;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

public class OpenLoopMechanismIOSparkMax implements OpenLoopMechanismIO{
    
    private final SparkMax motor;
    private final RelativeEncoder encoderMotor;

    public OpenLoopMechanismIOSparkMax(CANPort canPort, int idMotor, int currentLimitAmps){
        this.motor = new SparkMax(canPort,idMotor, MotorType.kBrushless);

        this.encoderMotor = motor.getEncoder();

        SparkMaxConfig motorConfig = new SparkMaxConfig();

        motorConfig.idleMode(IdleMode.kCoast).smartCurrentLimit(currentLimitAmps);
        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

     @Override
    public void updateInputs(OpenLoopMechanismIOInputs inputs) {
    inputs.velocityRpm = encoderMotor.getVelocity().get();
    inputs.appliedVolts = motor.getAppliedOutput().get() * motor.getBusVoltage().get();
    inputs.currentAmps = motor.getOutputCurrent().get();
    }

      @Override
    public void setVoltage(double volts){
        motor.setVoltage(volts);
    }

    @Override
    public void stop(){
        motor.stopMotor();
    }

}
