package frc.team10466.lib.positionMechanisms;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import org.wpilib.hardware.bus.CANPort;

public class PositionMechanismIOSparkMax implements PositionMechanismIO{
    
    private final SparkMax leaderMotor;
    private final SparkMax[] followersMotor;
    private final RelativeEncoder encoderMotor;
    private final double conversionFactor;

    public PositionMechanismIOSparkMax(CANPort canPort, int idLeader, double conversionFactor, int currentLimitAmps, double offset, boolean invert, int... idsFollowers){

        this.leaderMotor = new SparkMax(canPort,idLeader, MotorType.kBrushless);
        this.followersMotor = new SparkMax[idsFollowers.length];
        for (int i = 0; i < idsFollowers.length; i++) {
        this.followersMotor[i] = new SparkMax(canPort,idsFollowers[i], MotorType.kBrushless);
        }

        this.encoderMotor = leaderMotor.getEncoder();
        this.conversionFactor = conversionFactor;

        
        SparkMaxConfig leaderConfig = new SparkMaxConfig();
        SparkMaxConfig followersConfig = new SparkMaxConfig();
        
        leaderConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(currentLimitAmps);
        followersConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(currentLimitAmps).follow(leaderMotor, invert);

        leaderMotor.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        for (SparkMax follower : followersMotor) {follower.configure(followersConfig,ResetMode.kResetSafeParameters,PersistMode.kPersistParameters);}

        encoderMotor.setPosition(offset / conversionFactor);
    }

    @Override
    public void updateInputs(PositionMechanismIOInputs inputs) {
    inputs.position = encoderMotor.getPosition().get() * conversionFactor;
    inputs.velocityMetersPerSec = (encoderMotor.getVelocity().get() / 60.0) * conversionFactor;
    inputs.appliedVolts = leaderMotor.getAppliedOutput().get() * leaderMotor.getBusVoltage().get();
    inputs.currentAmps = leaderMotor.getOutputCurrent().get();
    }

      @Override
    public void setVoltage(double volts){
        leaderMotor.setVoltage(volts);
    }

    @Override
    public void stop(){
        leaderMotor.stopMotor();
    }



}
