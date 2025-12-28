package frc.robot.subsystems.Rollers;

import org.littletonrobotics.junction.AutoLog;

import com.revrobotics.CANSparkMax;
import com.revrobotics.CANSparkLowLevel.MotorType;

import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;

public class RollersIONEO implements RollersIO {
    CANSparkMax intakeleft = new CANSparkMax(23, MotorType.kBrushless);
    CANSparkMax intakeright = new CANSparkMax(20, MotorType.kBrushless);
    CANSparkMax handoff = new CANSparkMax(13, MotorType.kBrushless);


    public RollersIONEO() {
        //positive voltage percentage -> note going in
        intakeleft.setInverted(IntakeConstants.LEFT_INVERSION);
        intakeright.setInverted(IntakeConstants.RIGHT_INVERSION);
        handoff.setInverted(IntakeConstants.HANDOFF_INVERSION);
        
        //fuses are rated for 40
        intakeleft.setSmartCurrentLimit(40);
        intakeright.setSmartCurrentLimit(40);
        handoff.setSmartCurrentLimit(40);

    }

    
    public void updateInputs(RollersIOInputs inputs) {
        inputs.current_Handoff = handoff.getOutputCurrent();
        inputs.current_leftIntake = intakeleft.getOutputCurrent();
        inputs.current_rightIntake = intakeright.getOutputCurrent();


        inputs.setpoint_Handoff = handoff.get();
        inputs.setpoint_leftIntake = intakeleft.get();
        inputs.setpoint_rightIntake = intakeright.get();

        inputs.temperature_Handoff = handoff.getMotorTemperature();
        inputs.temperature_leftIntake = intakeleft.getMotorTemperature();
        inputs.temperature_rightIntake = intakeright.getMotorTemperature();     
    }

    
    public void setSpeedLeftIntake(double speed) {
        intakeleft.set(speed);
    }

    public void setSpeedRightIntake(double speed) {
        intakeright.set(-speed);
    }

    public void setSpeedHandoff(double speed) {
        handoff.set(-speed);
    }




}