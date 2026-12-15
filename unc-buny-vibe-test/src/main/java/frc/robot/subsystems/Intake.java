package frc.robot.subsystems;

import static frc.robot.Constants.*;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.*;
import com.ctre.phoenix6.signals.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public final class Intake extends SubsystemBase {
    private final TalonFX roller;
    private final CANrange sensor;
    private final VoltageOut output=new VoltageOut(0);
    private boolean motorOK, sensorOK;
    public Intake(CANBus rio) {
        roller=new TalonFX(ROLLER,rio);
        sensor=new CANrange(RANGE,rio);
        var c=Axis.base(30);
        // Roller has a separate voltage envelope from the two positioning axes.
        c.Voltage.withPeakForwardVoltage(12).withPeakReverseVoltage(-12);
        c.MotorOutput.Inverted=ROLLER_INVERT ? InvertedValue.Clockwise_Positive :
            InvertedValue.CounterClockwise_Positive;
        motorOK=roller.getConfigurator().apply(c).isOK();
        var range=new CANrangeConfiguration();
        range.ProximityParams.withProximityThreshold(THRESHOLD).withProximityHysteresis(0);
        sensorOK=sensor.getConfigurator().apply(range).isOK();
        sensorOK &= sensor.getDistance().setUpdateFrequency(50).isOK();
        sensorOK &= sensor.getMeasurementHealth().setUpdateFrequency(50).isOK();
        roller.hasResetOccurred();
        sensor.hasResetOccurred();
    }
    public double distance() {
        if (sensor.hasResetOccurred()) sensorOK=false;
        var d=sensor.getDistance();
        var h=sensor.getMeasurementHealth();
        double age=d.getTimestamp().getLatency();
        SmartDashboard.putNumber("Cone/DistanceM",d.getValueAsDouble());
        SmartDashboard.putNumber("Cone/AgeSec",age);
        boolean good=sensorOK && d.getStatus().isOK() && h.getStatus().isOK()
            && h.getValue()==MeasurementHealthValue.Good && age<RANGE_STALE_SEC
            && h.getTimestamp().getLatency()<STALE_SEC && d.getValueAsDouble()>0;
        SmartDashboard.putBoolean("Cone/Valid",good);
        return good ? d.getValueAsDouble() : Double.NaN;
    }
    public void setVoltage(double volts) {
        if (roller.hasResetOccurred()) motorOK=false;
        if (motorOK) motorOK=roller.setControl(output.withOutput(volts)).isOK();
        if (!motorOK) roller.stopMotor();
        SmartDashboard.putBoolean("Roller/Healthy",motorOK);
        SmartDashboard.putNumber("Roller/DemandV",motorOK ? volts : 0);
    }
}
