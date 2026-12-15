package frc.robot.subsystems;

import static frc.robot.Constants.*;
import com.ctre.phoenix6.hardware.*;
import com.ctre.phoenix6.swerve.*;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj2.command.Subsystem;

public final class CommandSwerveDrivetrain extends SwerveDrivetrain<TalonFX,TalonFX,CANcoder>
        implements Subsystem {
    private final SwerveRequest.FieldCentric field=new SwerveRequest.FieldCentric()
        .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake brake=new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.Idle idle=new SwerveRequest.Idle();

    public CommandSwerveDrivetrain(SwerveDrivetrainConstants cfg,SwerveModuleConstants<?,?,?>... corners) {
        super(TalonFX::new,TalonFX::new,CANcoder::new,cfg,corners);
        register();
    }
    private static double axis(double value) {
        return -MathUtil.applyDeadband(value,STICK_DEADBAND)*DRIVE_SCALE;
    }
    public void drive(XboxController pad) {
        if (!DriverStation.isTeleopEnabled() || !pad.isConnected()) { stop(); return; }
        if (pad.getPOV()==90) { setControl(brake); return; }
        setControl(field.withVelocityX(axis(pad.getLeftY())*FREE_MPS)
            .withVelocityY(axis(pad.getLeftX())*FREE_MPS)
            .withRotationalRate(axis(pad.getRightX())*2*Math.PI*MAX_ANGULAR_RATE_RPS));
    }
    public void stop() { setControl(idle); }
}
