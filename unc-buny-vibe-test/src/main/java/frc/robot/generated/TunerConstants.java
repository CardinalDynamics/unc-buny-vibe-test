package frc.robot.generated;

import static frc.robot.Constants.*;
import static edu.wpi.first.units.Units.*;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.*;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/** Hand-authored using the Phoenix 6 2026 factory API. Not a Tuner X export. */
public final class TunerConstants {
    private TunerConstants() {}
    public static final double DRIVE_RATIO=Double.NaN, COUPLING=Double.NaN, STEER_RATIO=26;
    // Ratios are motor turns per output turn. Offsets are signed CANcoder magnet offsets in turns.
    private record Corner(int drive, double x, double y, double offset,
                          boolean driveInv, boolean steerInv, boolean encoderInv) {}
    // Verify all three direction flags on EACH corner before enabling.
    private static final Corner FL=new Corner(11, 12.125, 12.375, Double.NaN,false,true,false);
    private static final Corner FR=new Corner(21, 12.125,-12.375, Double.NaN,true,true,false);
    private static final Corner BL=new Corner(41,-12.125, 12.375, Double.NaN,false,true,false);
    private static final Corner BR=new Corner(31,-12.125,-12.375, Double.NaN,true,true,false);

    public static boolean ready() {
        for (Corner c:new Corner[]{FL,FR,BL,BR})
            if (!(Math.abs(c.offset)<=1)) return false;
        return DRIVE_RATIO>0 && COUPLING>0 && STEER_RATIO>0
            && Double.isFinite(DRIVE_RATIO+COUPLING+STEER_RATIO)
            && DRIVE_SCALE>0 && DRIVE_SCALE<=1 && !CANIVORE.isBlank();
    }

    private static TalonFXConfiguration limits(double stator,double supply) {
        return new TalonFXConfiguration().withCurrentLimits(new CurrentLimitsConfigs()
            .withStatorCurrentLimit(stator).withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimit(supply).withSupplyCurrentLimitEnable(true));
    }

    private static SwerveModuleConstants<TalonFXConfiguration,TalonFXConfiguration,CANcoderConfiguration>
        module(Corner c) {
        // Provisional steer gains. Check sensor sign, tune friction/speed, then P and damping.
        var steer=new Slot0Configs().withKP(100).withKI(0).withKD(0.5)
            .withKS(0.1).withKV(1.91).withKA(0)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
        // Drive velocity loop is unused for open loop. Characterize kS/kV before adding P.
        var drive=new Slot0Configs().withKP(0.1).withKI(0).withKD(0).withKS(0).withKV(0.124);
        return new SwerveModuleConstantsFactory<TalonFXConfiguration,TalonFXConfiguration,CANcoderConfiguration>()
            .withDriveMotorGearRatio(DRIVE_RATIO).withSteerMotorGearRatio(STEER_RATIO)
            .withCouplingGearRatio(COUPLING).withWheelRadius(Inches.of(2))
            .withSteerMotorGains(steer).withDriveMotorGains(drive)
            .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
            .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
            .withSlipCurrent(Amps.of(70)) // requested stator cap, not measured traction
            .withSpeedAt12Volts(MetersPerSecond.of(FREE_MPS))
            .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated)
            .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated)
            .withFeedbackSource(SteerFeedbackType.RemoteCANcoder)
            .withDriveMotorInitialConfigs(limits(70,50)).withSteerMotorInitialConfigs(limits(30,25))
            .withEncoderInitialConfigs(new CANcoderConfiguration())
            .withSteerInertia(KilogramSquareMeters.of(0.01)).withDriveInertia(KilogramSquareMeters.of(0.035))
            .withSteerFrictionVoltage(Volts.of(0.2)).withDriveFrictionVoltage(Volts.of(0.2))
            .createModuleConstants(c.drive+1,c.drive,c.drive+2,Rotations.of(c.offset),
                Inches.of(c.x),Inches.of(c.y),c.driveInv,c.steerInv,c.encoderInv);
    }
    public static CommandSwerveDrivetrain create(CANBus bus) {
        if (!ready()) throw new IllegalStateException("Incomplete swerve calibration");
        return new CommandSwerveDrivetrain(new SwerveDrivetrainConstants()
            .withCANBusName(bus.getName()).withPigeon2Id(PIGEON),
            module(FL),module(FR),module(BL),module(BR));
    }
}
