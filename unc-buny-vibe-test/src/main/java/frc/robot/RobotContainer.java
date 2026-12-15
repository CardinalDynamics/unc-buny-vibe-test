package frc.robot;

import static frc.robot.Constants.*;
import com.ctre.phoenix6.CANBus;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public final class RobotContainer {
    private final XboxController driver=new XboxController(DRIVER);
    private final CommandSwerveDrivetrain drive;
    private final Superstructure mechanisms;

    public RobotContainer() {
        if (!Motion.inside(0,0,ELEVATOR_CAP,WRIST_CAP) || !(PEAK_VOLTS>0 && PEAK_VOLTS<=12))
            throw new IllegalArgumentException("Invalid commissioning limits");
        var bus=new CANBus(CANIVORE);
        var rio=new CANBus("rio");
        drive=DRIVE && TunerConstants.ready() ? TunerConstants.create(bus) : null;
        SmartDashboard.putString("Drive/Status",!DRIVE ? "Off" :
            drive==null ? "Missing calibration" : "Configured - verify hardware");
        if (DRIVE && drive==null) DriverStation.reportError("Check TunerConstants calibration",false);
        if (drive!=null) {
            drive.setDefaultCommand(Commands.runEnd(()->drive.drive(driver),drive::stop,drive));
            new Trigger(()->DriverStation.isTeleopEnabled() && driver.isConnected()
                && driver.getStartButton()).onTrue(Commands.runOnce(drive::seedFieldCentric,drive));
        }
        mechanisms=new Superstructure(driver,bus,rio);
        mechanisms.setDefaultCommand(mechanisms.coordinator());
    }
    public void stop() {
        mechanisms.stop();
        if (drive!=null) drive.stop();
    }
}
