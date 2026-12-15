package frc.robot;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public final class Robot extends TimedRobot {
    private final RobotContainer container;
    public Robot() {
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog());
        container=new RobotContainer();
    }
    @Override public void robotPeriodic() { CommandScheduler.getInstance().run(); }
    @Override public void disabledInit() { container.stop(); }
    @Override public void autonomousInit() { container.stop(); }
    @Override public void testInit() {
        CommandScheduler.getInstance().cancelAll();
        container.stop();
    }
}
