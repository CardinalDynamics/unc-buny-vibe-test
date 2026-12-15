package frc.robot.subsystems;

import static frc.robot.Constants.*;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.ConeLogic.Light;

public final class LEDs extends SubsystemBase {
    private final CANdle candle;
    private final RGBWColor red=new RGBWColor(255,0,0), green=new RGBWColor(0,255,0);
    private Light previous;
    public LEDs(CANBus bus) {
        candle=new CANdle(CANDLE,bus);
        var config=new CANdleConfiguration();
        config.LED.withStripType(StripTypeValue.GRB).withBrightnessScalar(BRIGHTNESS);
        SmartDashboard.putBoolean("Lights/Configured",candle.getConfigurator().apply(config).isOK());
    }
    public void show(Light mode) {
        if (candle.hasResetOccurred()) previous=null;
        if (mode==previous) return;
        boolean ok;
        if (mode==Light.FLASH) {
            ok=candle.setControl(new StrobeAnimation(0,LAST_LED).withColor(red)
                .withFrameRate(FLASH_HZ).withSlot(0)).isOK();
        } else {
            var color=mode==Light.GREEN ? green : mode==Light.RED ? red : new RGBWColor(0,0,0);
            ok=candle.setControl(new EmptyAnimation(0)).isOK()
                && candle.setControl(new SolidColor(0,LAST_LED).withColor(color)).isOK();
        }
        SmartDashboard.putBoolean("Lights/OK",ok);
        previous=ok ? mode : null;
    }
}
