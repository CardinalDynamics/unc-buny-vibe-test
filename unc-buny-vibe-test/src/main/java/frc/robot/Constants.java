package frc.robot;

/** Edit here first. All lengths in meters unless labeled. Times in seconds. */
public final class Constants {
    private Constants() {}
    public static final String CANIVORE = "*"; // replace with Tuner X name or serial
    public static final int DRIVER = 0, PIGEON = 2, CANDLE = 1;
    public static final int LEFT = 51, RIGHT = 52, WRIST = 60, ROLLER = 61, RANGE = 62;

    // Independent commissioning switches. No motor devices constructed until selected.
    public static final boolean DRIVE = false, INTAKE = false, LEDS = false;
    public static final boolean ELEVATOR = false, WRIST_ENABLED = false;
    // Only enable after both axes have been independently verified.
    public static final boolean COORDINATED = false;
    public static final double ELEVATOR_TEST_ROT = 1, WRIST_TEST_DEG = 5;
    public static final double ELEVATOR_CAP = 1, WRIST_CAP = 5; // increase in stages to 60 and 140
    public static final double PEAK_VOLTS = 4; // preliminary axis cap, up to 12 after tuning
    public static final double ELEVATOR_MAX = 60, WRIST_MAX = 140;
    public static final double RATIO = 68.72, LEVEL_DEG = 79.857708;
    public static final double E_TOL = 0.5, W_TOL = 3, E_SLOW = 0.4, W_SLOW = 3;
    public static final double SETTLE_SEC = 0.08, MOVE_TIMEOUT = 10, STALE_SEC = 0.12;
    public static final double RANGE_STALE_SEC = 0.075;
    public static final double THRESHOLD = 0.2286, DEBOUNCE_SEC = 0.100;
    public static final double SCORE_STOW_DELAY_SEC = 0.75;
    public static final double PICKUP_V = -5, HOLD_V = -1, EJECT_V = 8;
    public static final double STICK_DEADBAND = 0.03, TRIGGER = 0.5;
    public static final double FREE_MPS = 4.389, MAX_ANGULAR_RATE_RPS = 0.75;
    public static final double DRIVE_SCALE = 0.2; // raise to 1 after floor tests
    public static final double FLASH_HZ = 4, BRIGHTNESS = 0.5;
    public static final int LAST_LED = 127;
    public static final boolean ROLLER_INVERT = false;

    public enum Pose {
        STOW(0,0), HUMAN(0,0), TIPPED(0,133.879388), TRANSFER(0,105.55),
        STANDING(12.48,139.243013), LOW(50.156,139.243013),
        MEDIUM(53.873,139.243013), HIGH(59.34,139.243013);
        public final double elevator, wrist;
        Pose(double e, double w) { elevator=e; wrist=w; }
        public boolean score() { return this==LOW || this==MEDIUM || this==HIGH; }
        public boolean pickup() { return this!=STOW && !score(); }
    }
}
