"""PC-side limits; must match arduino/base_esp32/config.h."""
X_MIN, X_MAX = 0.0, 344.0
Z_MIN, Z_MAX = 0.0, 310.0
INITIAL_FEED = 60.0
RECOVERY_MAX_MM = 100.0  # must match config.h
RECOVERY_FEED = 1000.0  # must match config.h
MAX_FEED = 12400.0  # must equal MAX_FEED_MM_MIN in config.h; high speeds not yet validated on the custom firmware
