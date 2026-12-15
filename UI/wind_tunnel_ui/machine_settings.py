"""PC-side limits; must match arduino/base_esp32/config.h."""

# Machine travel limits (mm)
X_MIN, X_MAX = 0.0, 344.0
Z_MIN, Z_MAX = 0.0, 310.0

# Movement settings (mm/min)
INITIAL_FEED = 60.0
MAX_FEED = 12400.0

# Homing bypass
RECOVERY_MAX_MM = 100.0
RECOVERY_FEED = 1000.0

# Scan time estimation
SCAN_ACCELERATION_MM_S2 = 600.0
SCAN_POINT_OVERHEAD_S = 0.02