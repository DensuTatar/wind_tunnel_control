"""PC-side settings of the measurement strategy (coarse sweep).
Machine travel limits live in machine_settings.py."""
COARSE_NX = 14          # nodes along X (horizontal)
COARSE_NZ = 13          # nodes along Z (vertical)
COARSE_DX_MM = 24.6     # node pitch along X
COARSE_DZ_MM = 23.8     # node pitch along Z
SETTLE_S = 0.5          # wait after each move before sampling [s]; verify with a baseline recorded right after a move
READINGS_PER_NODE = 5   # default actual readings per node; operator may change it
MAX_READINGS_PER_NODE = 10000  # explicit UI/backend cap; larger recommendations are displayed, not silently clamped
SE_TARGET_MS = 0.1      # required accuracy of a node value [m/s]; sizes the averaging time (T_avg)
BASELINE_DEFAULT_S = 60.0         # default length of the baseline recording [s]
BASELINE_MIN_INTERVAL_S = 0.001   # fastest reading rate during the baseline (1 kHz cap; real hardware is slower)
SENSOR_REPLY_TIMEOUT_S = 0.5   # a MEASURE reply normally takes ~10 ms; later than this the node is skipped (SENSOR_FAILED)

# FS7 EvaKit calibration (supplied formula). The ESP32 only reports the sensor output voltage U [V];
# the conversion to m/s happens here on the PC (backend/measurement/fs7.py): U = U0 * sqrt(1 + K * v^N).
FS7_U0_V = 1.5964       # zero-flow output voltage [V]
FS7_K = 0.657
FS7_N = 0.5165
