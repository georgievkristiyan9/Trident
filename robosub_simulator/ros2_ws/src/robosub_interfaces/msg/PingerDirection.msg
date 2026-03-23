# PingerDirection.msg
# Simulated acoustic pinger sensor output

std_msgs/Header header

# Estimated bearing to pinger in vehicle body frame
# azimuth:   angle in XY plane (0=forward, +CCW from above, degrees)
# elevation: angle from horizontal (positive = upward, degrees)
float32 azimuth_deg
float32 elevation_deg

# Signal strength (0.0 = not detectable, 1.0 = maximum)
float32 signal_strength

# Estimated range in meters (noisy)
float32 estimated_range_m

# Frequency of detected pinger (Hz)
float32 frequency_hz

# Noise metrics
float32 snr_db              # Signal-to-noise ratio in dB
bool detection_valid        # True when signal is above noise floor

# Raw hydrophone data (optional, for advanced algorithms)
float32[4] hydrophone_tdoa  # Time difference of arrival (microseconds)
