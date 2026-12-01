Cross-terrain EDA outputs

Input: /mnt/data/mie1050_consolidated/master_window_features_2s.csv
Window length: as recorded in the CSV (expected 2 seconds)
Sampling rate provided by user: 18.87 Hz

Plots include feature distributions by terrain, feature vs measured velocity,
terrain mean feature heatmap, feature correlation heatmap, and actual velocity
vs target speed group.

IMPORTANT: These are exploratory plots, not model evaluation. Windows from the
same recording are correlated. For future ML, split by recording/session (groups),
not random windows. Terrain features plotted here omit RPM and velocity as direct
features; velocity is used as the x-axis in speed plots. Terrain may still be
confounded by speed, and speeds may not overlap evenly across terrains.

Sampling rate of 18.87 Hz is low for conventional vibration frequency analysis.
Time-domain statistics are appropriate exploratory features; do not interpret
frequency-domain features without confirming sampling, sensor filtering, and aliasing.
