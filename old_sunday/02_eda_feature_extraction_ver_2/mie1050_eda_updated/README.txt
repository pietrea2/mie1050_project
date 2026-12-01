MIE1050 Cross-Terrain EDA (three classes only)

Terrain classes included: basement, hallway, carpet.
Colors: basement=blue, hallway=green, carpet=orange.

Run:
python terrain_eda.py --input master_window_features_2s.csv --output-dir terrain_eda_output

The script filters any other terrain labels out and warns if encountered.
Sampling rate: 18.87 Hz (Nyquist frequency: 9.435 Hz).
For ML, split/group by recording or session, not randomly by window.
