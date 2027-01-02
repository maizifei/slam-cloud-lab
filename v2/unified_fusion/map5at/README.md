# Map-5 AT/AU/AV/AW (2027-01-02)
Parent 53280807272 all 10 succeeded. Circle02 152/152 MapAbsolute; 60s
gap 141/141, 0.1875m entire post-anchor reference diagnostic. Campus09
45/214 MapAbsolute and 169 innovation rejections, 39.26m RMS mainly vertical;
last approved at ~245s after bind. The actual frozen anchor contains ~4.15deg
pitch vs native LIO map anchor near zero pitch; original HF startup 1s is
nonstatic (accel std norm 1.089m/s^2), estimated x bias ~-0.689 m/s^2 and
large long alignment drift. Source-only 2s quiet rule finds earliest window
at 14s, std 0.153m/s^2, gyro RMS 0.0151rad/s, native LIO span 0.0098m.
No reference used to find this window; not proof of cause.

AT records the measured initial vectors and actual HF alignment/bias history.
AU three actual independent arms: exact raw suffix H and M, full sensor
M with identical delayed map anchor and same map CDR. Local plan resolves
three past witnesses indices 4/5/6, bootstrap index 7 and 212 scheduled map
observations. Retains original header/record timestamps and all actual IMU/LIO
samples after cut. No synthetic IMU, no map innovation threshold change.
Dependent score shares map anchor per initialization group and common epochs;
no new fit to official reference. This is a source-qualified offline restart
control, not an implemented causal online dynamic initialization solution.

AV Circle02 180s central gap (119 scheduled) and 20s minimum cadence (35
scheduled); retained observations exactly identical, no new matching or truth.
AW four source-locked frame/trajectory diagnostic scores and two actual
single-excursion 20m controls for Parking00 and Transition01 (cap10 retained).
No additional weights tuned; original GNSS cap reconciles 573 actual factors,
but does not improve precision. No core modification or production promotion.
