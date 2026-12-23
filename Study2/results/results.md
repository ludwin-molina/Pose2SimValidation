# Study2 results

One participant, one seated trial. These values are not a population estimate.

Pose markers, OpenSim scaling, seated inverse kinematics, and the contact model were rebuilt. MocoTrack was not rerun.

Seated inverse kinematics now has a mean marker RMS of 3.1 cm and a maximum marker RMS of 3.8 cm. Mean right hip flexion is 72.7 deg and mean left hip flexion is 70.6 deg. The right knee still shows four cycles. Right-knee vibration RMS is 0.012 deg. Standing marker placement matches the scaled model within 0.35 cm on average.

The seated model starts with no contact penetration. The seat plane is at 0.623 m and the floor plane is at 0.000 m. Maximum seat penetration is 0.94 mm. Maximum floor penetration is 9.28 mm, on the right toe when that foot returns toward the floor. Seat stiffness is 8e4 with dissipation 2.5. Floor stiffness is 1e5 with dissipation 2.0.

EMG sampling frequency: 2000 Hz, read from the MegaWin header. EMG offset: 50.500 s. Alignment score: 0.596.

The analysed window is the 33.7 s video trial. EMG outside that window was excluded. The current EMG figure is `emg_envelopes.png`. The previous Moco comparison files still describe the earlier kinematics and should not be read as the result of this rebuild.
