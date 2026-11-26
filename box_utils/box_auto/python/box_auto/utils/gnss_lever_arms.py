"""Front-antenna lever arms of the CPT7 (IE -imula): from the CPT7 IMU's centre of navigation to the front GNSS antenna's
phase centre, metres, in the IMU's axes right / forward / up. The 2024 box and the 2025-26 box were measured separately
with the AP20 total station; neither value is used for the other. Every recording's IE TC names the one it used in the
mission registry (cfg/missions.yaml, gnss; ie_solved = IE estimated it per run from the cad_2024 seed)."""
LEVER_ARMS_RFU_M = {
    "measured_2025_26": (-0.0371, 0.1387, 0.1820),  # AP20 prism test, 7 missions 2025-26; best of 5 (lever_arm_choice_20261126)
    "measured_2024": (-0.0346, 0.1430, 0.1855),  # AP20 prism test 2024 (grandtour_2024_ie_tc v3_measured_lever_arm)
    "cad_2024": (-0.0361, 0.13924890003, 0.193298),  # CAD, calibration_cad.yaml, 2024 CPT7 axes (the 3 Nov value / seed)
}
BACK_ANTENNA_2024_FRD_M = (-0.4302, -0.0376, -0.0374)  # back antenna, cpt7_imu forward / right / down, AP20 prism test 2024
