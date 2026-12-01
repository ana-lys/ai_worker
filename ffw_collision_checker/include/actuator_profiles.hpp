#pragma once

#include <array>
#include <string_view>

// ---------------------------------------------------------------------------
// Arm actuator identification profiles for ffw_sg2 (arms only -- gripper is
// treated as static, lift/head/wheels are out of scope).
//
// k_nm_per_a / i0_a / curve_fit_voltage_v are Step-0 K priors, copied from
// the header of each config/../3rd_party/robotis_ffw/*_digitized_curve.csv
// (already fit there, not re-derived here).
//
// j_rotor_kgm2 / ia0_kgm2 are ESTIMATED, not from a datasheet: Robotis
// publishes neither combined nor rotor-only inertia for these actuators.
// Modeled as a thin-ring rotor:
//   J_rotor = kRotorShapeFactor * (kRotorMassFraction * weight_kg) * r^2
//   r       = diameter_m / 2 (or half the housing width for PH42)
//   ia0_kgm2 = gear_ratio^2 * j_rotor_kgm2
// Treat ia0_kgm2 as a prior for the slow-sweep identification only
// (qdd ~ 0 there); refine later via Fourier excitation per PLAN.md.
//
// Source data mirrored in config/actuator_profiles.{yaml,csv,xml} -- keep
// all four in sync by hand (small, static table; not worth a generator).
// ---------------------------------------------------------------------------

namespace ffw_actuator_profiles {

inline constexpr double kRotorMassFraction = 0.15;  // m_rotor / m_total
inline constexpr double kRotorShapeFactor = 0.6;    // thin-ring approx

enum class ActuatorType {
  kYm080_230_r099_rh,  // arm joints 1-3, both arms
  kYm070_210_r099_rh,  // arm joints 4-6, both arms
  kPh42_020_s300_r,    // arm joint 7 / wrist, both arms
};

struct ActuatorSpec {
  ActuatorType type;
  std::string_view name;
  double weight_kg;
  double diameter_m;       // outer housing diameter (or width, for PH42)
  double gear_ratio;       // N
  double rated_torque_nm;
  double rated_current_a;
  double no_load_speed_rpm;
  double nominal_voltage_v;
  double k_nm_per_a;        // Step-0 K prior, from digitized curve fit
  double i0_a;               // current-sensor offset at tau=0, from curve fit
  double curve_fit_voltage_v;  // implied supply voltage the curve fit found
  double j_rotor_kgm2;      // estimated rotor-only inertia (motor side)
  double ia0_kgm2;          // gear_ratio^2 * j_rotor_kgm2 (output-side armature prior)
};

inline constexpr ActuatorSpec kYm080_230_r099_rh{
    ActuatorType::kYm080_230_r099_rh, "YM080-230-R099-RH",
    /*weight_kg=*/1.200, /*diameter_m=*/0.080, /*gear_ratio=*/99.0,
    /*rated_torque_nm=*/26.0, /*rated_current_a=*/10.7, /*no_load_speed_rpm=*/32.2,
    /*nominal_voltage_v=*/24.0,
    /*k_nm_per_a=*/5.329, /*i0_a=*/2.330, /*curve_fit_voltage_v=*/24.10,
    /*j_rotor_kgm2=*/1.728000e-04, /*ia0_kgm2=*/1.693613};

inline constexpr ActuatorSpec kYm070_210_r099_rh{
    ActuatorType::kYm070_210_r099_rh, "YM070-210-R099-RH",
    /*weight_kg=*/0.790, /*diameter_m=*/0.070, /*gear_ratio=*/99.0,
    /*rated_torque_nm=*/14.6, /*rated_current_a=*/11.0, /*no_load_speed_rpm=*/57.3,
    /*nominal_voltage_v=*/24.0,
    /*k_nm_per_a=*/3.415, /*i0_a=*/3.467, /*curve_fit_voltage_v=*/23.99,
    /*j_rotor_kgm2=*/8.709750e-05, /*ia0_kgm2=*/0.853643};

inline constexpr ActuatorSpec kPh42_020_s300_r{
    ActuatorType::kPh42_020_s300_r, "PH42-020-S300-R",
    /*weight_kg=*/0.340, /*diameter_m=*/0.042, /*gear_ratio=*/303.75,
    /*rated_torque_nm=*/5.1, /*rated_current_a=*/1.5, /*no_load_speed_rpm=*/32.7,
    /*nominal_voltage_v=*/24.0,
    /*k_nm_per_a=*/4.598, /*i0_a=*/0.344, /*curve_fit_voltage_v=*/23.25,
    /*j_rotor_kgm2=*/1.349460e-05, /*ia0_kgm2=*/1.245067};

struct JointProfile {
  std::string_view joint_name;
  const ActuatorSpec* actuator;
};

// Order matches an arms-only 14-DOF identification model: left arm 1-7,
// then right arm 1-7. Keep in sync with config/actuator_profiles.yaml's
// `joints:` list.
inline constexpr std::array<JointProfile, 14> kArmJointProfiles{{
    {"arm_l_joint1", &kYm080_230_r099_rh},
    {"arm_l_joint2", &kYm080_230_r099_rh},
    {"arm_l_joint3", &kYm080_230_r099_rh},
    {"arm_l_joint4", &kYm070_210_r099_rh},
    {"arm_l_joint5", &kYm070_210_r099_rh},
    {"arm_l_joint6", &kYm070_210_r099_rh},
    {"arm_l_joint7", &kPh42_020_s300_r},
    {"arm_r_joint1", &kYm080_230_r099_rh},
    {"arm_r_joint2", &kYm080_230_r099_rh},
    {"arm_r_joint3", &kYm080_230_r099_rh},
    {"arm_r_joint4", &kYm070_210_r099_rh},
    {"arm_r_joint5", &kYm070_210_r099_rh},
    {"arm_r_joint6", &kYm070_210_r099_rh},
    {"arm_r_joint7", &kPh42_020_s300_r},
}};

}  // namespace ffw_actuator_profiles
