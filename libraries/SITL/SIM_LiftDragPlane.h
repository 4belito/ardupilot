/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  Fixed-wing model built from Gazebo LiftDrag surfaces.

  Redoes, inside SITL, what Gazebo computes for a model flown through the
  ArduPilot Gazebo plugin: gazebo-classic's LiftDragPlugin on every surface,
  the plugin's joint control loops (POSITION for control surfaces, VELOCITY
  for the propeller), a rigid body with the SDF's composite inertia, and a
  skid pad on the ground. So a headless run flies like the Gazebo one.

  The model comes from a JSON file generated from the Gazebo SDF
  (tools/zephyr_sdf_to_json.py in uav-cyber-sim):
      --model liftdrag:@ROMFS/models/zephyr.json
 */

#pragma once

#include "SIM_Aircraft.h"

#include <AP_JSON/AP_JSON.h>

namespace SITL {

class LiftDragPlane : public Aircraft {
public:
    LiftDragPlane(const char *frame_str);

    /* update model by one time step */
    void update(const struct sitl_input &input) override;

    /* static object creator */
    static Aircraft *create(const char *frame_str) {
        return NEW_NOTHROW LiftDragPlane(frame_str);
    }

private:
    static constexpr uint8_t MAX_JOINTS = 8;
    static constexpr uint8_t MAX_SURFACES = 16;
    // joint dynamics are integrated with steps no longer than this (s)
    static constexpr float JOINT_MAX_STEP = 0.00025f;

    // gazebo::common::PID, as the ArduPilot Gazebo plugin uses it
    struct PID {
        float p_gain, i_gain, d_gain;
        float i_max, i_min;
        float cmd_max, cmd_min;
        float i_err;
        float p_err_last;
        float update(float error, float dt);
    };

    struct Joint {
        enum class Type { POSITION, VELOCITY } type;
        int8_t channel;
        float multiplier;
        float offset;
        PID pid;
        float inertia;      // about the joint axis (kg m^2)
        float damping;      // viscous (N m s/rad)
        float lower, upper; // position limits (rad)
        Vector3f axis;      // body frame
        float cmd;          // position (rad) or velocity (rad/s) target
        float pos;          // rad
        float vel;          // rad/s
        float aero_torque;  // aerodynamic torque about the axis (N m)
    };

    struct Surface {
        float a0, cla, cda, cma;
        float alpha_stall, cla_stall, cda_stall, cma_stall;
        float area;
        bool radial_symmetry;
        bool on_rotor;      // cp/forward/upward spin with the rotor
        Vector3f cp;        // body frame, from the CoG (or the hub when on_rotor)
        Vector3f force_offset;  // the force acts at cp + this (Gazebo/ODE quirk)
        Vector3f forward;   // body frame (at rotor angle 0 when on_rotor)
        Vector3f upward;
        int8_t control_joint;
        float control_joint_rad_to_cl;
    };

    static constexpr uint8_t MAX_CONTACTS = 8;

    // Ground contact is modelled here (skid pad corners), so the base class
    // must never clamp the vehicle to the ground itself.
    bool on_ground() const override { return false; }

    Matrix3f inertia;
    Matrix3f inertia_inv;
    float rho;

    // skid pad: stiff, critically damped contact at each point, with
    // Coulomb friction mu along fdir1 and mu2 across it (as ODE does)
    struct {
        Vector3f points[MAX_CONTACTS];  // body frame, from the CoG
        uint8_t num_points;
        float kp;
        float mu, mu2;
        Vector3f fdir1;                 // body frame
    } contact;

    // deeper than this, a contact lifts the vehicle out instead of pushing (m)
    static constexpr float MAX_CONTACT_DEPTH = 0.02f;

    void ground_contact(float dt, Vector3f &force, Vector3f &torque);
    int8_t rotor_joint = -1;
    Vector3f rotor_hub;     // body frame, from the CoG
    float rotor_angle;      // rad

    Joint joints[MAX_JOINTS];
    uint8_t num_joints;
    Surface surfaces[MAX_SURFACES];
    uint8_t num_surfaces;

    void load_model(const char *model_json);
    Vector3f lift_drag(const Surface &s, const Vector3f &vel,
                       const Vector3f &forward, const Vector3f &upward) const;
    void update_joints(const struct sitl_input &input, float dt);

    static float json_float(const AP_JSON::value &obj, const char *key);
    static Vector3f json_vector3(const AP_JSON::value &obj, const char *key);
};

} // namespace SITL
