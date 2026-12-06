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
  Fixed-wing model built from Gazebo LiftDrag surfaces (see SIM_LiftDragPlane.h).

  LiftDragPlane::lift_drag() follows gazebo-classic's LiftDragPlugin::OnUpdate()
  (gazebo11 branch, plugins/LiftDragPlugin.cc), Copyright (C) 2014 Open Source
  Robotics Foundation, licensed under the Apache License, Version 2.0. It keeps
  that code's behaviour on purpose, quirks included, because the point of this
  model is to fly like Gazebo:
   - the in-plane velocity is vel - (vel . spanwise) * vel_unit;
   - "cosSweepAngle" is 1 - sin^2(sweep);
   - drag is |cd|, with cd linear in alpha;
   - the pitching moment (cma) is computed but forced to zero.
  PID::update() follows gazebo::common::PID::Update() (gazebo11): the
  command is clamped to [cmd_min, cmd_max] whenever cmd_max >= cmd_min.
 */

#include "SIM_LiftDragPlane.h"

#include <stdio.h>
#include <AP_Filesystem/AP_Filesystem.h>

using namespace SITL;

LiftDragPlane::LiftDragPlane(const char *frame_str) :
    Aircraft(frame_str)
{
    const char *colon = strchr(frame_str, ':');
    if (colon == nullptr || colon[1] == 0) {
        AP_HAL::panic("liftdrag model needs a JSON file: liftdrag:<file.json>");
    }
    load_model(colon + 1);

    // the skid pad contact (ground_contact) replaces the base ground model
    ground_behavior = GROUND_BEHAVIOR_NONE;
    lock_step_scheduled = true;
}

float LiftDragPlane::json_float(const AP_JSON::value &obj, const char *key)
{
    const AP_JSON::value &v = obj.get(key);
    if (v.is<bool>()) {
        return v.get<bool>() ? 1.0f : 0.0f;
    }
    if (!v.is<double>()) {
        AP_HAL::panic("liftdrag: bad or missing number %s", key);
    }
    return v.get<double>();
}

Vector3f LiftDragPlane::json_vector3(const AP_JSON::value &obj, const char *key)
{
    const AP_JSON::value &v = obj.get(key);
    if (!v.is<AP_JSON::value::array>() || !v.contains(2) || v.contains(3)) {
        AP_HAL::panic("liftdrag: bad or missing vector %s", key);
    }
    Vector3f r;
    for (uint8_t i = 0; i < 3; i++) {
        if (!v.get(i).is<double>()) {
            AP_HAL::panic("liftdrag: bad vector %s", key);
        }
        r[i] = v.get(i).get<double>();
    }
    return r;
}

void LiftDragPlane::load_model(const char *model_json)
{
    AP_JSON::value *obj = AP_JSON::load_json(model_json);
    if (obj == nullptr) {
        AP_HAL::panic("liftdrag: %s failed to load", model_json);
    }
    const AP_JSON::value &m = *obj;

    mass = json_float(m, "mass");
    rho = json_float(m, "air_density");
    frame_height = json_float(m, "frame_height");

    const AP_JSON::value &ct = m.get("contact");
    if (!ct.is<AP_JSON::value::object>()) {
        AP_HAL::panic("liftdrag: no contact");
    }
    const AP_JSON::value &pts = ct.get("points");
    if (!pts.is<AP_JSON::value::array>()) {
        AP_HAL::panic("liftdrag: no contact points");
    }
    contact.num_points = 0;
    for (const auto &p : pts.get<AP_JSON::value::array>()) {
        if (contact.num_points >= MAX_CONTACTS || !p.is<AP_JSON::value::array>() ||
            !p.contains(2)) {
            AP_HAL::panic("liftdrag: bad contact point");
        }
        Vector3f &v = contact.points[contact.num_points++];
        for (uint8_t i = 0; i < 3; i++) {
            v[i] = p.get(i).get<double>();
        }
    }
    contact.kp = json_float(ct, "kp");
    contact.mu = json_float(ct, "mu");
    contact.mu2 = json_float(ct, "mu2");
    contact.fdir1 = json_vector3(ct, "fdir1");

    const AP_JSON::value &in = m.get("inertia");
    if (!in.is<AP_JSON::value::array>() || !in.contains(2)) {
        AP_HAL::panic("liftdrag: bad inertia");
    }
    for (uint8_t r = 0; r < 3; r++) {
        for (uint8_t c = 0; c < 3; c++) {
            inertia[r][c] = in.get(r).get(c).get<double>();
        }
    }
    if (!inertia.inverse(inertia_inv)) {
        AP_HAL::panic("liftdrag: singular inertia");
    }

    const AP_JSON::value &jl = m.get("joints");
    if (!jl.is<AP_JSON::value::array>()) {
        AP_HAL::panic("liftdrag: no joints");
    }
    num_joints = 0;
    for (const auto &j : jl.get<AP_JSON::value::array>()) {
        if (num_joints >= MAX_JOINTS) {
            AP_HAL::panic("liftdrag: too many joints");
        }
        Joint &jt = joints[num_joints++];
        const std::string &type = j.get("type").get<std::string>();
        if (type == "position") {
            jt.type = Joint::Type::POSITION;
        } else if (type == "velocity") {
            jt.type = Joint::Type::VELOCITY;
        } else {
            AP_HAL::panic("liftdrag: joint type %s not supported", type.c_str());
        }
        jt.channel = json_float(j, "channel");
        jt.multiplier = json_float(j, "multiplier");
        jt.offset = json_float(j, "offset");
        jt.pid = PID {
            json_float(j, "p_gain"), json_float(j, "i_gain"), json_float(j, "d_gain"),
            json_float(j, "i_max"), json_float(j, "i_min"),
            json_float(j, "cmd_max"), json_float(j, "cmd_min"),
            0, 0
        };
        jt.inertia = json_float(j, "inertia");
        jt.damping = json_float(j, "damping");
        jt.lower = json_float(j, "lower");
        jt.upper = json_float(j, "upper");
        jt.axis = json_vector3(j, "axis");
        jt.cmd = 0;
        jt.pos = 0;
        jt.vel = 0;
        jt.aero_torque = 0;
        if (jt.inertia <= 0) {
            AP_HAL::panic("liftdrag: joint without inertia");
        }
    }

    const AP_JSON::value &rotor = m.get("rotor");
    if (rotor.is<AP_JSON::value::object>()) {
        rotor_joint = json_float(rotor, "joint");
        rotor_hub = json_vector3(rotor, "hub");
        if (rotor_joint < 0 || rotor_joint >= num_joints ||
            joints[rotor_joint].type != Joint::Type::VELOCITY) {
            AP_HAL::panic("liftdrag: bad rotor joint");
        }
    }
    rotor_angle = 0;

    const AP_JSON::value &sl = m.get("surfaces");
    if (!sl.is<AP_JSON::value::array>()) {
        AP_HAL::panic("liftdrag: no surfaces");
    }
    num_surfaces = 0;
    for (const auto &s : sl.get<AP_JSON::value::array>()) {
        if (num_surfaces >= MAX_SURFACES) {
            AP_HAL::panic("liftdrag: too many surfaces");
        }
        Surface &sf = surfaces[num_surfaces++];
        sf.a0 = json_float(s, "a0");
        sf.cla = json_float(s, "cla");
        sf.cda = json_float(s, "cda");
        sf.cma = json_float(s, "cma");
        sf.alpha_stall = json_float(s, "alpha_stall");
        sf.cla_stall = json_float(s, "cla_stall");
        sf.cda_stall = json_float(s, "cda_stall");
        sf.cma_stall = json_float(s, "cma_stall");
        sf.area = json_float(s, "area");
        sf.radial_symmetry = json_float(s, "radial_symmetry") > 0;
        sf.on_rotor = json_float(s, "on_rotor") > 0;
        sf.cp = json_vector3(s, "cp");
        sf.force_offset = json_vector3(s, "force_offset");
        sf.forward = json_vector3(s, "forward");
        sf.upward = json_vector3(s, "upward");
        sf.control_joint = json_float(s, "control_joint");
        sf.control_joint_rad_to_cl = json_float(s, "control_joint_rad_to_cl");
        if (sf.control_joint >= num_joints || (sf.on_rotor && rotor_joint < 0)) {
            AP_HAL::panic("liftdrag: bad surface joint");
        }
    }

    delete obj;
    ::printf("liftdrag: loaded %s (%u surfaces, %u joints, mass %.3f kg)\n",
             model_json, unsigned(num_surfaces), unsigned(num_joints), mass);
}

/*
  gazebo::common::PID::Update() (gazebo11). The command is minus the gains
  times the error, clamped when cmd_max >= cmd_min.
 */
float LiftDragPlane::PID::update(float error, float dt)
{
    if (!is_positive(dt) || isnan(error) || isinf(error)) {
        return 0;
    }
    const float p_term = p_gain * error;
    i_err += dt * error;
    float i_term = i_gain * i_err;
    if (i_term > i_max) {
        i_term = i_max;
        i_err = i_term / i_gain;
    } else if (i_term < i_min) {
        i_term = i_min;
        i_err = i_term / i_gain;
    }
    const float d_err = (error - p_err_last) / dt;
    p_err_last = error;
    const float d_term = d_gain * d_err;
    float cmd = -p_term - i_term - d_term;
    if (cmd_max >= cmd_min) {
        cmd = constrain_float(cmd, cmd_min, cmd_max);
    }
    return cmd;
}

// ignition::math::Vector3::Normalize(): a zero vector stays zero
static Vector3f gz_normalized(const Vector3f &v)
{
    const float len = v.length();
    if (is_zero(len)) {
        return v;
    }
    return v / len;
}

/*
  gazebo-classic LiftDragPlugin::OnUpdate() for one surface. vel is the
  velocity of the cp relative to the air; all vectors are in the body frame.
  Returns the force applied at the cp (no moment: Gazebo's cm is zero).
 */
Vector3f LiftDragPlane::lift_drag(const Surface &s, const Vector3f &vel,
                                  const Vector3f &forwardI, const Vector3f &upward) const
{
    if (vel.length() <= 0.01f) {
        return Vector3f();
    }
    const Vector3f velI = gz_normalized(vel);

    Vector3f upwardI;
    if (s.radial_symmetry) {
        const Vector3f tmp = forwardI % velI;
        upwardI = gz_normalized(forwardI % tmp);
    } else {
        upwardI = upward;
    }

    const Vector3f spanwiseI = gz_normalized(forwardI % upwardI);

    const float sinSweepAngle = constrain_float(spanwiseI * velI, -1.0f, 1.0f);
    const float cosSweepAngle = 1.0f - sinSweepAngle * sinSweepAngle;

    // Gazebo's expression (it subtracts along velI, not spanwiseI)
    const Vector3f velInLDPlane = vel - velI * (vel * spanwiseI);

    const Vector3f dragDirection = gz_normalized(-velInLDPlane);
    const Vector3f liftI = gz_normalized(spanwiseI % velInLDPlane);

    const float cosAlpha = constrain_float(liftI * upwardI, -1.0f, 1.0f);
    float alpha;
    if (liftI * forwardI >= 0.0f) {
        alpha = s.a0 + acosf(cosAlpha);
    } else {
        alpha = s.a0 - acosf(cosAlpha);
    }
    while (fabsf(alpha) > 0.5f * M_PI) {
        alpha = alpha > 0 ? alpha - M_PI : alpha + M_PI;
    }

    const float speedInLDPlane = velInLDPlane.length();
    const float q = 0.5f * rho * speedInLDPlane * speedInLDPlane;

    float cl;
    if (alpha > s.alpha_stall) {
        cl = (s.cla * s.alpha_stall + s.cla_stall * (alpha - s.alpha_stall)) * cosSweepAngle;
        cl = MAX(0.0f, cl);
    } else if (alpha < -s.alpha_stall) {
        cl = (-s.cla * s.alpha_stall + s.cla_stall * (alpha + s.alpha_stall)) * cosSweepAngle;
        cl = MIN(0.0f, cl);
    } else {
        cl = s.cla * alpha * cosSweepAngle;
    }

    if (s.control_joint >= 0) {
        cl = cl + s.control_joint_rad_to_cl * joints[s.control_joint].pos;
    }

    const Vector3f lift = liftI * (cl * q * s.area);

    float cd;
    if (alpha > s.alpha_stall) {
        cd = (s.cda * s.alpha_stall + s.cda_stall * (alpha - s.alpha_stall)) * cosSweepAngle;
    } else if (alpha < -s.alpha_stall) {
        cd = (-s.cda * s.alpha_stall + s.cda_stall * (alpha + s.alpha_stall)) * cosSweepAngle;
    } else {
        cd = (s.cda * alpha) * cosSweepAngle;
    }
    cd = fabsf(cd);

    const Vector3f drag = dragDirection * (cd * q * s.area);

    // Gazebo resets cm to zero ("cm needs testing"), so there is no moment.

    const Vector3f force = lift + drag;
    if (force.is_nan() || force.is_inf()) {
        return Vector3f();
    }
    return force;
}

/*
  The ArduPilot Gazebo plugin's controls: each joint target is
  multiplier * (offset + servo), servo = (pwm - 1000) / 1000 clamped to
  [-1, 1]; a PID turns the error into a joint torque. Joints move against
  their inertia, viscous damping and (rotor) aerodynamic torque, within
  their limits.
 */
void LiftDragPlane::update_joints(const struct sitl_input &input, float dt)
{
    const uint8_t substeps = MAX(1, (uint8_t)ceilf(dt / JOINT_MAX_STEP));
    const float h = dt / substeps;

    for (uint8_t i = 0; i < num_joints; i++) {
        Joint &j = joints[i];
        if (j.channel >= 0) {
            const float servo = constrain_float((input.servos[j.channel] - 1000) / 1000.0f, -1.0f, 1.0f);
            j.cmd = j.multiplier * (j.offset + servo);
        }
        for (uint8_t k = 0; k < substeps; k++) {
            const float state = j.type == Joint::Type::VELOCITY ? j.vel : j.pos;
            const float motor = j.pid.update(state - j.cmd, h);
            const float accel = (motor - j.damping * j.vel + j.aero_torque) / j.inertia;
            j.vel += accel * h;
            j.pos += j.vel * h;
            if (j.pos > j.upper) {
                j.pos = j.upper;
                j.vel = MIN(j.vel, 0.0f);
            } else if (j.pos < j.lower) {
                j.pos = j.lower;
                j.vel = MAX(j.vel, 0.0f);
            }
        }
    }
}

/*
  Ground contact at the skid pad corners. Gazebo (ODE) treats each contact as
  a stiff, inelastic constraint; here each corner below the ground gets a
  spring (kp) with critical damping, which settles the same way, and a
  Coulomb friction force: mu along fdir1 (projected on the ground), mu2
  across it, regularised by a viscous slope that is stable at this step.
  Adds the contact forces and moments (body frame, about the CoG).
 */
void LiftDragPlane::ground_contact(float dt, Vector3f &force, Vector3f &torque)
{
    if (contact.num_points == 0 || !is_positive(dt)) {
        return;
    }
    // NED z of the ground under the vehicle
    const float ground_z = -(ground_level - home.alt * 0.01f + ground_height_difference());

    // A point far below the ground is not a contact to push out with the
    // spring (SITL starts the vehicle with its CoG on the ground, and the
    // ground under it can jump): lift the vehicle out instead, as the base
    // ground model would, and stop it moving down.
    float deepest = 0;
    for (uint8_t i = 0; i < contact.num_points; i++) {
        deepest = MAX(deepest, float(position.z) + (dcm * contact.points[i]).z - ground_z);
    }
    if (deepest > MAX_CONTACT_DEPTH) {
        position.z -= deepest;
        velocity_ef.z = MIN(velocity_ef.z, 0.0f);
    }
    const float m_point = mass / contact.num_points;
    const float kd = 2.0f * sqrtf(contact.kp * m_point);
    // friction slope: brings a point's sliding speed to zero over ~5 steps
    const float c_friction = 0.2f * m_point / dt;

    Vector3f dir1 = dcm * contact.fdir1;
    dir1.z = 0;
    dir1 = gz_normalized(dir1);
    const Vector3f dir2(-dir1.y, dir1.x, 0);

    for (uint8_t i = 0; i < contact.num_points; i++) {
        const Vector3f &p = contact.points[i];
        const float depth = float(position.z) + (dcm * p).z - ground_z;
        if (depth <= 0) {
            continue;
        }
        const Vector3f v = velocity_ef + dcm * (gyro % p);
        const float normal = MAX(0.0f, contact.kp * depth + kd * v.z);
        const float f1 = -constrain_float(c_friction * (v * dir1),
                                          -contact.mu * normal, contact.mu * normal);
        const float f2 = -constrain_float(c_friction * (v * dir2),
                                          -contact.mu2 * normal, contact.mu2 * normal);
        const Vector3f f_ef = Vector3f(0, 0, -normal) + dir1 * f1 + dir2 * f2;
        const Vector3f f_bf = dcm.transposed() * f_ef;
        force += f_bf;
        torque += p % f_bf;
    }
}

/*
  update the plane simulation by one time step
 */
void LiftDragPlane::update(const struct sitl_input &input)
{
    update_wind(input);

    const float dt = frame_time_us * 1.0e-6f;

    // aerodynamic forces and moments about the CoG, from the current state
    Vector3f force;
    Vector3f torque;
    for (uint8_t i = 0; i < num_joints; i++) {
        joints[i].aero_torque = 0;
    }
    Matrix3f rotor_rot;
    rotor_rot.identity();
    if (rotor_joint >= 0) {
        rotor_rot.from_axis_angle(joints[rotor_joint].axis, rotor_angle);
    }
    for (uint8_t i = 0; i < num_surfaces; i++) {
        const Surface &s = surfaces[i];
        // Like Gazebo, the velocity is taken at cp but the force applied at
        // cp + force_offset (ODE's body frame is centred on the link's CoG).
        Vector3f cp, arm, fwd, up, vel;
        Vector3f rel, rel_arm;
        if (s.on_rotor) {
            const Joint &r = joints[rotor_joint];
            rel = rotor_rot * s.cp;
            rel_arm = rotor_rot * (s.cp + s.force_offset);
            fwd = rotor_rot * s.forward;
            up = rotor_rot * s.upward;
            cp = rotor_hub + rel;
            arm = rotor_hub + rel_arm;
            vel = velocity_air_bf + (gyro % cp) + ((r.axis * r.vel) % rel);
        } else {
            cp = s.cp;
            arm = s.cp + s.force_offset;
            fwd = s.forward;
            up = s.upward;
            vel = velocity_air_bf + (gyro % cp);
        }
        const Vector3f f = lift_drag(s, vel, fwd, up);
        force += f;
        torque += arm % f;
        if (s.on_rotor) {
            joints[rotor_joint].aero_torque += joints[rotor_joint].axis * (rel_arm % f);
        }
    }

    // joints, and their reaction on the airframe: the airframe's share of
    // the system's angular momentum change is minus the joints' own
    float joint_vel_before[MAX_JOINTS];
    for (uint8_t i = 0; i < num_joints; i++) {
        joint_vel_before[i] = joints[i].vel;
    }
    update_joints(input, dt);
    Vector3f joint_momentum;  // angular momentum of the joints relative to the airframe
    for (uint8_t i = 0; i < num_joints; i++) {
        const Joint &j = joints[i];
        if (is_positive(dt)) {
            torque -= j.axis * (j.inertia * (j.vel - joint_vel_before[i]) / dt);
        }
        joint_momentum += j.axis * (j.inertia * j.vel);
    }
    if (rotor_joint >= 0) {
        rotor_angle = wrap_2PI(rotor_angle + joints[rotor_joint].vel * dt);
    }

    ground_contact(dt, force, torque);

    // rigid body: I w' = tau - w x (I w + h)
    const Vector3f rot_accel = inertia_inv * (torque - (gyro % (inertia * gyro + joint_momentum)));
    accel_body = force / mass;

    update_dynamics(rot_accel);
    update_external_payload(input);

    // update lat/lon/altitude
    update_position();
    time_advance();

    // update magnetic field
    update_mag_field_bf();
}
