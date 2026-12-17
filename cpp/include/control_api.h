#ifndef DUAL_ARM_V2_2_CONTROL_API_H
#define DUAL_ARM_V2_2_CONTROL_API_H

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <functional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace dual_arm_v2_2_sdk {

enum class Group : uint8_t {
    ALL = 1,
    LEFT_ARM = 2,
    RIGHT_ARM = 3,
    HEAD = 4,
    ELEVATOR = 5,
};

enum class RetCode : int {
    SUCCESS = 0,
    CONTROLLER_ERROR = 1,
    SEND_FAILED = -1,
    RECEIVE_FAILED = -2,
    PARSE_FAILED = -3,
    TIMEOUT = -4,
    TARGET_OUT_OF_RANGE = -5,
    LINEAR_PATH_FAILED = -6,
};

enum class State : uint8_t {
    SHUTDOWN = 0,
    OPERATIONAL = 1,
    ERROR = 2,
};

// One-shot measured TCP proximity notification on the calling motion thread.
struct TcpProximity {
    std::vector<float> pose;  // x,y,z (m), qw,qx,qy,qz
    float distance_m;
    float angle_rad;
    // Receives the seven measured joints. Return promptly; do not issue SDK commands here.
    std::function<void(const std::vector<float>&)> on_near;
};

struct JointProximity {
    float distance_rad;  // Maximum absolute error across the seven commanded joints.
    std::function<void()> on_near;
};

struct JointFeedback {
    std::chrono::steady_clock::time_point received_at;
    std::vector<float> positions;
    std::vector<float> velocities;
};

class ControlApi {
public:
    // Angular arrival tolerance for each commanded joint or for the TCP orientation.
    static constexpr float kAngularReachTolRad = 2.0F * 0.01745329252F;

    explicit ControlApi(const std::string& config_prefix_path);
    // Override the three panel.general actuator modes for this instance only.
    ControlApi(const std::string& config_prefix_path, const std::string& actuator_mode,
               const std::string& movej_actuator_mode, const std::string& movel_actuator_mode);
    ~ControlApi();

    ControlApi(const ControlApi&) = delete;
    ControlApi& operator=(const ControlApi&) = delete;

    RetCode set_group(Group group, bool enable);
    std::tuple<RetCode, std::vector<State>> get_group_state(Group group) const;

    // Low follow (follow=false): send one point using panel.general.point_profile
    // and wait for interpolation to finish and measured joints to be within
    // 0.5 deg for 3 fresh samples, or TIMEOUT at 30 s.
    // speed_ratio 0 keeps the full joint-velocity soft limit; 1..100 scales
    // that limit. Above 100 returns CONTROLLER_ERROR. acc_time from config.yaml
    // is still the planned duration when it fits under the scaled limit.
    // High follow (follow=true) ignores speed_ratio and returns after the
    // packet is sent so the caller can keep a <=10 ms cadence. It does not
    // wait for the arm to arrive.
    RetCode move_joint(Group group, const std::vector<float>& joints,
                       bool follow = false, uint8_t trajectory_mode = 0,
                       uint16_t radio = 0, uint16_t speed_ratio = 50);

    // Single-arm intermediate waypoint. Returns within tolerance while the RT
    // trajectory may still be moving. Follow with another MoveJ.
    RetCode move_joint_blended(Group group, const std::vector<float>& joints,
                                float tolerance_rad, uint16_t speed_ratio = 50);

    RetCode move_joint_with_proximity(Group group, const std::vector<float>& joints,
                                      const TcpProximity& proximity, uint16_t speed_ratio = 50);
    // Blocking MoveJ with per-command joint arrival tolerance, in radians.
    RetCode move_joint_with_tolerance(Group group, const std::vector<float>& joints,
                                      uint8_t trajectory_mode, uint16_t radio, uint16_t speed_ratio,
                                      float tolerance_rad, const TcpProximity* proximity = nullptr);
    RetCode move_joint_with_joint_proximity(Group group, const std::vector<float>& joints,
                                            uint8_t trajectory_mode, uint16_t radio, uint16_t speed_ratio,
                                            float tolerance_rad, const JointProximity& near);
    RetCode move_line_with_proximity(Group group, const TcpProximity& proximity,
                                     uint16_t speed_ratio = 50, float acc_time = 0.0F);
    // Single-arm MoveL. Arrival requires both tolerances for three fresh samples.
    RetCode move_line_with_tolerance(Group group, const std::vector<float>& target_tool_pose,
                                     float position_tolerance_m, float orientation_tolerance_rad,
                                     uint16_t speed_ratio = 50, float acc_time = 0.0F,
                                     const TcpProximity* proximity = nullptr);

    // Cartesian line move (MoveL), matching dual_arm_sdk moveToolLine / kTaskLine.
    // target_tool_pose layout per arm: x, y, z (m), qw, qx, qy, qz — same frame as
    // get_tool_pose() / PlannerState ToolPose. LEFT_ARM or RIGHT_ARM -> 7 floats;
    // ALL -> 14 floats (left arm then right arm; head is held with zero task delta).
    // Blocks until each commanded tool pose is within 0.5 mm and 0.01 deg for 3
    // samples, or TIMEOUT at 30 s. Tracking faults return CONTROLLER_ERROR.
    RetCode move_line(Group group, const std::vector<float>& target_tool_pose,
                      uint16_t speed_ratio = 50, float acc_time = 0.0f);

    // Absolute TCP pose in the same format as move_line(). Solve endpoint IK,
    // then interpolate in joint space (kTask). Blocks until the TCP arrives.
    RetCode move_pose(Group group, const std::vector<float>& target_tool_pose,
                      uint16_t speed_ratio = 50, float acc_time = 0.0f);

    // Send the same absolute MoveP target as move_pose(). Return once three fresh
    // feedback samples are within both caller-supplied tolerances, so a subsequent
    // motion can take over while the tool is still moving.
    RetCode move_pose_until_near(Group group, const std::vector<float>& target_tool_pose,
                                 uint16_t speed_ratio, float position_tolerance_m,
                                 float orientation_tolerance_rad, float acc_time = 0.0f);

    // Read current tool pose feedback (7 floats per arm: x,y,z,qw,qx,qy,qz).
    std::tuple<RetCode, std::vector<float>> get_tool_pose(Group group) const;

    // Coalesced dual-arm streaming: update cached targets without sending.
    // Call set_joint_target() for each group, then flush_joint_command() once
    // per control cycle. Groups not updated since the last flush are held at
    // their current feedback pose when the packet is sent.
    RetCode set_joint_target(Group group, const std::vector<float>& joints);
    RetCode flush_joint_command(bool follow = false, uint8_t trajectory_mode = 0,
                                uint16_t radio = 0);
    void reset_joint_target_cache();

    // Independent dual-arm streaming (e.g. async left/right task loops).
    // start_dual_arm_streaming() runs an internal 100 Hz sender; each cycle
    // emits one packet with the latest left/right cache. Unupdated arms keep
    // their last target (not feedback-hold). Head uses feedback when not dirty.
    RetCode set_left_joint_target(const std::vector<float>& joints);
    RetCode set_right_joint_target(const std::vector<float>& joints);
    RetCode start_dual_arm_streaming(bool follow = true,
                                     uint8_t trajectory_mode = 2,
                                     uint16_t radio = 999, int hz = 100);
    void stop_dual_arm_streaming();
    bool is_dual_arm_streaming() const;

    // Independent dual-arm MoveL (ToolPose, kTaskLine). Layout per arm:
    // x,y,z (m), qw,qx,qy,qz — same as get_tool_pose() / move_line.
    //
    // Low-follow coalesced: set_left/right_tool_line_target(), then
    // start_dual_arm_tool_line_auto_flush(). One UDP packet merges L+R TaskCmd;
    // send_task_with_ack (blocking). Unupdated arm keeps last cache (sticky).
    // Or set targets and call flush_tool_line_command() once (no background thread).
    RetCode set_left_tool_line_target(const std::vector<float>& tool_pose);
    RetCode set_right_tool_line_target(const std::vector<float>& tool_pose);
    RetCode flush_tool_line_command(uint16_t speed_ratio = 50, float acc_time = 0.0f);
    void reset_tool_line_target_cache();
    RetCode start_dual_arm_tool_line_auto_flush(uint16_t speed_ratio = 50,
                                                float acc_time = 0.0f,
                                                int coalesce_ms = 10);
    void stop_dual_arm_tool_line_auto_flush();
    bool is_dual_arm_tool_line_auto_flush() const;

    // Nonblocking snapshot. Returns RECEIVE_FAILED if the feedback is stale.
    std::tuple<RetCode, JointFeedback> get_joint_feedback(Group group) const;
    std::tuple<RetCode, std::vector<float>> get_joint(Group group) const;
    // Wait up to 200 ms for a new, same-session joint measurement (radians).
    std::tuple<RetCode, std::vector<float>> get_fresh_joint(Group group) const;
    std::tuple<RetCode, std::vector<float>> get_joint_velocity(Group group) const;

    std::vector<float> set_joint_max_speed(Group group, const std::vector<float>& joint_limit);
    // Not implemented yet: returns SDK-local cache only; limits are not sent to
    // rt_control. Configure acceleration via config.yaml
    // robot.arm[].safety.joint_soft_limit.acceleration instead.
    std::vector<float> set_joint_max_acc(Group group, const std::vector<float>& joint_limit);
    std::vector<float> get_joint_max_limit(Group group) const;
    std::vector<float> get_joint_min_limit(Group group) const;

    // Gripper values are normalized integers: position 0=open, 1000=closed;
    // speed 1..1000 maps to 0.36..360 deg/s; force 1..1000 maps to
    // 0.001..1.0 Nm. LEFT_ARM maps to gripperL, RIGHT_ARM to gripperR.
    RetCode set_gripper_config(Group group, uint16_t speed, uint16_t force,
                               bool block, int timeout);
    RetCode set_gripper_position(Group group, uint16_t position,
                                 bool block, int timeout);
    std::tuple<RetCode, std::unordered_map<std::string, uint16_t>>
    get_gripper_state(Group group) const;

    // Gravity-compensated teach mode (torque control + kGravity on rt_control).
    // Requires force_control.gravity configured in robot YAML. Stops joint/tool
    // streaming if active. Pair with stop_teach_mode() before move_joint replay.
    RetCode start_teach_mode(bool gravity_comp = true);
    RetCode stop_teach_mode();

private:
    RetCode move_joint_impl(Group group, const std::vector<float>& joints, bool follow,
                            uint8_t trajectory_mode, uint16_t radio, uint16_t speed_ratio,
                            const TcpProximity* proximity, float tolerance_rad,
                            const JointProximity* joint_near = nullptr, bool blend = false);
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace dual_arm_v2_2_sdk

#endif
