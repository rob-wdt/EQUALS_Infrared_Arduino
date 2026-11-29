#pragma once

#include <Arduino.h>

#include "control/camera-data-parser/camera-data-parser.h"
#include "control/robot-coordinates-calculator/robot-coordinates-calculator.h"
#include "control/outs-handler-coords/outs-handler-coords.h"
#include "core/sensors/BNO055/BNO055.h"

struct StateSet;

enum class RoleKind : uint8_t
{
    NONE,
    ATTACKER_DRIBBLER,
    ATTACKER_SIMPLE,
    DEFENDER
};

// Which regulator turns the robot to Command::align_angle
enum class AlignMode : uint8_t
{
    NORMAL,
    BALL_HOLD // the dribbler holds the ball: softer and slower, so the ball isn't lost on the turn
};

// What the active state wants the robot to do this tick
struct Command
{
    float lin_speed = 0;
    int move_angle = 0;  // relative to the robot
    int align_angle = 0; // heading in the gyro frame (0 = the direction set at calibration), not a camera angle
    AlignMode align_mode = AlignMode::NORMAL;
    bool stop = false;
    bool kick = false;
    bool calibrate = false;
    bool dribble = false;
};

// Initial values, tune on the field

struct DistanceSpeedControl
{
    float kp;        // linear command units per cm
    int speed_limit; // 0 uses the shared speed limit

    explicit DistanceSpeedControl(float gain, int limit = 0) : kp(gain), speed_limit(limit) {}

    float calculate(float distance) const
    {
        return constrain(kp * distance, 0.0f, speed_limit > 0 ? speed_limit : 255.0f);
    }
};

struct AttackerSimpleStateParams
{
    int home_distance = 50;      // cm
    int orbit_enter_angle = 21;  // deg
    int orbit_exit_angle = 10;   // deg
    int orbit_distance = 25;     // cm
    int kick_goal_distance = 80; // cm
    unsigned long kick_cooldown_ms = 100;

    DistanceSpeedControl search{2.0f};
    DistanceSpeedControl approach{5.0f};
    DistanceSpeedControl orbit{0.0f};
    DistanceSpeedControl capture{7.0f, 140};
    DistanceSpeedControl drive{0.0f};
    DistanceSpeedControl kick{7.0f};
};

struct AttackerDribblerStateParams
{
    unsigned long capture_ms = 200;
    int kick_goal_distance = 80; // cm
    unsigned long kick_cooldown_ms = 100;

    DistanceSpeedControl search{2.0f};
    DistanceSpeedControl approach{5.0f};
    DistanceSpeedControl capture{5.0f};
    DistanceSpeedControl drive{1.0f};
    DistanceSpeedControl kick{1.0f};
};

struct DefenderStateParams
{
    int guard_distance = 50; // cm from own goal, must be less than attacker.home_distance
    // Guard zone around the own goal (cm, relative to the goal center seen by the camera):
    // a front line y = guard_line_distance from -guard_half_width to +guard_half_width
    // and two side lines from its ends back to the goal line, at guard_side_angle to the goal line
    int guard_line_distance = 30;
    int guard_half_width = 35;
    int guard_side_angle = 60; // deg, 90 = straight back (a rectangle), less = wider at the goal line
    // Coordinates are noisy: the guard point jumps by a few cm every frame and the robot would chase it forever.
    // Closer than guard_arrive_distance -> stop, move again only when the point is guard_hold_distance away
    int guard_arrive_distance = 3; // cm
    int guard_hold_distance = 6;   // cm
    float guard_smoothing = 0.7;   // 0..1, how much the guard point follows a new measurement each frame (1 = no smoothing)
    DistanceSpeedControl return_to_goal{5.0f};
    DistanceSpeedControl guard_front{20.0f};
    DistanceSpeedControl guard_left{12.0f};
    DistanceSpeedControl guard_right{12.0f};
};

struct RoleSwitchingStateParams
{
    float ball_position_tolerance = 10; // cm from the reference point in field coordinates
    float ball_distance_tolerance = 10; // cm from the reference distance
    int ball_angle_tolerance = 30;      // degrees from the reference field bearing
    unsigned long ball_stable_ms = 3000;
    unsigned long attack_duration_ms = 5000;
};

struct speedParams
{
    int max_speed = 200;
    int min_speed = 100;
    int arrive_distance = 10; // cm, this close to the target -> stop movement
};

struct StateParams
{
    speedParams speed;
    DistanceSpeedControl out_recovery{12.0f};
    AttackerSimpleStateParams attacker_simple;
    AttackerDribblerStateParams attacker_dribbler;
    DefenderStateParams defender;
    RoleSwitchingStateParams role_switching;
};

// Everything a state may look at. Filled by Robot (inputs) and StateMachine (derived fields)
struct StateContext
{
    cameraData cam;
    gyroData gyro;
    point coords;
    OutType out;
    float out_escape_distance; // cm to the recovery target
    int out_escape_angle;      // where to drive to get back into the field
    bool ball_visible;
    bool ball_captured;
    bool start_pressed;
    bool stop_pressed;
    RoleKind start_role;
    StateParams params;

    // Derived by StateMachine
    point ball; // field coordinates, valid while ball_visible
    bool opp_goal_visible;
    bool own_goal_visible;
    point opp_goal;      // field coordinates, valid while opp_goal_visible
    bool own_goal_known; // the own goal has been seen at least once
    point own_goal;      // field coordinates, the last place it was seen
    unsigned long ball_still_ms;
    unsigned long ball_lost_ms;
    StateSet *states;
};

class State
{
public:
    virtual void enter(StateContext &ctx) {}
    // Fills cmd and returns the next state, nullptr means "stay"
    virtual State *update(StateContext &ctx, Command &cmd) = 0;
    virtual RoleKind role() const { return RoleKind::NONE; }
    // Name for printing and debugging
    virtual const char *name() const = 0;
};
