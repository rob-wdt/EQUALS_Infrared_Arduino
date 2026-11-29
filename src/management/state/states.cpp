#include "states.h"
#include "control/point-navigator/point-navigator.h"
#include "utils/math-vector/math-vector.h"
#include "utils/function-intersector/function-intersector.h"

// Heading at which an object seen at relative_angle (camera angle, 0 = in front of the robot) is straight ahead.
// Command::align_angle is a heading in the gyro frame, a camera angle has to be turned into it
static int heading_to(StateContext &ctx, int relative_angle) { return ctx.gyro.yaw + relative_angle; }

bool near_target(StateContext &ctx, point target, float tolerance)
{
    float delta_x = ctx.coords.x - target.x;
    float delta_y = ctx.coords.y - target.y;

    return fabs(delta_x) <= tolerance && fabs(delta_y) <= tolerance;
}

int constrain_linear_speed(StateContext &ctx, int linear_speed, point target)
{
    int max = ctx.params.speed.max_speed;
    int min = ctx.params.speed.min_speed;
    int dist = ctx.params.speed.arrive_distance;
    MathVector target_vector(ctx.coords, target);

    if (fabs(target_vector.length()) < dist)
        return 0;
    if (linear_speed < min)
        return min;
    if (linear_speed > max)
        return max;
    return linear_speed;
}

// Drives to a point in field coordinates: the navigator gives a field heading, move_angle is relative to the robot
static void move_to(StateContext &ctx, Command &cmd, point target, const DistanceSpeedControl &control)
{
    PointNavigator navigator;
    navigator.compute(ctx.coords, target);
    const auto navigation = navigator.data();
    cmd.move_angle = navigation.move_angle - ctx.gyro.yaw;
    cmd.lin_speed = constrain_linear_speed(ctx, control.calculate(navigation.distance), target);
}

point forward_home(point own_goal, int own_goal_distance)
{
    FunctionIntersector fi;
    LinearFunction horizontal_line(0, own_goal.y + own_goal_distance);
    VerticalLine vertical_line(0);
    return fi.intersect(horizontal_line, vertical_line);
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ------------------------------------------------------------ COMMON ------------------------------------------------------- //

State *StateCalibrating::update(StateContext &ctx, Command &cmd)
{
    cmd.stop = true;
    cmd.calibrate = true; // blocking, Robot returns here when the gyroscope is ready
    return &ctx.states->idle;
}

State *StateIdle::update(StateContext &ctx, Command &cmd)
{
    cmd.stop = true;

    if (ctx.start_pressed)
    {
        if (ctx.start_role == RoleKind::GOALKEEPER)
            return &ctx.states->goalkeeper_return;

        if (ctx.start_role == RoleKind::FORWARD_DRIBBLER)
            return &ctx.states->forward_dribbler_search;

        if (ctx.start_role == RoleKind::FORWARD_SIMPLE)
            return &ctx.states->forward_simple_search;
    }
    return nullptr;
}

void StateOutRecovery::set_resume(State *state) { _resume = state; }

State *StateOutRecovery::update(StateContext &ctx, Command &cmd)
{
    // OutsHandler keeps the out until the robot is back inside by the hysteresis
    if (ctx.out == OutType::NO)
        return _resume ? _resume : &ctx.states->idle;

    cmd.lin_speed = ctx.params.speed.max_speed;
    cmd.move_angle = ctx.out_escape_angle - ctx.gyro.yaw;
    cmd.align_angle = 0;
    return nullptr;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ------------------------------------------------------ FORWARD DRIBBLER -------------------------------------------------- //

State *StateForwardDribblerSearch::update(StateContext &ctx, Command &cmd)
{
    if (ctx.ball_visible)
        return &ctx.states->forward_dribbler_approach;

    if (ctx.own_goal_known)
        move_to(ctx, cmd, ctx.own_goal, ctx.params.forward_dribbler.search);

    cmd.align_angle = 0;
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

State *StateForwardDribblerApproach::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.ball_visible)
        return &ctx.states->forward_dribbler_search;

    if (ctx.cam.ball_distance <= 20)
        return &ctx.states->forward_dribbler_capture;

    move_to(ctx, cmd, ctx.ball, ctx.params.forward_dribbler.approach);

    cmd.align_angle = heading_to(ctx, ctx.cam.ball_angle);
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

void StateForwardDribblerCapture::enter(StateContext &ctx) { _holding = false; }

State *StateForwardDribblerCapture::update(StateContext &ctx, Command &cmd)
{
    // Drive only when the ball has been captured for capture_ms without a break,
    // so the dribbler has time to get hold of it. Losing the ball starts the count again
    if (!ctx.ball_captured)
        _holding = false;
    else if (!_holding)
    {
        _holding = true;
        _timer.set_time_ms(ctx.params.forward_dribbler.capture_ms);
    }
    else if (_timer.time_is_up())
        return &ctx.states->forward_dribbler_drive;

    if (!ctx.ball_visible && !ctx.ball_captured)
        return &ctx.states->forward_dribbler_search;

    if (ctx.ball_visible && ctx.cam.ball_distance > 20)
        return &ctx.states->forward_dribbler_approach;

    if (ctx.ball_visible && !ctx.ball_captured)
        move_to(ctx, cmd, ctx.ball, ctx.params.forward_dribbler.capture);

    cmd.align_angle = heading_to(ctx, ctx.cam.ball_angle);
    cmd.dribble = true;
    cmd.kick = false;

    return nullptr;
}

State *StateForwardDribblerDrive::update(StateContext &ctx, Command &cmd)
{
    if (ctx.opp_goal_visible && ctx.cam.opp_goal_distance <= ctx.params.forward_dribbler.kick_goal_distance)
        return &ctx.states->forward_dribbler_kick;

    if (!ctx.ball_captured)
        return &ctx.states->forward_dribbler_approach;

    if (ctx.opp_goal_visible)
    {
        cmd.align_angle = MathVector(ctx.coords, ctx.opp_goal).angle();
        move_to(ctx, cmd, ctx.opp_goal, ctx.params.forward_dribbler.drive);
    }
    else
    {
        cmd.align_angle = 0;
        cmd.move_angle = 0;
    }

    cmd.align_mode = AlignMode::BALL_HOLD;
    cmd.dribble = true;
    cmd.kick = false;

    return nullptr;
}

void StateForwardDribblerKick::enter(StateContext &ctx)
{
    _timer.set_time_ms(ctx.params.forward_dribbler.kick_cooldown_ms);
    _fired = false;
}

State *StateForwardDribblerKick::update(StateContext &ctx, Command &cmd)
{
    if (_timer.time_is_up())
        return &ctx.states->forward_dribbler_search;

    if (ctx.opp_goal_visible)
    {
        cmd.align_angle = MathVector(ctx.coords, ctx.opp_goal).angle();
        move_to(ctx, cmd, ctx.opp_goal, ctx.params.forward_dribbler.kick);
    }
    else
    {
        cmd.align_angle = 0;
        cmd.move_angle = 0;
    }

    if (!_fired)
    {
        cmd.kick = true;
        _fired = true;
    }

    cmd.dribble = true;
    cmd.stop = false;

    return nullptr;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ------------------------------------------------------- FORWARD SIMPLE --------------------------------------------------- //

State *StateForwardSimpleSearch::update(StateContext &ctx, Command &cmd)
{
    if (ctx.ball_visible)
        return &ctx.states->forward_simple_approach;

    if (ctx.own_goal_known)
        move_to(ctx, cmd, forward_home(ctx.own_goal, ctx.params.forward_simple.home_distance), ctx.params.forward_simple.search);

    cmd.align_angle = 0;
    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

State *StateForwardSimpleApproach::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.ball_visible)
        return &ctx.states->forward_simple_search;

    if (ctx.cam.ball_distance <= ctx.params.forward_simple.orbit_distance)
        return &ctx.states->forward_simple_orbit;

    move_to(ctx, cmd, ctx.ball, ctx.params.forward_simple.approach);

    cmd.align_angle = heading_to(ctx, ctx.cam.opp_goal_angle);
    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

State *StateForwardSimpleOrbit::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.ball_visible)
        return &ctx.states->forward_simple_search;

    if (fabs(ctx.cam.ball_angle) <= ctx.params.forward_simple.orbit_exit_angle)
        return &ctx.states->forward_simple_capture;

    cmd.move_angle = ctx.cam.ball_angle + (ctx.cam.ball_angle < 0 ? -90 : 90);
    cmd.lin_speed = ctx.params.speed.max_speed;
    cmd.align_angle = heading_to(ctx, ctx.cam.opp_goal_angle);
    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

State *StateForwardSimpleCapture::update(StateContext &ctx, Command &cmd)
{
    if (ctx.ball_captured)
        return &ctx.states->forward_simple_kick;

    if (!ctx.ball_visible)
        return &ctx.states->forward_simple_search;

    if (ctx.cam.ball_distance > ctx.params.forward_simple.orbit_distance)
        return &ctx.states->forward_simple_approach;

    if (ctx.cam.ball_distance <= ctx.params.forward_simple.orbit_distance && ctx.cam.ball_angle >= ctx.params.forward_simple.orbit_enter_angle)
        return &ctx.states->forward_simple_orbit;

    move_to(ctx, cmd, ctx.ball, ctx.params.forward_simple.capture);

    cmd.align_angle = heading_to(ctx, ctx.cam.opp_goal_angle);
    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

State *StateForwardSimpleDrive::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.ball_captured)
        return &ctx.states->forward_simple_capture;

    if (ctx.opp_goal_visible && ctx.cam.opp_goal_distance <= ctx.params.forward_simple.kick_goal_distance)
        return &ctx.states->forward_simple_kick;

    if (ctx.opp_goal_visible)
    {
        move_to(ctx, cmd, ctx.opp_goal, ctx.params.forward_simple.drive);
    }
    else
    {
        cmd.move_angle = 0;
    }

    cmd.align_angle = 0;
    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

void StateForwardSimpleKick::enter(StateContext &ctx)
{
    _timer.set_time_ms(ctx.params.forward_simple.kick_cooldown_ms);
    _fired = false;
}

State *StateForwardSimpleKick::update(StateContext &ctx, Command &cmd)
{
    if (_timer.time_is_up())
        return &ctx.states->forward_simple_search;

    if (ctx.opp_goal_visible)
    {
        cmd.align_angle = heading_to(ctx, ctx.cam.opp_goal_angle);
        move_to(ctx, cmd, ctx.opp_goal, ctx.params.forward_simple.kick);
    }
    else
    {
        cmd.align_angle = 0;
        cmd.move_angle = 0;
    }

    if (!_fired)
    {
        cmd.kick = true;
        _fired = true;
    }

    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.stop = false;

    return nullptr;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ----------------------------------------------------------- GOALKEEPER ------------------------------------------------------ //

State *StateGoalkeeperReturn::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.own_goal_known)
        return nullptr;

    if (MathVector(ctx.coords, ctx.own_goal).length() <= ctx.params.goalkeeper.guard_distance)
        return &ctx.states->goalkeeper_guard_front;

    cmd.align_angle = 0;
    cmd.dribble = false;
    cmd.kick = false;
    move_to(ctx, cmd, ctx.own_goal, ctx.params.goalkeeper.return_to_goal);
    return nullptr;
}
/*
Guard zone around the own goal, all relative to the goal center:

             ball
                \
     LEFT        \  FRONT        RIGHT
                  \
         +---------x---------+        y = guard_line_distance, x from -guard_half_width to +guard_half_width
        /           \         \
       /             \         \      side lines at guard_side_angle to the goal line
  ----/---------------O---------\---- goal line, O = own goal center

The robot stands where the goal -> ball line crosses the zone border, so it is always between the ball and the goal
*/

enum class GuardSide : int8_t
{
    LEFT = -1,
    FRONT = 0,
    RIGHT = 1
};

// The goal -> ball line is y = kx + b, or x = const when the ball is straight in front of the goal
static bool ball_line_vertical(StateContext &ctx) { return fabs(ctx.ball.x - ctx.own_goal.x) < 0.01; }

static LinearFunction ball_line(StateContext &ctx)
{
    float k = (ctx.ball.y - ctx.own_goal.y) / (ctx.ball.x - ctx.own_goal.x);
    return LinearFunction(k, ctx.own_goal.y - k * ctx.own_goal.x);
}

// x (relative to the goal center) where the goal -> ball line crosses the front line, continued to both sides.
// The ball is level with the goal or behind it: the line never reaches the front line, it goes off to the side
static float front_crossing_x(StateContext &ctx)
{
    if (ctx.ball.y <= ctx.own_goal.y)
        return ctx.ball.x >= ctx.own_goal.x ? INFINITY : -INFINITY;
    if (ball_line_vertical(ctx))
        return 0;

    FunctionIntersector intersector;
    LinearFunction front_line(0, ctx.own_goal.y + ctx.params.goalkeeper.guard_line_distance);
    return intersector.intersect(ball_line(ctx), front_line).x - ctx.own_goal.x;
}

// Which part of the border to guard
static GuardSide guard_side(StateContext &ctx)
{
    if (!ctx.ball_visible)
        return GuardSide::FRONT;

    float x = front_crossing_x(ctx);
    if (x > ctx.params.goalkeeper.guard_half_width)
        return GuardSide::RIGHT;
    if (x < -ctx.params.goalkeeper.guard_half_width)
        return GuardSide::LEFT;
    return GuardSide::FRONT;
}

static State *guard_state(StateContext &ctx, GuardSide side)
{
    switch (side)
    {
    case GuardSide::LEFT:
        return &ctx.states->goalkeeper_guard_left;
    case GuardSide::RIGHT:
        return &ctx.states->goalkeeper_guard_right;
    default:
        return &ctx.states->goalkeeper_guard_front;
    }
}

// Point on the front line where the goal -> ball line crosses it, kept between its ends
static point guard_front_point(StateContext &ctx)
{
    float half = ctx.params.goalkeeper.guard_half_width;
    float x = ctx.ball_visible ? constrain(front_crossing_x(ctx), -half, half) : 0; // no ball: the middle of the line
    return {ctx.own_goal.x + x, ctx.own_goal.y + ctx.params.goalkeeper.guard_line_distance};
}

// Point on a side line (side = LEFT or RIGHT) where the goal -> ball line crosses it, kept between the end of the
// front line and the goal line
static point guard_side_point(StateContext &ctx, GuardSide side)
{
    float s = static_cast<int>(side);
    float front_y = ctx.own_goal.y + ctx.params.goalkeeper.guard_line_distance;
    point corner = {ctx.own_goal.x + s * ctx.params.goalkeeper.guard_half_width, front_y};
    if (!ctx.ball_visible)
        return corner;

    // The side line goes from the corner outwards and back to the goal line: y = kx + b, x = const at 90 deg
    float angle = radians(ctx.params.goalkeeper.guard_side_angle);
    bool side_vertical = fabs(cos(angle)) < 0.001;
    float k = side_vertical ? 0 : -s * tan(angle);
    LinearFunction side_line(k, corner.y - k * corner.x);
    VerticalLine side_vertical_line(corner.x);

    FunctionIntersector intersector;
    point p;
    if (ball_line_vertical(ctx))
    {
        if (side_vertical)
            return corner; // parallel
        p = intersector.intersect(VerticalLine(ctx.own_goal.x), side_line);
    }
    else
    {
        LinearFunction ball = ball_line(ctx);
        if (side_vertical)
            p = intersector.intersect(ball, side_vertical_line);
        else if (ball.k_coef() == side_line.k_coef())
            return corner; // parallel
        else
            p = intersector.intersect(ball, side_line);
    }

    // The lines cross on the other side of the goal, not between the goal and the ball
    if (dot(MathVector(ctx.own_goal, p), MathVector(ctx.own_goal, ctx.ball)) < 0)
        return corner;

    // Only the part from the corner to the goal line belongs to the zone
    float y = constrain(p.y, ctx.own_goal.y, front_y);
    if (y == p.y)
        return p;
    return {side_vertical ? corner.x : (y - side_line.b_koef()) / k, y};
}

// Drives to the guard point and slows down near it, otherwise the robot overshoots and swings around it.
// At the point it stands still until the point (or the robot) moves guard_hold_distance away
void StateGoalkeeperGuard::_guard(StateContext &ctx, Command &cmd, point target, const DistanceSpeedControl &control)
{
    move_to(ctx, cmd, target, control);
    cmd.align_angle = heading_to(ctx, ctx.cam.ball_angle);
    cmd.dribble = false;
    cmd.kick = false;
}

State *StateGoalkeeperGuardFront::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.own_goal_known)
        return &ctx.states->goalkeeper_return;

    if (ctx.ball_captured)
        return &ctx.states->goalkeeper_kick;

    MathVector ball(ctx.coords, ctx.ball);
    if (ball.length() <= ctx.params.goalkeeper.clear_distance)
        return &ctx.states->goalkeeper_clear;

    GuardSide side = guard_side(ctx);
    if (side != GuardSide::FRONT)
        return guard_state(ctx, side);

    _guard(ctx, cmd, guard_front_point(ctx), ctx.params.goalkeeper.guard_front);
    return nullptr;
}

State *StateGoalkeeperGuardLeft::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.own_goal_known)
        return &ctx.states->goalkeeper_return;

    if (ctx.ball_captured)
        return &ctx.states->goalkeeper_kick;

    MathVector ball(ctx.coords, ctx.ball);
    if (ball.length() <= ctx.params.goalkeeper.clear_distance)
        return &ctx.states->goalkeeper_clear;

    GuardSide side = guard_side(ctx);
    if (side != GuardSide::LEFT)
        return guard_state(ctx, side);

    _guard(ctx, cmd, guard_side_point(ctx, GuardSide::LEFT), ctx.params.goalkeeper.guard_left);
    return nullptr;
}

State *StateGoalkeeperGuardRight::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.own_goal_known)
        return &ctx.states->goalkeeper_return;

    if (ctx.ball_captured)
        return &ctx.states->goalkeeper_kick;

    MathVector ball(ctx.coords, ctx.ball);
    if (ball.length() <= ctx.params.goalkeeper.clear_distance)
        return &ctx.states->goalkeeper_clear;

    GuardSide side = guard_side(ctx);
    if (side != GuardSide::RIGHT)
        return guard_state(ctx, side);

    _guard(ctx, cmd, guard_side_point(ctx, GuardSide::RIGHT), ctx.params.goalkeeper.guard_right);
    return nullptr;
}

State *StateGoalkeeperClear::update(StateContext &ctx, Command &cmd)
{
    if (ctx.ball_captured)
        return &ctx.states->goalkeeper_kick;

    MathVector target(ctx.coords, ctx.ball);
    if (target.length() > ctx.params.goalkeeper.clear_distance)
        return &ctx.states->goalkeeper_return;

    move_to(ctx, cmd, target.end(), ctx.params.goalkeeper.clear);

    cmd.align_angle = heading_to(ctx, ctx.cam.ball_angle);
    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.kick = false;

    return nullptr;
}

void StateGoalkeeperKick::enter(StateContext &ctx)
{
    _timer.set_time_ms(ctx.params.forward_simple.kick_cooldown_ms);
    _fired = false;
}

State *StateGoalkeeperKick::update(StateContext &ctx, Command &cmd)
{
    if (_timer.time_is_up())
        return &ctx.states->goalkeeper_return;

    if (ctx.ball_captured)
        return &ctx.states->goalkeeper_kick;

    cmd.align_angle = heading_to(ctx, ctx.cam.opp_goal_angle);
    move_to(ctx, cmd, ctx.opp_goal, ctx.params.forward_simple.kick);

    if (!_fired)
    {
        cmd.kick = true;
        _fired = true;
    }

    cmd.align_mode = AlignMode::NORMAL;
    cmd.dribble = false;
    cmd.stop = false;

    return nullptr;
}
