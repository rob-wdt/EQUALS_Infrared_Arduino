#include "states.h"
#include "control/point-navigator/point-navigator.h"
#include "utils/math-vector/math-vector.h"
#include "utils/function-intersector/function-intersector.h"

// Heading at which an object seen at relative_angle (camera angle, 0 = in front of the robot) is straight ahead.
// Command::align_angle is a heading in the gyro frame, a camera angle has to be turned into it
static int heading_to(StateContext &ctx, int relative_angle) { return ctx.gyro.yaw + relative_angle; }

// The navigator gives a field heading. The movement controller expects a robot-relative angle.
static void move_to(StateContext &ctx, Command &cmd, point target, const DistanceSpeedControl &control, float arrive_distance)
{
    PointNavigator navigator;
    navigator.compute(ctx.coords, target);
    const auto navigation = navigator.data();
    cmd.move_angle = navigation.move_angle - ctx.gyro.yaw;
    if (navigation.distance < arrive_distance)
        return;

    const int speed = control.calculate(navigation.distance);
    cmd.lin_speed = constrain(speed, ctx.params.speed.min_speed, ctx.params.speed.max_speed);
}

static void move_to(StateContext &ctx, Command &cmd, point target, const DistanceSpeedControl &control)
{
    move_to(ctx, cmd, target, control, ctx.params.speed.arrive_distance);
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
        move_to(ctx, cmd, point{0, 0}, ctx.params.forward_dribbler.search);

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
        move_to(ctx, cmd, point{0, 0}, ctx.params.forward_simple.search);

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

// Ordered along the path: a (left), b (front), c (right).
enum class GuardSegment : uint8_t
{
    LEFT,
    FRONT,
    RIGHT
};

struct GuardPath
{
    point vertices[4]; // left end, A, C, right end
    float side_slope;  // outward x displacement per cm towards the goal line
};

static GuardPath guard_path(const StateContext &ctx)
{
    const auto &params = ctx.params.goalkeeper;
    const point goal = ctx.own_goal;
    const float half = params.guard_half_width;
    const float height = params.guard_line_distance;
    const float angle = radians(params.guard_side_angle);
    const float side_slope = params.guard_side_angle == 90 ? 0.0f : cos(angle) / sin(angle);
    const float outer = half + height * side_slope;
    return {{{goal.x - outer, goal.y}, {goal.x - half, goal.y + height}, {goal.x + half, goal.y + height}, {goal.x + outer, goal.y}},
            side_slope};
}

static State *guard_state(StateContext &ctx, GuardSegment segment)
{
    switch (segment)
    {
    case GuardSegment::LEFT:
        return &ctx.states->goalkeeper_guard_left;
    case GuardSegment::RIGHT:
        return &ctx.states->goalkeeper_guard_right;
    default:
        return &ctx.states->goalkeeper_guard_front;
    }
}

struct GuardTarget
{
    GuardSegment segment;
    point position;
};

// Intersect the ray from the goal towards the ball with a segment of the guard path.
static GuardTarget guard_target(const StateContext &ctx, const GuardPath &path)
{
    const point goal = ctx.own_goal;
    const float half = ctx.params.goalkeeper.guard_half_width;
    const float height = ctx.params.goalkeeper.guard_line_distance;
    if (!ctx.ball_visible)
        return {GuardSegment::FRONT, {goal.x, goal.y + height}};

    const MathVector ray(goal, ctx.ball);
    const float dx = ray.x_projection();
    const float dy = ray.y_projection();
    if (dy > 0 && fabs(dx) * height <= half * dy)
        return {GuardSegment::FRONT, {goal.x + dx * height / dy, goal.y + height}};

    const bool left = dx < 0;
    const point end = path.vertices[left ? 0 : 3];
    if (dy <= 0)
        return {left ? GuardSegment::LEFT : GuardSegment::RIGHT, end};

    const float outer = half + height * path.side_slope;
    const float y = constrain(outer * dy / (fabs(dx) + path.side_slope * dy), 0.0f, height);
    return {left ? GuardSegment::LEFT : GuardSegment::RIGHT,
            {end.x + (left ? 1.0f : -1.0f) * y * path.side_slope, goal.y + y}};
}

State *StateGoalkeeperReturn::update(StateContext &ctx, Command &cmd)
{
    if (!ctx.own_goal_known)
        return nullptr;

    const GuardPath path = guard_path(ctx);
    GuardTarget nearest{GuardSegment::FRONT, path.vertices[1]};
    float nearest_distance = INFINITY;
    for (uint8_t i = 0; i < 3; ++i)
    {
        const point start = path.vertices[i];
        const MathVector segment(start, path.vertices[i + 1]);
        const float length_squared = dot(segment, segment);
        const float t = length_squared > 0
                            ? constrain(dot(MathVector(start, ctx.coords), segment) / length_squared, 0.0f, 1.0f)
                            : 0.0f;
        const point projection = (segment * t).end();
        const MathVector offset(ctx.coords, projection);
        const float distance_squared = dot(offset, offset);
        if (distance_squared < nearest_distance)
        {
            nearest_distance = distance_squared;
            nearest = {static_cast<GuardSegment>(i), projection};
        }
    }

    const auto &params = ctx.params.goalkeeper;
    if (nearest_distance <= params.guard_corner_tolerance * params.guard_corner_tolerance)
        return guard_state(ctx, nearest.segment);

    move_to(ctx, cmd, nearest.position, params.return_to_guard, params.guard_corner_tolerance);
    return nullptr;
}

static State *guard(StateContext &ctx, Command &cmd, GuardSegment current, const DistanceSpeedControl &control)
{
    if (!ctx.own_goal_known)
        return &ctx.states->goalkeeper_return;
    if (ctx.ball_captured)
        return &ctx.states->goalkeeper_kick;

    const GuardPath path = guard_path(ctx);
    const GuardTarget target = guard_target(ctx, path);
    cmd.align_angle = ctx.ball_visible ? heading_to(ctx, ctx.cam.ball_angle) : 0;
    if (target.segment == current)
    {
        move_to(ctx, cmd, target.position, control);
        return nullptr;
    }

    // Advance one segment at a time. In particular, a -> c has to pass both A and C.
    const int from = static_cast<int>(current);
    const int to = static_cast<int>(target.segment);
    const bool rightward = from < to;
    const point corner = path.vertices[rightward ? from + 1 : from];
    const float tolerance = ctx.params.goalkeeper.guard_corner_tolerance;
    if (MathVector(ctx.coords, corner).length() <= tolerance)
        return guard_state(ctx, static_cast<GuardSegment>(from + (rightward ? 1 : -1)));

    move_to(ctx, cmd, corner, control, tolerance);
    return nullptr;
}

State *StateGoalkeeperGuardFront::update(StateContext &ctx, Command &cmd)
{
    return guard(ctx, cmd, GuardSegment::FRONT, ctx.params.goalkeeper.guard_front);
}

State *StateGoalkeeperGuardLeft::update(StateContext &ctx, Command &cmd)
{
    return guard(ctx, cmd, GuardSegment::LEFT, ctx.params.goalkeeper.guard_left);
}

State *StateGoalkeeperGuardRight::update(StateContext &ctx, Command &cmd)
{
    return guard(ctx, cmd, GuardSegment::RIGHT, ctx.params.goalkeeper.guard_right);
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

    cmd.align_angle = ctx.ball_visible ? heading_to(ctx, ctx.cam.ball_angle) : ctx.gyro.yaw;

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
