#pragma once

#include "management/state/state.h"
#include "utils/timer/timer.h"

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ------------------------------------------------------------ COMMON ------------------------------------------------------ //

class StateCalibrating : public State
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "Calibrating"; }
};

class StateIdle : public State
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "Idle"; }
};

class StateOutRecovery : public State
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "OutRecovery"; }
    void set_resume(State *state);

private:
    State *_resume = nullptr;
};

class StateForward : public State
{
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ----------------------------------------------------- FORWARD_DRIBBLER --------------------------------------------------- //

class StateForwardDribbler : public StateForward
{
    RoleKind role() const override { return RoleKind::FORWARD_DRIBBLER; }
};

class StateForwardDribblerSearch : public StateForwardDribbler
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardDribblerSearch"; }
};

class StateForwardDribblerApproach : public StateForwardDribbler
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardDribblerApproach"; }
};

class StateForwardDribblerCapture : public StateForwardDribbler
{
public:
    void enter(StateContext &ctx) override;
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardDribblerCapture"; }

private:
    Timer _timer;
    bool _holding = false; // the phototransistor sees the ball, _timer counts from that moment
};

class StateForwardDribblerDrive : public StateForwardDribbler
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardDribblerDrive"; }
};

class StateForwardDribblerKick : public StateForwardDribbler
{
public:
    void enter(StateContext &ctx) override;
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardDribblerKick"; }

private:
    Timer _timer;
    bool _fired;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ------------------------------------------------------ FORWARD_SIMPLE ---------------------------------------------------- //

class StateForwardSimple : public StateForward
{
    RoleKind role() const override { return RoleKind::FORWARD_SIMPLE; }
};

class StateForwardSimpleSearch : public StateForwardSimple
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardSimpleSearch"; }
};

class StateForwardSimpleApproach : public StateForwardSimple
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardSimpleApproach"; }
};

class StateForwardSimpleOrbit : public StateForwardSimple
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardSimpleOrbit"; }
};

class StateForwardSimpleCapture : public StateForwardSimple
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardSimpleCapture"; }
};

class StateForwardSimpleDrive : public StateForwardSimple
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardSimpleDrive"; }
};

class StateForwardSimpleKick : public StateForwardSimple
{
public:
    void enter(StateContext &ctx) override;
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "ForwardSimpleKick"; }

private:
    Timer _timer;
    bool _fired;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// ----------------------------------------------------------- GOALKEEPER ------------------------------------------------------ //

class StateGoalkeeper : public State
{
public:
    RoleKind role() const override { return RoleKind::GOALKEEPER; }
};

class StateGoalkeeperReturn : public StateGoalkeeper
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "GoalkeeperReturn"; }
};

// Common part of the guard states: drives to the guard point and stands still there
class StateGoalkeeperGuard : public StateGoalkeeper
{
public:
    void enter(StateContext &ctx) override { _started = false; }

protected:
    void _guard(StateContext &ctx, Command &cmd, point target, const DistanceSpeedControl &control);

private:
    bool _started = false; // false: the next point is taken as is, without smoothing
    bool _holding = false; // reached the point: don't move until it is guard_hold_distance away
    point _target;         // smoothed guard point
};

class StateGoalkeeperGuardFront : public StateGoalkeeperGuard
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "GoalkeeperGuardFront"; }
};

class StateGoalkeeperGuardLeft : public StateGoalkeeperGuard
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "GoalkeeperGuardLeft"; }
};

class StateGoalkeeperGuardRight : public StateGoalkeeperGuard
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "GoalkeeperGuardRight"; }
};

class StateGoalkeeperClear : public StateGoalkeeper
{
public:
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "GoalkeeperClear"; }
};

class StateGoalkeeperKick : public StateGoalkeeper
{
public:
    void enter(StateContext &ctx) override;
    State *update(StateContext &ctx, Command &cmd) override;
    const char *name() const override { return "GoalkeeperKick"; }

private:
    Timer _timer;
    bool _fired;
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// All states live here, so nothing is allocated at runtime
struct StateSet
{
    StateCalibrating calibrating;
    StateIdle idle;
    StateOutRecovery out_recovery;

    StateForwardDribblerSearch forward_dribbler_search;
    StateForwardDribblerApproach forward_dribbler_approach;
    StateForwardDribblerCapture forward_dribbler_capture;
    StateForwardDribblerDrive forward_dribbler_drive;
    StateForwardDribblerKick forward_dribbler_kick;

    StateForwardSimpleSearch forward_simple_search;
    StateForwardSimpleApproach forward_simple_approach;
    StateForwardSimpleCapture forward_simple_capture;
    StateForwardSimpleOrbit forward_simple_orbit;
    StateForwardSimpleDrive forward_simple_drive;
    StateForwardSimpleKick forward_simple_kick;

    StateGoalkeeperReturn goalkeeper_return;
    StateGoalkeeperGuardFront goalkeeper_guard_front;
    StateGoalkeeperGuardLeft goalkeeper_guard_left;
    StateGoalkeeperGuardRight goalkeeper_guard_right;
    StateGoalkeeperClear goalkeeper_clear;
    StateGoalkeeperKick goalkeeper_kick;
};
