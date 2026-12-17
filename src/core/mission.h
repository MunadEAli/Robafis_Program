#pragma once
// MISSION: the robot's execution states (plan, "MISSION: execution states and match clock").
// Pure logic, no Arduino: tested on the PC by test/test_mission.
//
//   BOOT -> READY --START--> RUNNING --(done)--> END
//   any state --STOP--> ESTOP --(motors stopped)--> WAIT_RESUME --RESUME--> RECOVERY -> RUNNING
//   A STOP before START (or after END) resumes back to READY (or END): RESUME never starts a run.
//
// Commands allowed (others get NAK,<seq>,STATE):
//   START   READY only          CFG   READY only          RESUME   WAIT_RESUME only
//   STOP    any state, acted on even without a valid sequence number (safety first)
//   PING    any state (link supervision)

#include <stdint.h>
#include <string.h>
#include "core/protocol.h"

namespace mission {

enum class State : uint8_t { Boot, Ready, Running, Estop, WaitResume, Recovery, End };
enum class Mode : uint8_t { Autotest, Match };

inline const char* stateName(State s) {
    switch (s) {
        case State::Boot:       return "BOOT";
        case State::Ready:      return "READY";
        case State::Running:    return "RUNNING";
        case State::Estop:      return "ESTOP";
        case State::WaitResume: return "WAIT_RESUME";
        case State::Recovery:   return "RECOVERY";
        case State::End:        return "END";
    }
    return "?";
}

inline const char* modeName(Mode m) { return m == Mode::Match ? "MATCH" : "AUTOTEST"; }

// The answer to one command: ACK, or NAK with a short reason.
struct Reply {
    bool        ack;
    const char* reason;   // NAK only: STATE, SEQ, ARGS, UNKNOWN
};

class Mission {
public:
    State state() const { return state_; }
    Mode  mode() const { return mode_; }
    // true while the motors must not move (everything except RUNNING and RECOVERY)
    bool  safe() const { return state_ != State::Running && state_ != State::Recovery; }

    void bootDone() {
        if (state_ == State::Boot) state_ = State::Ready;
    }
    void motorsStopped() {                   // SAFETY reports the wheels and arm are still
        if (state_ == State::Estop) state_ = State::WaitResume;
    }
    void recoveryDone() {
        if (state_ == State::Recovery) state_ = State::Running;
    }
    void abandonRun() {                      // the stopped run cannot be continued: ready for a new one
        if (state_ == State::Recovery) state_ = State::Ready;
    }
    void newRun() {                          // the last run's result has been reported
        if (state_ == State::End) state_ = State::Ready;
    }
    void finished() {                        // the run is over (AUTOTEST_DONE or time limit)
        if (state_ == State::Running) state_ = State::End;
    }

    Reply onCommand(const proto::Command& c) {
        if (c.type == proto::Cmd::Stop) {    // before any other check: STOP always works
            stop();
            return {true, ""};
        }
        if (!c.hasSeq) return {false, "SEQ"};
        switch (c.type) {
            case proto::Cmd::Ping:
                return {true, ""};
            case proto::Cmd::Start:
                if (state_ != State::Ready) return {false, "STATE"};
                state_ = State::Running;
                return {true, ""};
            case proto::Cmd::Resume:
                if (state_ != State::WaitResume) return {false, "STATE"};
                state_ = (resumeTo_ == State::Running) ? State::Recovery : resumeTo_;
                return {true, ""};
            case proto::Cmd::Cfg:
                if (state_ != State::Ready) return {false, "STATE"};
                return configure(c.args) ? Reply{true, ""} : Reply{false, "ARGS"};
            default:
                return {false, "UNKNOWN"};
        }
    }

private:
    void stop() {
        if (state_ == State::Estop || state_ == State::WaitResume) return;   // already stopped
        resumeTo_ = (state_ == State::Running || state_ == State::Recovery) ? State::Running
                  : (state_ == State::End) ? State::End
                  : State::Ready;
        state_ = State::Estop;
    }

    // CFG,<seq>,<scenario>,<stability or ->,<length min>,<strategy>: only the scenario is used yet.
    bool configure(const char* args) {
        const char* comma = strchr(args, ',');
        const size_t n = comma ? static_cast<size_t>(comma - args) : strlen(args);
        if (proto::nameIs(args, n, "AUTOTEST")) { mode_ = Mode::Autotest; return true; }
        if (proto::nameIs(args, n, "MATCH"))    { mode_ = Mode::Match;    return true; }
        return false;
    }

    State state_    = State::Boot;
    State resumeTo_ = State::Ready;
    Mode  mode_     = Mode::Autotest;
};

}  // namespace mission
