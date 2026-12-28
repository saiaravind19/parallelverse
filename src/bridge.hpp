/**
 * @file bridge.hpp
 * @brief Bridge: the ZeroMQ connection to planners and other clients.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "mgr.hpp"

namespace sim2d {

/// One decoded command from the SUB socket. Which fields are set depends on `kind`.
struct Command {
    /// Which topic the command came from.
    enum Kind { Path, Spawn, Velocity, Answered };
    Kind kind = Path;        ///< topic the command came from
    uint32_t world = 0;      ///< world id (every kind)
    uint32_t robot = 0;      ///< robot id (Path, Velocity)
    std::vector<Vec2> pts;   ///< waypoints (Path), see turnTo() for turns
    float linear = 0;        ///< m/s (Velocity)
    float angular = 0;       ///< rad/s (Velocity)
    uint32_t count = 0;      ///< robots to place automatically (Spawn, when !hasPose)
    bool hasPose = false;    ///< Spawn: place one robot at (x, y, theta)
    float x = 0;             ///< Spawn pose x (m)
    float y = 0;             ///< Spawn pose y (m)
    float theta = 0;         ///< Spawn pose heading (rad)
    float radius = 0;        ///< Spawn radius (m); 0 = default
    float vmax = 0;          ///< Spawn top speed (m/s); 0 = default
    float amax = 0;          ///< Spawn acceleration limit (m/s^2); 0 = default
    float omegamax = 0;      ///< Spawn turn-rate limit (rad/s); 0 = default
    uint64_t seq = 0;        ///< Answered: step of the state whose commands are all sent
    bool speeds = false;     ///< Spawn: the robot starts in velocity mode
};

/**
 * @brief The three sockets and the protobuf messages (proto/sim2d_msgs.proto).
 *
 * - port 5555, PUB: topic `/world_<w>/state`
 * - port 5556, SUB: topics `/cmd_path`, `/cmd_vel`, `/cmd_spawn`, `/state_answered`
 * - port 5557, REP: ControlModeRequest -> ControlModeResponse
 *
 * It only translates messages. What a command does is decided in app.cpp.
 *
 * @see docs/communication.md
 */
class Bridge {
public:
    Bridge() = default;
    Bridge(const Bridge &) = delete;
    Bridge &operator=(const Bridge &) = delete;
    ~Bridge();

    /// Open the sockets. False if a port is taken.
    bool open();

    /**
     * @brief Read one command, if one is waiting (non-blocking).
     * @param[out] cmd decoded command
     * @return 0 if none was waiting, 1 if a command was read, -1 if a message
     *         arrived but could not be decoded (or its topic is unknown)
     */
    int poll(Command &cmd);

    /// Wait until a command is there, at most `ms` milliseconds.
    void waitForCommand(long ms);

    /**
     * @brief Publish one world's WorldState on `/world_<w>/state`.
     * @param mgr    manager to read robot states from
     * @param world  world id
     * @param robots number of robots in that world
     * @param wanted so many more were asked for in the window
     * @param step   step counter (header.seq); also gives stamp_ms = step * dt * 1000
     * @param dt     seconds per step
     */
    void publish(const Manager &mgr, uint32_t world, uint32_t robots, uint32_t wanted, uint64_t step, float dt);

    /**
     * @brief Answer one ControlModeRequest, if one is waiting.
     *
     * The world is found by name, or by id when no name is given. Always sends a
     * reply, including on errors, so the client's REQ socket never gets stuck.
     * The reply's `mode` is the robot's mode after the request.
     *
     * @param mgr   manager whose robots are read or changed
     * @param names world names, indexed by world id
     */
    void serveControlMode(Manager &mgr, const std::vector<std::string> &names);

private:
    void *context_ = nullptr;        ///< ZeroMQ context
    void *state_ = nullptr;          ///< PUB socket
    void *commands_ = nullptr;       ///< SUB socket
    void *service_ = nullptr;        ///< REP socket
    std::vector<uint8_t> stateBuf_;  ///< scratch buffer of publish(), reused between calls
};

}
