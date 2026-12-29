/**
 * @file bridge.cpp
 * @brief Implementation of Bridge. Messages are encoded with nanopb.
 */
#include "bridge.hpp"

#include <cstdio>
#include <cstring>

#include <pb_decode.h>
#include <pb_encode.h>
#include <zmq.h>

#include "sim2d_msgs.pb.h"

namespace sim2d {

namespace {

/// Context passed to the nanopb callback that writes the robots of one world.
struct StateCtx {
    const Manager *mgr; ///< where states are read from
    uint32_t world;     ///< world id
    uint32_t robots;    ///< robots to write (ids 0..robots-1)
};

/// nanopb callback: write one `RobotState` submessage per robot in StateCtx.
bool encodeRobots(pb_ostream_t *stream, const pb_field_t *field, void *const *arg)
{
    const StateCtx *ctx = (const StateCtx *)*arg;
    for (uint32_t r = 0; r < ctx->robots; r++) {
        RobotState s = ctx->mgr->robotState(ctx->world, r);
        sim2d_msgs_RobotState rs = sim2d_msgs_RobotState_init_zero;
        rs.robot_id = r;
        rs.has_pose = true;
        rs.pose.x = s.x;
        rs.pose.y = s.y;
        rs.pose.theta = s.theta;
        rs.v = s.v;
        rs.stopped = s.stopped != 0;
        rs.hit_robot = s.hitRobot != 0;
        rs.finished = s.count > 0 && s.next >= s.count;
        rs.next_index = (uint32_t)s.next;
        rs.waypoint_count = (uint32_t)s.count;
        rs.control_mode = s.mode == kModeVelocity
            ? sim2d_msgs_ControlMode_CONTROL_MODE_VELOCITY
            : sim2d_msgs_ControlMode_CONTROL_MODE_WAYPOINT;
        if (!pb_encode_tag_for_field(stream, field)) return false;
        if (!pb_encode_submessage(stream, sim2d_msgs_RobotState_fields, &rs)) return false;
    }
    return true;
}

/// The waypoints read so far, and the last position. The same position again is a turn on the spot.
struct PathReader {
    std::vector<Vec2> *pts;
    Vec2 last;
};

/// nanopb callback: append each decoded Pose2D to the PathReader in `*arg`.
bool decodePose(pb_istream_t *stream, const pb_field_t *, void **arg)
{
    PathReader &path = *(PathReader *)*arg;
    sim2d_msgs_Pose2D p = sim2d_msgs_Pose2D_init_zero;
    if (!pb_decode(stream, sim2d_msgs_Pose2D_fields, &p)) return false;
    const bool again = !path.pts->empty() && p.x == path.last.x && p.y == path.last.y;
    path.last = Vec2 { p.x, p.y };
    path.pts->push_back(again ? turnTo(p.theta) : path.last);
    return true;
}

} // namespace

bool Bridge::open()
{
    context_ = zmq_ctx_new();
    state_ = zmq_socket(context_, ZMQ_PUB);
    commands_ = zmq_socket(context_, ZMQ_SUB);
    service_ = zmq_socket(context_, ZMQ_REP);
    if (zmq_bind(state_, "tcp://*:5555") != 0 || zmq_bind(commands_, "tcp://*:5556") != 0 ||
        zmq_bind(service_, "tcp://*:5557") != 0) {
        return false;
    }
    for (const char *topic : { "/cmd_path", "/cmd_spawn", "/cmd_vel", "/state_answered" }) {
        zmq_setsockopt(commands_, ZMQ_SUBSCRIBE, topic, std::strlen(topic));
    }
    return true;
}

Bridge::~Bridge()
{
    for (void *socket : { state_, commands_, service_ }) if (socket) zmq_close(socket);
    if (context_) zmq_ctx_term(context_);
}

void Bridge::publish(const Manager &mgr, uint32_t world, uint32_t robots, uint32_t wanted, uint64_t step, float dt)
{
    sim2d_msgs_WorldState ws = sim2d_msgs_WorldState_init_zero;
    ws.has_header = true;
    ws.header.seq = step;
    ws.header.stamp_ms = (uint64_t)(step * dt * 1000.0);
    std::snprintf(ws.header.frame_id, sizeof(ws.header.frame_id), "map");
    ws.world_id = world;
    ws.robots_wanted = wanted;
    StateCtx ctx { &mgr, world, robots };
    ws.robots.funcs.encode = encodeRobots;
    ws.robots.arg = &ctx;

    stateBuf_.resize(128 + (size_t)robots * 64);  // each robot encodes in under 64 bytes
    pb_ostream_t os = pb_ostream_from_buffer(stateBuf_.data(), stateBuf_.size());
    if (!pb_encode(&os, sim2d_msgs_WorldState_fields, &ws)) {
        fprintf(stderr, "could not encode WorldState: %s\n", PB_GET_ERROR(&os));
        return;
    }
    std::string topic = "/world_" + std::to_string(world) + "/state";
    zmq_send(state_, topic.data(), topic.size(), ZMQ_SNDMORE);
    zmq_send(state_, stateBuf_.data(), os.bytes_written, 0);
}

void Bridge::waitForCommand(long ms)
{
    zmq_pollitem_t item { commands_, 0, ZMQ_POLLIN, 0 };
    zmq_poll(&item, 1, ms);
}

int Bridge::poll(Command &cmd)
{
    char topic[64];
    int tn = zmq_recv(commands_, topic, sizeof(topic), ZMQ_DONTWAIT);
    if (tn < 0) return 0;
    static char buf[65536];
    int m = zmq_recv(commands_, buf, sizeof(buf), 0);
    if (m < 0 || m > (int)sizeof(buf) || tn > (int)sizeof(topic)) return -1;
    pb_istream_t is = pb_istream_from_buffer((const pb_byte_t *)buf, (size_t)m);

    if (tn == 9 && std::memcmp(topic, "/cmd_path", 9) == 0) {
        cmd.kind = Command::Path;
        cmd.pts.clear();
        sim2d_msgs_PathCommand pc = sim2d_msgs_PathCommand_init_zero;
        pc.path.poses.funcs.decode = decodePose;
        PathReader reader { &cmd.pts, {} };
        pc.path.poses.arg = &reader;
        if (!pb_decode(&is, sim2d_msgs_PathCommand_fields, &pc)) {
            fprintf(stderr, "ignored bad PathCommand: %s\n", PB_GET_ERROR(&is));
            return -1;
        }
        cmd.world = pc.world_id;
        cmd.robot = pc.robot_id;
        return 1;
    }
    if (tn == 8 && std::memcmp(topic, "/cmd_vel", 8) == 0) {
        cmd.kind = Command::Velocity;
        sim2d_msgs_VelocityCommand vc = sim2d_msgs_VelocityCommand_init_zero;
        if (!pb_decode(&is, sim2d_msgs_VelocityCommand_fields, &vc)) {
            fprintf(stderr, "ignored bad VelocityCommand: %s\n", PB_GET_ERROR(&is));
            return -1;
        }
        cmd.world = vc.world_id;
        cmd.robot = vc.robot_id;
        cmd.linear = vc.linear;
        cmd.angular = vc.angular;
        return 1;
    }
    if (tn == 15 && std::memcmp(topic, "/state_answered", 15) == 0) {
        cmd.kind = Command::Answered;
        sim2d_msgs_StateAnswered sa = sim2d_msgs_StateAnswered_init_zero;
        if (!pb_decode(&is, sim2d_msgs_StateAnswered_fields, &sa)) return -1;
        cmd.world = sa.world_id;
        cmd.seq = sa.seq;
        return 1;
    }
    if (tn == 10 && std::memcmp(topic, "/cmd_spawn", 10) == 0) {
        cmd.kind = Command::Spawn;
        sim2d_msgs_SpawnCommand sc = sim2d_msgs_SpawnCommand_init_zero;
        if (!pb_decode(&is, sim2d_msgs_SpawnCommand_fields, &sc)) {
            fprintf(stderr, "ignored bad SpawnCommand: %s\n", PB_GET_ERROR(&is));
            return -1;
        }
        cmd.world = sc.world_id;
        cmd.count = sc.count;
        cmd.hasPose = sc.has_pose;
        cmd.x = sc.pose.x;
        cmd.y = sc.pose.y;
        cmd.theta = sc.pose.theta;
        cmd.radius = sc.radius;
        cmd.vmax = sc.vmax;
        cmd.amax = sc.amax;
        cmd.omegamax = sc.omegamax;
        cmd.speeds = sc.control_mode == sim2d_msgs_ControlMode_CONTROL_MODE_VELOCITY;
        return 1;
    }
    return -1;
}

void Bridge::serveControlMode(Manager &mgr, const std::vector<std::string> &names)
{
    char buf[1024];
    int n = zmq_recv(service_, buf, sizeof(buf), ZMQ_DONTWAIT);
    if (n < 0) return;

    sim2d_msgs_ControlModeResponse resp = sim2d_msgs_ControlModeResponse_init_zero;
    resp.mode = sim2d_msgs_ControlMode_CONTROL_MODE_UNSPECIFIED;
    auto fail = [&](const char *why) {
        resp.success = false;
        std::snprintf(resp.message, sizeof(resp.message), "%s", why);
    };

    sim2d_msgs_ControlModeRequest req = sim2d_msgs_ControlModeRequest_init_zero;
    pb_istream_t is = pb_istream_from_buffer((const pb_byte_t *)buf,
                                             n <= (int)sizeof(buf) ? (size_t)n : 0);
    if (n > (int)sizeof(buf) || !pb_decode(&is, sim2d_msgs_ControlModeRequest_fields, &req)) {
        fail("could not read the request");
    } else {
        // World by name, or by id when no name is given.
        int world = -1;
        if (req.world_name[0]) {
            for (size_t i = 0; i < names.size(); i++) {
                if (names[i] == req.world_name) { world = (int)i; break; }
            }
        } else if (req.world_id < mgr.numWorlds()) {
            world = (int)req.world_id;
        }
        if (world < 0) {
            fail("no such world");
        } else {
            resp.world_id = (uint32_t)world;
            std::snprintf(resp.world_name, sizeof(resp.world_name), "%s",
                          names[(size_t)world].c_str());
            resp.robot_id = req.robot_id;
            int32_t cur = mgr.controlMode((uint32_t)world, req.robot_id);
            if (cur < 0) {
                fail("no such robot");
            } else {
                std::string err;
                bool ok = true;
                if (req.mode == sim2d_msgs_ControlMode_CONTROL_MODE_WAYPOINT) {
                    ok = mgr.setControlMode((uint32_t)world, req.robot_id, kModeWaypoint, err);
                } else if (req.mode == sim2d_msgs_ControlMode_CONTROL_MODE_VELOCITY) {
                    ok = mgr.setControlMode((uint32_t)world, req.robot_id, kModeVelocity, err);
                }
                cur = mgr.controlMode((uint32_t)world, req.robot_id);
                if (ok) {
                    resp.success = true;
                    std::snprintf(resp.message, sizeof(resp.message), "%s",
                        req.mode == sim2d_msgs_ControlMode_CONTROL_MODE_UNSPECIFIED
                            ? "current mode" : "mode is now set");
                } else {
                    fail(err.c_str());
                }
            }
            if (cur >= 0) {
                resp.mode = cur == kModeVelocity
                    ? sim2d_msgs_ControlMode_CONTROL_MODE_VELOCITY
                    : sim2d_msgs_ControlMode_CONTROL_MODE_WAYPOINT;
            }
        }
    }

    uint8_t out[512];
    pb_ostream_t os = pb_ostream_from_buffer(out, sizeof(out));
    if (!pb_encode(&os, sim2d_msgs_ControlModeResponse_fields, &resp)) {
        fprintf(stderr, "could not encode ControlModeResponse\n");
        zmq_send(service_, "", 0, 0);  // keep the REQ/REP pair in step
        return;
    }
    zmq_send(service_, out, os.bytes_written, 0);
}

}
