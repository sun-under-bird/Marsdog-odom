#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <ignition/gazebo/Joint.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/plugin/Register.hh>

namespace marsdog {

namespace ig = ignition::gazebo;
constexpr std::size_t MotorCount = 14;

class GazeboController : public ig::System,
                         public ig::ISystemConfigure,
                         public ig::ISystemPreUpdate,
                         public ig::ISystemPostUpdate
{
public:
    ~GazeboController() override
    {
        if (socket_ >= 0)
            close(socket_);
    }

    void Configure(const ig::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   ig::EntityComponentManager &ecm, ig::EventManager &) override
    {
        ig::Model model(entity);
        base_ = ig::Link(model.LinkByName(ecm, "base_link"));
        imu_ = ig::Link(model.LinkByName(ecm, "imu_link"));
        if (!base_.Valid(ecm) || !imu_.Valid(ecm)) {
            std::cerr << "Marsdog: missing base_link or imu_link\n";
            return;
        }
        base_.EnableVelocityChecks(ecm);
        imu_.EnableVelocityChecks(ecm);
        sample_period_ = std::chrono::round<std::chrono::nanoseconds>(
            std::chrono::duration<double>(sdf->Get<double>("sample_period_s")));
        next_sample_ = sample_period_;
        socket_path_ = sdf->Get<std::string>("policy_socket");
        policy_period_ = std::chrono::round<std::chrono::nanoseconds>(
            std::chrono::duration<double>(sdf->Get<double>("policy_period_s")));

        auto config = sdf->FindElement("motor");
        for (auto &motor : motors_) {
            if (!config) {
                std::cerr << "Marsdog: expected 14 configured motors\n";
                return;
            }
            const auto name = config->Get<std::string>("name");
            motor.joint = ig::Joint(model.JointByName(ecm, name));
            if (!motor.joint.Valid(ecm)) {
                std::cerr << "Marsdog: missing joint " << name << '\n';
                return;
            }
            motor.initial = config->Get<double>("initial");
            motor.target = motor.initial;
            motor.kp = config->Get<double>("kp");
            motor.kd = config->Get<double>("kd");
            motor.effort = config->Get<double>("effort");
            motor.joint.EnablePositionCheck(ecm);
            motor.joint.EnableVelocityCheck(ecm);
            config = config->GetNextElement("motor");
        }
        ready_ = true;
    }

    void PreUpdate(const ig::UpdateInfo &info, ig::EntityComponentManager &ecm) override
    {
        if (!ready_ || info.paused)
            return;
        if (!initialized_) {
            for (auto &motor : motors_) {
                motor.joint.ResetPosition(ecm, {motor.initial});
                motor.joint.ResetVelocity(ecm, {0.0});
            }
            initialized_ = true;
            return;
        }

        std::array<double, MotorCount> positions{}, velocities{};
        if (!ReadJoints(ecm, positions, velocities))
            return;
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            auto &motor = motors_[i];
            const auto effort = motor.kp * (motor.target - positions[i]) - motor.kd * velocities[i];
            motor.applied_effort = std::clamp(effort, -motor.effort, motor.effort);
            motor.joint.SetForce(ecm, {motor.applied_effort});
        }
    }

    void PostUpdate(const ig::UpdateInfo &info, const ig::EntityComponentManager &ecm) override
    {
        if (!ready_ || info.paused || info.simTime < next_sample_)
            return;
        const auto pose = base_.WorldPose(ecm);
        const auto angular_velocity = base_.WorldAngularVelocity(ecm);
        const auto linear_velocity = base_.WorldLinearVelocity(ecm);
        const auto imu_velocity = imu_.WorldLinearVelocity(ecm);
        std::array<double, MotorCount> positions{}, velocities{};
        const bool have_joints = ReadJoints(ecm, positions, velocities);
        if (!pose || !angular_velocity || !linear_velocity || !imu_velocity || !have_joints) {
            if (info.iterations == 20)
                std::cerr << "Marsdog sensor state not ready: pose=" << pose.has_value()
                          << " gyro=" << angular_velocity.has_value() << " velocity=" << linear_velocity.has_value()
                          << " imu velocity=" << imu_velocity.has_value() << " joints=" << have_joints << '\n';
            return;
        }

        const auto &q = pose->Rot();
        const auto gyro = q.RotateVectorReverse(*angular_velocity);
        const auto velocity = q.RotateVectorReverse(*linear_velocity);
        // Estimate the accelerometer response over the actual sample interval
        // at the IMU origin. Its axes are aligned with base_link.
        const double elapsed = std::chrono::duration<double>(info.simTime - previous_sample_).count();
        const auto acceleration = (*imu_velocity - previous_imu_velocity_) / elapsed;
        const auto specific_force = q.RotateVectorReverse(acceleration + ignition::math::Vector3d(0, 0, 9.81));
        previous_imu_velocity_ = *imu_velocity;
        previous_sample_ = info.simTime;
        const bool policy_due = info.simTime >= next_policy_step_;
        // All fields describe the just-completed physics step. The torque is
        // the saturated effort passed to SetForce, not a constraint reaction.
        std::array<double, 18 + MotorCount * 3> state{
            std::chrono::duration<double>(info.simTime).count(),
            pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z(),
            q.W(), q.X(), q.Y(), q.Z(), gyro.X(), gyro.Y(), gyro.Z(),
            specific_force.X(), specific_force.Y(), specific_force.Z(),
            velocity.X(), velocity.Y(), velocity.Z(), policy_due ? 1.0 : 0.0
        };
        std::copy(positions.begin(), positions.end(), state.begin() + 18);
        std::copy(velocities.begin(), velocities.end(), state.begin() + 18 + MotorCount);
        for (std::size_t i = 0; i < motors_.size(); ++i)
            state[18 + 2 * MotorCount + i] = motors_[i].applied_effort;

        std::array<double, MotorCount> targets{};
        if ((socket_ < 0 && !Connect()) ||
            !Send(state.data(), sizeof(state)) || !Receive(targets.data(), sizeof(targets)) ||
            !std::all_of(targets.begin(), targets.end(), [](double x) { return std::isfinite(x); })) {
            std::cerr << "Marsdog: policy exchange failed\n";
            ready_ = false;
            if (socket_ >= 0)
                close(socket_);
            socket_ = -1;
            return;
        }
        next_sample_ = info.simTime + sample_period_;
        if (policy_due) {
            for (std::size_t i = 0; i < motors_.size(); ++i)
                motors_[i].target = targets[i];
            next_policy_step_ = info.simTime + policy_period_;
        }
    }

private:
    struct Motor {
        ig::Joint joint{ig::kNullEntity};
        double initial{}, target{}, kp{}, kd{}, effort{}, applied_effort{};
    };

    bool ReadJoints(const ig::EntityComponentManager &ecm,
                    std::array<double, MotorCount> &positions,
                    std::array<double, MotorCount> &velocities) const
    {
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            const auto position = motors_[i].joint.Position(ecm);
            const auto velocity = motors_[i].joint.Velocity(ecm);
            if (!position || position->empty() || !velocity || velocity->empty())
                return false;
            positions[i] = position->front();
            velocities[i] = velocity->front();
        }
        return true;
    }

    bool Connect()
    {
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        if (socket_path_.size() >= sizeof(address.sun_path))
            return false;
        std::memcpy(address.sun_path, socket_path_.c_str(), socket_path_.size() + 1);
        socket_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (socket_ < 0)
            return false;
        const timeval timeout{5, 0};
        setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(socket_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        return connect(socket_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) == 0;
    }

    bool Send(const double *data, std::size_t remaining) const
    {
        const auto *buffer = reinterpret_cast<const char *>(data);
        while (remaining > 0) {
            const auto sent = send(socket_, buffer, remaining, MSG_NOSIGNAL);
            if (sent < 0 && errno == EINTR)
                continue;
            if (sent <= 0)
                return false;
            buffer += sent;
            remaining -= sent;
        }
        return true;
    }

    bool Receive(double *data, std::size_t remaining) const
    {
        auto *buffer = reinterpret_cast<char *>(data);
        while (remaining > 0) {
            const auto received = recv(socket_, buffer, remaining, 0);
            if (received < 0 && errno == EINTR)
                continue;
            if (received <= 0)
                return false;
            buffer += received;
            remaining -= received;
        }
        return true;
    }

    std::array<Motor, MotorCount> motors_{};
    ig::Link base_{ig::kNullEntity}, imu_{ig::kNullEntity};
    std::string socket_path_;
    std::chrono::steady_clock::duration policy_period_{}, next_policy_step_{};
    std::chrono::steady_clock::duration sample_period_{}, next_sample_{}, previous_sample_{};
    ignition::math::Vector3d previous_imu_velocity_{};
    int socket_{-1};
    bool ready_{false};
    bool initialized_{false};
};

}  // namespace marsdog

IGNITION_ADD_PLUGIN(marsdog::GazeboController, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPreUpdate,
                    ignition::gazebo::ISystemPostUpdate)
