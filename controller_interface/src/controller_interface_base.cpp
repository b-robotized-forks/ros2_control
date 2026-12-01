// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "controller_interface/controller_interface_base.hpp"

#include <fmt/format.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/introspection.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/utilities.hpp"
#include "realtime_tools/async_function_handler.hpp"

namespace controller_interface
{
struct ControllerInterfaceBase::ControllerInterfaceBaseImpl
{
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::unique_ptr<realtime_tools::AsyncFunctionHandler<return_type>> async_handler_;
  bool is_async_ = false;
  controller_interface::ControllerInterfaceParams ctrl_itf_params_;
  std::atomic_bool skip_async_triggers_ = false;
  ControllerUpdateStats trigger_stats_;
  mutable std::atomic<uint8_t> lifecycle_id_ = lifecycle_msgs::msg::State::PRIMARY_STATE_UNKNOWN;
  std::string hardware_name_to_sync_ = "";
  std::shared_ptr<realtime_tools::SyncSignal> hardware_sync_signal_;
  uint64_t sync_triggers_ = 0;
  double sync_latency_us_ = 0.0;
  // time of the last update() of a self-paced controller
  rclcpp::Time last_sync_update_time_ = rclcpp::Time(0, 0, RCL_CLOCK_UNINITIALIZED);
  // DETACHED and SELF_PACED controllers run update() in an own loop of the async thread
  bool has_own_update_loop_ = false;
  // true while the own loop is in update()
  std::atomic_bool loop_update_in_progress_ = false;
  // Statistics of the update() calls of the own loop. The async thread writes them, the
  // controller manager thread reads them in trigger_update().
  std::atomic<int64_t> loop_update_execution_time_ns_ = 0;
  std::atomic<int64_t> loop_update_period_ns_ = 0;
  std::atomic<uint64_t> loop_update_count_ = 0;
  // last loop_update_count_ that trigger_update() reported
  uint64_t reported_loop_update_count_ = 0;
  // number of waits for the hardware that timed out
  uint64_t sync_timeouts_ = 0;

  /// Call update() and store its execution time and period. A period of zero is not reported.
  return_type measured_loop_update(
    ControllerInterfaceBase & controller, const rclcpp::Time & time,
    const rclcpp::Duration & period, bool has_period)
  {
    const auto start_time = std::chrono::steady_clock::now();
    const auto result = controller.update(time, period);
    loop_update_execution_time_ns_.store(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - start_time)
        .count(),
      std::memory_order_relaxed);
    loop_update_period_ns_.store(has_period ? period.nanoseconds() : 0, std::memory_order_relaxed);
    loop_update_count_.fetch_add(1, std::memory_order_release);
    return result;
  }
};

namespace
{
/// Set a flag for the lifetime of the object (also when an exception is thrown).
class ScopedFlag
{
public:
  explicit ScopedFlag(std::atomic_bool & flag) : flag_(flag) { flag_.store(true); }
  ~ScopedFlag() { flag_.store(false); }
  ScopedFlag(const ScopedFlag &) = delete;
  ScopedFlag & operator=(const ScopedFlag &) = delete;

private:
  std::atomic_bool & flag_;
};
}  // namespace

ControllerInterfaceBase::ControllerInterfaceBase()
: impl_(std::make_unique<ControllerInterfaceBaseImpl>())
{
}

ControllerInterfaceBase::~ControllerInterfaceBase()
{
  // check if node is initialized and we still have a valid context
  if (
    impl_->node_.get() &&
    get_lifecycle_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED &&
    rclcpp::ok())
  {
    RCLCPP_DEBUG(
      get_node()->get_logger(),
      "Calling shutdown transition of controller node '%s' due to destruction.",
      get_node()->get_name());
    impl_->node_->shutdown();
  }
}

return_type ControllerInterfaceBase::init(
  const std::string & controller_name, const std::string & urdf, unsigned int cm_update_rate,
  const std::string & node_namespace, const rclcpp::NodeOptions & node_options)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = controller_name;
  params.robot_description = urdf;
  params.update_rate = cm_update_rate;
  params.controller_manager_update_rate = cm_update_rate;
  params.node_namespace = node_namespace;
  params.node_options = node_options;

  return init(params);
}

return_type ControllerInterfaceBase::init(
  const controller_interface::ControllerInterfaceParams & params)
{
  impl_->ctrl_itf_params_ = params;
  impl_->node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    params.controller_name, params.node_namespace, params.node_options,
    false);  // disable LifecycleNode service interfaces
  impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);

  if (params.controller_manager_update_rate == 0 && params.update_rate != 0)
  {
    RCLCPP_WARN(
      impl_->node_->get_logger(), "%s",
      fmt::format(
        "The 'controller_manager_update_rate' variable of the ControllerInterfaceParams is unset "
        "or set to 0 Hz while the 'update_rate' variable is set to a non-zero value of '{} Hz'. "
        "Using the controller's update rate as the controller manager update rate. Please fix in "
        "the tests by initializing the 'controller_manager_update_rate' instead of the "
        "'update_rate' variable within the ControllerInterfaceParams struct",
        params.update_rate)
        .c_str());
    impl_->ctrl_itf_params_.controller_manager_update_rate = params.update_rate;
  }

  try
  {
    // no rclcpp::ParameterValue unsigned int specialization
    auto_declare<int>("update_rate", static_cast<int>(params.controller_manager_update_rate));
    auto_declare<bool>("is_async", false);
    auto_declare<int>("thread_priority", -100);

    auto_declare<int>("async_parameters.thread_priority", 50);
    auto_declare<std::string>("async_parameters.scheduling_policy", "synchronized");
    auto_declare<std::vector<int64_t>>("async_parameters.cpu_affinity", std::vector<int64_t>());
    auto_declare<int>("async_parameters.execution_rate", impl_->ctrl_itf_params_.update_rate);
    auto_declare<bool>("async_parameters.wait_until_initial_trigger", true);
    auto_declare<bool>("async_parameters.print_warnings", true);
    auto_declare<std::string>("async_parameters.sync_to_hardware", "");
    // deprecated name of async_parameters.sync_to_hardware
    auto_declare<std::string>("async_parameters.slave_to_hardware", "");
    auto_declare<std::string>("async_parameters.thread_name", "");

    impl_->hardware_name_to_sync_ =
      get_node()->get_parameter("async_parameters.sync_to_hardware").as_string();
    const std::string deprecated_hardware_name_to_sync =
      get_node()->get_parameter("async_parameters.slave_to_hardware").as_string();
    if (!deprecated_hardware_name_to_sync.empty())
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "The parameter 'async_parameters.slave_to_hardware' is deprecated and will be removed. "
        "Use 'async_parameters.sync_to_hardware'.");
      if (impl_->hardware_name_to_sync_.empty())
      {
        impl_->hardware_name_to_sync_ = deprecated_hardware_name_to_sync;
      }
    }
    impl_->is_async_ = get_node()->get_parameter("is_async").as_bool();
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return return_type::ERROR;
  }

  impl_->node_->register_on_configure(
    [this](const rclcpp_lifecycle::State & previous_state) -> CallbackReturn
    {
      impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);
      return on_configure(previous_state);
    });

  impl_->node_->register_on_cleanup(
    [this](const rclcpp_lifecycle::State & previous_state) -> CallbackReturn
    {
      // make sure introspection is disabled on controller cleanup as users may manually enable
      // it in `on_configure` and `on_deactivate` - see the docs for details
      enable_introspection(false);
      this->stop_async_handler_thread();
      impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);
      return on_cleanup(previous_state);
    });

  impl_->node_->register_on_activate(
    [this](const rclcpp_lifecycle::State & previous_state) -> CallbackReturn
    {
      impl_->skip_async_triggers_.store(false, std::memory_order_release);
      enable_introspection(true);

      if (is_async() && impl_->async_handler_ && impl_->async_handler_->is_running())
      {
        // This is needed if it is disabled due to a thrown exception in the async callback thread
        impl_->async_handler_->reset_variables();

        // Register the controller so hardware write waits on read to complete
        if (this->is_self_paced())
        {
          impl_->hardware_sync_signal_->register_controller();
        }
      }
      impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);
      return on_activate(previous_state);
    });

  impl_->node_->register_on_deactivate(
    [this](const rclcpp_lifecycle::State & previous_state) -> CallbackReturn
    {
      enable_introspection(false);
      impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);

      if (this->is_self_paced())
      {
        impl_->hardware_sync_signal_->unregister_controller();
      }
      return on_deactivate(previous_state);
    });

  impl_->node_->register_on_shutdown(
    [this](const rclcpp_lifecycle::State & previous_state) -> CallbackReturn
    {
      this->stop_async_handler_thread();
      impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);
      auto transition_state_status = on_shutdown(previous_state);
      this->release_interfaces();
      return transition_state_status;
    });

  impl_->node_->register_on_error(
    [this](const rclcpp_lifecycle::State & previous_state) -> CallbackReturn
    {
      this->stop_async_handler_thread();
      impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);
      auto transition_state_status = on_error(previous_state);
      this->release_interfaces();
      return transition_state_status;
    });

  switch (on_init())
  {
    case LifecycleNodeInterface::CallbackReturn::SUCCESS:
      break;
    case LifecycleNodeInterface::CallbackReturn::ERROR:
    case LifecycleNodeInterface::CallbackReturn::FAILURE:
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Calling shutdown transition of controller node '%s' due to init failure.",
        get_node()->get_name());
      impl_->node_->shutdown();
      return return_type::ERROR;
  }

  return return_type::OK;
}

const rclcpp_lifecycle::State & ControllerInterfaceBase::configure()
{
  impl_->lifecycle_id_.store(this->get_lifecycle_state().id(), std::memory_order_release);
  auto & params = impl_->ctrl_itf_params_;
  // TODO(destogl): this should actually happen in "on_configure" but I am not sure how to get
  // overrides correctly in combination with std::bind. The goal is to have the following calls:
  // 1. CM: controller.get_node()->configure()
  // 2. LifecycleNode: ControllerInterfaceBase::on_configure()
  // 3. ControllerInterfaceBase: <controller>::on_configure()
  // Then we don't need to do state-machine related checks.
  //
  // Other solution is to add check into the LifecycleNode if a transition is valid to trigger
  if (get_lifecycle_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
  {
    const auto update_rate = get_node()->get_parameter("update_rate").as_int();
    if (update_rate < 0)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Update rate cannot be a negative value!");
      return get_lifecycle_state();
    }
    if (params.update_rate != 0u && update_rate > params.update_rate)
    {
      RCLCPP_WARN(
        get_node()->get_logger(), "%s",
        fmt::format(
          "The update rate of the controller : '{} Hz' cannot be higher than the update rate of "
          "the controller manager : '{} Hz'. Setting it to the update rate of the controller "
          "manager.",
          update_rate, params.update_rate)
          .c_str());
    }
    else
    {
      if (update_rate > 0 && params.controller_manager_update_rate > 0)
      {
        // Calculate the update rate corresponding the periodicity of the controller manager
        const bool is_frequency_achievable =
          (params.controller_manager_update_rate % static_cast<unsigned int>(update_rate)) == 0;
        const unsigned int ticks_per_controller_per_second = static_cast<unsigned int>(std::round(
          static_cast<double>(params.controller_manager_update_rate) /
          static_cast<double>(update_rate)));
        const unsigned int achievable_hz =
          is_frequency_achievable
            ? static_cast<unsigned int>(update_rate)
            : params.controller_manager_update_rate / ticks_per_controller_per_second;

        RCLCPP_WARN_EXPRESSION(
          get_node()->get_logger(), !is_frequency_achievable, "%s",
          fmt::format(
            "The requested update rate of '{}' Hz is not achievable with the controller manager "
            "update rate of '{}' Hz. Setting it to the closest achievable frequency '{}' Hz.",
            update_rate, params.controller_manager_update_rate, achievable_hz)
            .c_str());
        params.update_rate = achievable_hz;
      }
    }
  }
  if (impl_->is_async_)
  {
    realtime_tools::AsyncFunctionHandlerParams async_params;
    async_params.clock = impl_->ctrl_itf_params_.clock;
    async_params.thread_priority = 50;  // default value
    const int thread_priority_param =
      static_cast<int>(get_node()->get_parameter("thread_priority").as_int());
    if (thread_priority_param >= 0 && thread_priority_param <= 99)
    {
      async_params.thread_priority = thread_priority_param;
      RCLCPP_WARN(
        get_node()->get_logger(),
        "The parsed 'thread_priority' parameter will be deprecated and not be functional from "
        "ROS 2 Lyrical Luth release. Please use the 'async_parameters.thread_priority' parameter "
        "instead.");
    }
    async_params.initialize(impl_->node_, "async_parameters.");

    if (async_params.thread_name.empty())
    {
      async_params.thread_name = get_node()->get_name();
    }
    async_params.allow_non_realtime_cores = params.allow_non_realtime_cores;

    if (async_params.scheduling_policy == realtime_tools::AsyncSchedulingPolicy::DETACHED)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "The controllers are not supported to run asynchronously in detached mode!");
      return get_node()->get_current_state();
    }
    RCLCPP_INFO(
      get_node()->get_logger(), "Starting async handler with scheduler priority: %d",
      async_params.thread_priority);
    impl_->async_handler_ = std::make_unique<realtime_tools::AsyncFunctionHandler<return_type>>();
    impl_->has_own_update_loop_ =
      async_params.scheduling_policy == realtime_tools::AsyncSchedulingPolicy::SELF_PACED ||
      async_params.scheduling_policy == realtime_tools::AsyncSchedulingPolicy::DETACHED;

    try
    {
      if (async_params.scheduling_policy == realtime_tools::AsyncSchedulingPolicy::SELF_PACED)
      {
        // TODO: (nb) do we parametrize this 0.9?
        std::chrono::nanoseconds sync_signal_timeout =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(0.9 / get_update_rate()));

        impl_->async_handler_->init(
          [this, sync_signal_timeout](const rclcpp::Time & time, const rclcpp::Duration & period)
          {
            if (impl_->hardware_sync_signal_)
            {
              auto cycle_count =
                impl_->hardware_sync_signal_->wait_for_signal_read_finished(sync_signal_timeout);

              if (!cycle_count.has_value())
              {
                // timeout! return and allow for cleanup
                impl_->sync_timeouts_++;
                return return_type::OK;
              }

              // Update introspection variables.
              auto now = std::chrono::steady_clock::now().time_since_epoch().count();
              auto last_signal_time =
                impl_->hardware_sync_signal_->get_last_signal_read_finished_time();
              impl_->sync_triggers_ = static_cast<int64_t>(cycle_count.value());
              impl_->sync_latency_us_ =
                static_cast<double>(now - static_cast<int64_t>(last_signal_time)) / 1000.0;
            }

            // The loop of the async thread runs also when the controller is not active. Do not call
            // update() then: on_activate() and on_deactivate() change the interfaces.
            ScopedFlag update_in_progress(impl_->loop_update_in_progress_);
            if (!is_async_update_allowed())
            {
              if (impl_->hardware_sync_signal_)
              {
                impl_->hardware_sync_signal_->signal_update_finished();
              }
              return return_type::OK;
            }

            // The async handler takes time and period before the wait for the hardware. A wait that
            // times out loses its period. Take time and period after the wait.
            rclcpp::Time update_time = time;
            rclcpp::Duration update_period = period;
            bool has_period = true;
            if (impl_->hardware_sync_signal_)
            {
              update_time = impl_->ctrl_itf_params_.clock->now();
              has_period =
                impl_->last_sync_update_time_.get_clock_type() == update_time.get_clock_type();
              if (has_period)
              {
                update_period = update_time - impl_->last_sync_update_time_;
              }
              impl_->last_sync_update_time_ = update_time;
            }

            // call signal_update_finished() even if update() throws.
            try
            {
              auto result =
                impl_->measured_loop_update(*this, update_time, update_period, has_period);
              if (impl_->hardware_sync_signal_)
              {
                impl_->hardware_sync_signal_->signal_update_finished();
              }
              return result;
            }
            catch (...)
            {
              if (impl_->hardware_sync_signal_)
              {
                impl_->hardware_sync_signal_->signal_update_finished();
              }
              throw;
            }
          },
          async_params);

        REGISTER_ROS2_CONTROL_INTROSPECTION("sync_triggers", &impl_->sync_triggers_);
        REGISTER_ROS2_CONTROL_INTROSPECTION("sync_latency_us", &impl_->sync_latency_us_);
        REGISTER_ROS2_CONTROL_INTROSPECTION("sync_timeouts", &impl_->sync_timeouts_);
      }
      else
      {
        impl_->async_handler_->init(
          [this](const rclcpp::Time & time, const rclcpp::Duration & period)
          {
            // The DETACHED loop runs also when the controller is not active.
            ScopedFlag update_in_progress(impl_->loop_update_in_progress_);
            if (!is_async_update_allowed())
            {
              return return_type::OK;
            }
            return impl_->measured_loop_update(*this, time, period, true);
          },
          async_params);
      }
    }
    catch (const std::runtime_error & e)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
      impl_->async_handler_.reset();
      return get_node()->get_current_state();
    }
    impl_->async_handler_->start_thread();
  }

  REGISTER_ROS2_CONTROL_INTROSPECTION("total_triggers", &impl_->trigger_stats_.total_triggers);
  REGISTER_ROS2_CONTROL_INTROSPECTION("failed_triggers", &impl_->trigger_stats_.failed_triggers);
  impl_->trigger_stats_.reset();

  const auto & return_value = get_node()->configure();
  impl_->lifecycle_id_.store(return_value.id(), std::memory_order_release);
  return return_value;
}

void ControllerInterfaceBase::assign_interfaces(
  std::vector<hardware_interface::LoanedCommandInterface> && command_interfaces,
  std::vector<hardware_interface::LoanedStateInterface> && state_interfaces)
{
  command_interfaces_ = std::forward<decltype(command_interfaces)>(command_interfaces);
  state_interfaces_ = std::forward<decltype(state_interfaces)>(state_interfaces);
}

void ControllerInterfaceBase::release_interfaces()
{
  command_interfaces_.clear();
  state_interfaces_.clear();
}

const rclcpp_lifecycle::State & ControllerInterfaceBase::get_lifecycle_state() const
{
  if (!impl_->node_.get())
  {
    throw std::runtime_error("Lifecycle node hasn't been initialized yet!");
  }
  return impl_->node_->get_current_state();
}

uint8_t ControllerInterfaceBase::get_lifecycle_id() const
{
  const auto id = impl_->lifecycle_id_.load(std::memory_order_acquire);
  if (
    id == lifecycle_msgs::msg::State::TRANSITION_STATE_ACTIVATING ||
    id == lifecycle_msgs::msg::State::TRANSITION_STATE_DEACTIVATING ||
    id == lifecycle_msgs::msg::State::TRANSITION_STATE_CLEANINGUP ||
    id == lifecycle_msgs::msg::State::TRANSITION_STATE_CONFIGURING ||
    id == lifecycle_msgs::msg::State::TRANSITION_STATE_SHUTTINGDOWN ||
    id == lifecycle_msgs::msg::State::TRANSITION_STATE_ERRORPROCESSING)
  {
    const auto new_id = this->get_lifecycle_state().id();
    impl_->lifecycle_id_.store(new_id, std::memory_order_release);
    return new_id;
  }
  return id;
}

ControllerUpdateStatus ControllerInterfaceBase::trigger_update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  ControllerUpdateStatus status;
  impl_->trigger_stats_.total_triggers++;
  if (is_async())
  {
    if (impl_->skip_async_triggers_.load())
    {
      // Skip further async triggers if the controller is being deactivated
      status.successful = false;
      status.result = return_type::OK;
      return status;
    }
    const rclcpp::Time last_trigger_time = impl_->async_handler_->get_current_callback_time();
    const auto result = impl_->async_handler_->trigger_async_callback(time, period);
    if (!result.first)
    {
      impl_->trigger_stats_.failed_triggers++;
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 20000,
        "The controller missed %u update cycles out of %u total triggers.",
        impl_->trigger_stats_.failed_triggers, impl_->trigger_stats_.total_triggers);
    }
    status.successful = result.first;
    status.result = result.second;
    if (impl_->has_own_update_loop_)
    {
      // The callback of the own loop includes the wait for the hardware. Report only the update()
      // calls, and each of them only once.
      const auto update_count = impl_->loop_update_count_.load(std::memory_order_acquire);
      if (update_count != impl_->reported_loop_update_count_)
      {
        impl_->reported_loop_update_count_ = update_count;
        status.execution_time = std::chrono::nanoseconds(
          impl_->loop_update_execution_time_ns_.load(std::memory_order_relaxed));
        const int64_t period_ns = impl_->loop_update_period_ns_.load(std::memory_order_relaxed);
        if (period_ns > 0)
        {
          status.period = rclcpp::Duration(std::chrono::nanoseconds(period_ns));
        }
      }
    }
    else
    {
      const auto execution_time = impl_->async_handler_->get_last_execution_time();
      if (execution_time.count() > 0)
      {
        status.execution_time = execution_time;
      }
      if (last_trigger_time.get_clock_type() != RCL_CLOCK_UNINITIALIZED)
      {
        status.period = impl_->async_handler_->get_current_callback_period();
      }
    }
  }
  else
  {
    const auto start_time = std::chrono::steady_clock::now();
    status.successful = true;
    status.result = update(time, period);
    status.execution_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now() - start_time);
    status.period = period;
  }
  return status;
}

std::shared_ptr<rclcpp_lifecycle::LifecycleNode> ControllerInterfaceBase::get_node()
{
  if (!impl_->node_.get())
  {
    throw std::runtime_error("Lifecycle node hasn't been initialized yet!");
  }
  return impl_->node_;
}

std::shared_ptr<const rclcpp_lifecycle::LifecycleNode> ControllerInterfaceBase::get_node() const
{
  if (!impl_->node_.get())
  {
    throw std::runtime_error("Lifecycle node hasn't been initialized yet!");
  }
  return impl_->node_;
}

unsigned int ControllerInterfaceBase::get_update_rate() const
{
  return impl_->ctrl_itf_params_.update_rate;
}

bool ControllerInterfaceBase::is_async() const { return impl_->is_async_; }

const std::string & ControllerInterfaceBase::get_robot_description() const
{
  return impl_->ctrl_itf_params_.robot_description;
}

const std::string ControllerInterfaceBase::get_hardware_name_to_sync() const
{
  return impl_->hardware_name_to_sync_;
}

const std::unordered_map<std::string, joint_limits::JointLimits> &
ControllerInterfaceBase::get_hard_joint_limits() const
{
  return impl_->ctrl_itf_params_.hard_joint_limits;
}

const std::unordered_map<std::string, joint_limits::SoftJointLimits> &
ControllerInterfaceBase::get_soft_joint_limits() const
{
  return impl_->ctrl_itf_params_.soft_joint_limits;
}

void ControllerInterfaceBase::wait_for_trigger_update_to_finish()
{
  if (is_async() && impl_->async_handler_ && impl_->async_handler_->is_running())
  {
    if (impl_->has_own_update_loop_)
    {
      // The own loop holds the mutex of the async handler most of the time (also while it waits
      // for the hardware). A lock of this mutex can wait for many seconds. Wait for the flag.
      while (impl_->loop_update_in_progress_.load())
      {
        std::this_thread::sleep_for(std::chrono::microseconds(50));
      }
    }
    else
    {
      impl_->async_handler_->wait_for_trigger_cycle_to_finish();
    }
  }
}

void ControllerInterfaceBase::prepare_for_deactivation()
{
  impl_->skip_async_triggers_.store(true);
  this->wait_for_trigger_update_to_finish();
}

void ControllerInterfaceBase::stop_async_handler_thread()
{
  if (is_async() && impl_->async_handler_ && impl_->async_handler_->is_running())
  {
    if (this->is_self_paced())
    {
      impl_->hardware_sync_signal_->unregister_controller();
    }
    impl_->async_handler_->stop_thread();
  }
}

bool ControllerInterfaceBase::is_async_update_allowed() const
{
  // prepare_for_deactivation() sets skip_async_triggers_ before on_deactivate(). The state is
  // ACTIVE only after on_activate() returned.
  // Sequentially consistent with the store in prepare_for_deactivation() and the update flag.
  return !impl_->skip_async_triggers_.load() &&
         get_lifecycle_id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

bool ControllerInterfaceBase::is_self_paced() const
{
  // As for hardware components, the scheduling policy is used only by async controllers
  if (!is_async())
  {
    return false;
  }
  const auto scheduling_policy =
    get_node()->get_parameter("async_parameters.scheduling_policy").as_string();
  // 'slave' is the deprecated name of 'self_paced'
  return scheduling_policy == "self_paced" || scheduling_policy == "slave";
}

bool ControllerInterfaceBase::is_slave() const { return is_self_paced(); }

bool ControllerInterfaceBase::set_sync_signal(std::shared_ptr<realtime_tools::SyncSignal> signal)
{
  if (!this->is_self_paced())
  {
    RCLCPP_INFO(
      get_node()->get_logger(), "AsyncSchedulingPolicy must be SELF_PACED to get sync_signal");
    return false;
  }

  impl_->hardware_sync_signal_ = signal;
  return true;
}

std::string ControllerInterfaceBase::get_name() const { return get_node()->get_name(); }

void ControllerInterfaceBase::enable_introspection(bool enable)
{
  if (enable)
  {
    stats_registrations_.enableAll();
  }
  else
  {
    stats_registrations_.disableAll();
  }
}

}  // namespace controller_interface
