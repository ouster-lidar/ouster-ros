/**
 * Copyright (c) 2018-2023, Ouster, Inc.
 * All rights reserved.
 *
 * @file os_sensor_node.cpp
 * @brief A node that connects to a live ouster sensor
 */

// prevent clang-format from altering the location of "ouster_ros/ros.h", the
// header file needs to be the first include due to PCL_NO_PRECOMPILE flag
// clang-format off
#include "ouster_ros/os_ros.h"
// clang-format on

#include <chrono>

#include <arpa/inet.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include "os_sensor_node.h"
#include <ouster/core/metadata.h>
#include "ouster_ros/impl/file_util.h"

using ouster_sensor_msgs::msg::PacketMsg;
using ouster_sensor_msgs::srv::GetConfig;
using ouster_sensor_msgs::srv::SetConfig;
using ouster_sensor_msgs::srv::SetZoneMonitorLiveIds;

using std::to_string;
using namespace std::chrono_literals;

using ouster::sdk::core::ImuPacket;
using ouster::sdk::core::LidarPacket;
using ouster::sdk::core::ZonePacket;
using ouster::sdk::core::UDPProfileLidar;
using ouster::sdk::core::UDPProfileIMU;
using ouster::sdk::core::LidarMode;
using ouster::sdk::core::TimestampMode;
using ouster::sdk::core::OperatingMode;
using ouster::sdk::core::SensorInfo;
using ouster::sdk::core::PacketFormat;
using ouster::sdk::core::SensorConfig;

namespace ouster_ros {

OusterSensor::OusterSensor(const std::string& name,
                           const rclcpp::NodeOptions& options)
    : OusterSensorNodeBase(name, options) {
    declare_parameters();
    staged_config = parse_config_from_ros_parameters();
    attempt_reconnect = get_parameter("attempt_reconnect").as_bool();
    dormant_period_between_reconnects = 
        get_parameter("dormant_period_between_reconnects").as_double();
    reconnect_attempts_available =
        get_parameter("max_failed_reconnect_attempts").as_int();

    bool auto_start = get_parameter("auto_start").as_bool();

    if (auto_start) {
        RCLCPP_INFO(get_logger(), "auto start requested");
        reconnect_timer = create_wall_timer(1s, [this]() {
            reconnect_timer->cancel();
            auto request_transitions = std::vector<uint8_t>{
                lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE,
                lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE};
            execute_transitions_sequence(request_transitions, 0);
            RCLCPP_INFO(get_logger(), "auto start initiated");
        });
    }
}

OusterSensor::OusterSensor(const rclcpp::NodeOptions& options)
    : OusterSensor("os_sensor", options) {}

OusterSensor::~OusterSensor() {
    RCLCPP_DEBUG(get_logger(), "OusterSensor::~OusterSensor() called");
    stop_sensor_connection_thread();
}

void OusterSensor::declare_parameters() {
    declare_parameter("sensor_hostname", "");
    declare_parameter("lidar_ip", "");      // community driver param
    declare_parameter("metadata", "");
    declare_parameter("zone_monitor_config_file", "");
    declare_parameter("udp_dest", "");
    declare_parameter("computer_ip", "");   // community driver param
    declare_parameter("mtp_dest", "");
    declare_parameter("mtp_main", false);
    // -1: unspecified (keep sensor's current port), 0: disable the stream
    declare_parameter("lidar_port", -1);
    declare_parameter("imu_port", -1);
    declare_parameter("zone_port", -1);
    declare_parameter("lidar_mode", "");
    declare_parameter("timestamp_mode", "");
    declare_parameter("udp_profile_lidar", "");
    declare_parameter("columns_per_packet", 0);
    declare_parameter("udp_profile_imu", "");
    declare_parameter("imu_packets_per_frame", 0);
    declare_parameter("gyro_fsr", "");
    declare_parameter("accel_fsr", "");
    declare_parameter("use_system_default_qos", false);
    declare_parameter("azimuth_window_start", MIN_AZW);
    declare_parameter("azimuth_window_end", MAX_AZW);
    declare_parameter("persist_config", false);
    declare_parameter("attempt_reconnect", false);
    declare_parameter("dormant_period_between_reconnects", 1.0);
    declare_parameter("max_failed_reconnect_attempts", INT_MAX);
    declare_parameter("auto_start", false);
    declare_parameter("operating_mode", "");
    declare_parameter("signal_multiplier", 1.0);
    declare_parameter("phase_lock_enable", false);
    declare_parameter("phase_lock_offset", 0);
    declare_parameter("lidar_frame_azimuth_offset", -1);
    declare_parameter("return_order", "");
    declare_parameter("bloom_reduction_optimization", "");
    declare_parameter("multipurpose_io_mode", "OFF");
    declare_parameter("nmea_in_polarity", "ACTIVE_HIGH");
    declare_parameter("nmea_ignore_valid_char", false);
    declare_parameter("nmea_baud_rate", "BAUD_9600");
    declare_parameter("nmea_leap_seconds", 0);
    declare_parameter("sync_pulse_in_polarity", "ACTIVE_HIGH");
    declare_parameter("sync_pulse_out_polarity", "ACTIVE_LOW");
    declare_parameter("sync_pulse_out_frequency", -1);
    declare_parameter("sync_pulse_out_angle", -1);
    declare_parameter("sync_pulse_out_pulse_width", -1);
    declare_parameter("min_distance", -1);
}

bool OusterSensor::start() {
    sensor_hostname = get_sensor_hostname();
    SensorConfig config;
    if (staged_config) {
        if (!configure_sensor(sensor_hostname, staged_config.value()))
            return false;
        config = staged_config.value();
        staged_config.reset();
    } else {
        if (!get_active_config_no_throw(sensor_hostname, config))
            return false;

        RCLCPP_INFO(get_logger(), "Retrieved sensor active config");
        // Unfortunately it seems we need to invoke this to force the auto
        // TODO[UN]: find a shortcut
        // Only reset udp_dest if auto_udp was allowed on startup
        if (auto_udp_allowed) config.udp_dest.reset();
        if (!configure_sensor(sensor_hostname, config))
            return false;
    }

    auto zone_monitor_config_file =
        get_parameter("zone_monitor_config_file").as_string();
    if (is_arg_set(zone_monitor_config_file)) {
        if (!upload_zone_monitor_config(sensor_hostname,
                                        zone_monitor_config_file))
            return false;
    }

    reset_last_init_id = true;
    sensor_source = create_sensor_packet_source(sensor_hostname, config);
    if (!sensor_source)
        return false;

    create_metadata_pub();
    update_metadata(*sensor_source->sensor_info().front());
    create_services();

    return true;
}

LifecycleNodeInterface::CallbackReturn OusterSensor::on_configure(
    const rclcpp_lifecycle::State&) {
    RCLCPP_DEBUG(get_logger(), "on_configure() is called.");

    try {
        if (!start()) {
            auto sleep_duration = std::chrono::duration<double>(dormant_period_between_reconnects);
            reconnect_timer = create_wall_timer(sleep_duration, [this]() {
                reconnect_timer->cancel();
                if (attempt_reconnect && reconnect_attempts_available-- > 0) {
                    RCLCPP_INFO_STREAM(get_logger(), "Attempting to communicate with the sensor, "
                                        "remaining attempts: " << reconnect_attempts_available);

                    auto request_transitions = std::vector<uint8_t>{
                        lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE,
                        lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE};
                    execute_transitions_sequence(request_transitions, 0);
                }
            });
            return LifecycleNodeInterface::CallbackReturn::FAILURE;
        } else {
            // reset counter
            reconnect_attempts_available =
                get_parameter("max_failed_reconnect_attempts").as_int();
        }
    } catch (const std::exception& ex) {
        RCLCPP_ERROR_STREAM(
            get_logger(),
            "exception thrown while configuring the sensor, details: "
                << ex.what());
        // TODO: return ERROR on fatal errors, FAILURE otherwise
        return LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn OusterSensor::on_activate(
    const rclcpp_lifecycle::State& state) {
    RCLCPP_DEBUG(get_logger(), "on_activate() is called.");
    LifecycleNode::on_activate(state);
    if (cached_metadata.empty())
        update_metadata();
    create_publishers();
    allocate_buffers();
    start_sensor_connection_thread();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn OusterSensor::on_error(
    const rclcpp_lifecycle::State&) {
    RCLCPP_DEBUG(get_logger(), "on_error() is called.");
    // Always return failure for now
    return LifecycleNodeInterface::CallbackReturn::FAILURE;
}

LifecycleNodeInterface::CallbackReturn OusterSensor::on_deactivate(
    const rclcpp_lifecycle::State& state) {
    RCLCPP_DEBUG(get_logger(), "on_deactivate() is called.");
    LifecycleNode::on_deactivate(state);
    stop_sensor_connection_thread();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn OusterSensor::on_cleanup(
    const rclcpp_lifecycle::State&) {
    RCLCPP_DEBUG(get_logger(), "on_cleanup() is called.");

    try {
        cleanup();
    } catch (const std::exception& ex) {
        RCLCPP_ERROR_STREAM(
            get_logger(),
            "exception thrown during cleanup, details: " << ex.what());
        return LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn OusterSensor::on_shutdown(
    const rclcpp_lifecycle::State& state) {
    RCLCPP_DEBUG(get_logger(), "on_shutdown() is called.");

    if (state.label() == "unconfigured") {
        // nothing to do, return success
        return LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

    if (state.label() == "active") {
        stop_sensor_connection_thread();
    }

    // whether state was 'active' or 'inactive' do cleanup
    try {
        cleanup();
    } catch (const std::exception& ex) {
        RCLCPP_ERROR_STREAM(
            get_logger(),
            "exception thrown during cleanup, details: " << ex.what());
        return LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    change_state_client.reset();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

std::string OusterSensor::get_sensor_hostname() {
    auto hostname = get_parameter("sensor_hostname").as_string();
    if (!is_arg_set(hostname)) {
        hostname = get_parameter("lidar_ip").as_string();
        if (!is_arg_set(hostname)) {
            auto error_msg = "Must specify a sensor hostname";
            RCLCPP_FATAL_STREAM(get_logger(), error_msg);
            throw std::runtime_error(error_msg);
        }
    }

    return hostname;
}

void OusterSensor::update_metadata() {
    SensorInfo sensor_info;
    try {
        sensor_info = ouster::sdk::sensor::Sensor(sensor_hostname, SensorConfig{})
                          .fetch_metadata(60);
    } catch (const std::exception& e) {
        RCLCPP_ERROR_STREAM(get_logger(),
                            "ouster::sdk::sensor::Sensor::fetch_metadata exception: "
                                << e.what());
        const auto error_msg = "Failed to collect sensor metadata";
        RCLCPP_ERROR(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    update_metadata(sensor_info);
}

void OusterSensor::update_metadata(const SensorInfo& sensor_info) {
    cached_metadata = sensor_info.to_json_string();

    if (cached_metadata.empty()) {
        const auto error_msg = "Failed to collect sensor metadata";
        RCLCPP_ERROR(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }

    info = ouster::sdk::core::SensorInfo(cached_metadata);
    // TODO: revist when *min_version* is changed
    populate_metadata_defaults(info);

    publish_metadata();
    save_metadata();
    metadata_updated(info);
}

void OusterSensor::save_metadata() {
    auto meta_file = get_parameter("metadata").as_string();
    if (!is_arg_set(meta_file)) {
        meta_file = sensor_hostname.substr(0, sensor_hostname.rfind('.')) +
                    "-metadata.json";
        RCLCPP_INFO_STREAM(
            get_logger(),
            "No metadata file was specified, using: " << meta_file);
    }

    // write metadata file. If metadata_path is relative, will use cwd
    // (usually ~/.ros)
    if (impl::write_text_to_file(meta_file, cached_metadata)) {
        RCLCPP_INFO_STREAM(get_logger(),
                           "Wrote sensor metadata to " << meta_file);
    } else {
        RCLCPP_WARN_STREAM(
            get_logger(),
            "Failed to write metadata to "
                << meta_file
                << "; check that the path is valid. If you provided a relative "
                   "path, please note that the working directory of all ROS "
                   "nodes is set by default to $ROS_HOME");
    }
}

// param init_id_reset is overridden to true when force_reinit is true
void OusterSensor::reset_sensor(bool force_reinit, bool init_id_reset) {
    if (!sensor_connection_active) {
        RCLCPP_WARN(get_logger(),
                    "sensor reset is invoked but sensor connection is not "
                    "active, ignoring call!");
        return;
    }

    force_sensor_reinit = force_reinit;
    reset_last_init_id = force_reinit ? true : init_id_reset;
    auto request_transitions = std::vector<uint8_t>{
        lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE,
        lifecycle_msgs::msg::Transition::TRANSITION_CLEANUP,
        lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE,
        lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE};
    execute_transitions_sequence(request_transitions, 0);
}

// TODO: need to notify dependent node(s) of the update
void OusterSensor::reactivate_sensor(bool init_id_reset) {
    if (!sensor_connection_active) {
        // This may indicate that we are in the process of re-activation
        RCLCPP_WARN(get_logger(),
                    "sensor reactivate is invoked but sensor connection is "
                    "not active, ignoring call!");
        return;
    }

    reset_last_init_id = init_id_reset;
    cached_metadata.clear();
    auto request_transitions = std::vector<uint8_t>{
        lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE,
        lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE};
    execute_transitions_sequence(request_transitions, 0);
}

void OusterSensor::create_reset_service() {
    reset_srv = create_service<std_srvs::srv::Empty>(
        "reset", [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
                        std::shared_ptr<std_srvs::srv::Empty::Response>) {
            RCLCPP_INFO(get_logger(), "reset service invoked");
            reset_sensor(true);
        });

    RCLCPP_INFO(get_logger(), "reset service created");
}

bool OusterSensor::get_active_config_no_throw(
    const std::string& sensor_hostname, SensorConfig& config) {
    try {
        config = ouster::sdk::sensor::get_config(sensor_hostname, true);
        return true;
    } catch (const std::exception& e) {
        RCLCPP_ERROR_STREAM(
            get_logger(),
            "Couldn't get active config for: " << sensor_hostname
                                               << ", details: " << e.what());
        return false;
    }
}

void OusterSensor::create_get_config_service() {
    get_config_srv = create_service<GetConfig>(
        "get_config", [this](const std::shared_ptr<GetConfig::Request>,
                             std::shared_ptr<GetConfig::Response> response) {
            std::string active_config;
            SensorConfig config;
            if (get_active_config_no_throw(sensor_hostname, config))
                active_config = to_string(config);
            response->config = active_config;
            return active_config.size() > 0;
        });

    RCLCPP_INFO(get_logger(), "get_config service created");
}

void OusterSensor::create_set_config_service() {
    set_config_srv = create_service<SetConfig>(
        "set_config", [this](const std::shared_ptr<SetConfig::Request> request,
                             std::shared_ptr<SetConfig::Response> response) {
            response->config = "";
            std::string config_str;
            try {
                config_str = impl::read_text_file(request->config_file);
                if (config_str.empty()) {
                    RCLCPP_ERROR_STREAM(
                        get_logger(),
                        "provided config file: "
                            << request->config_file
                            << " turned to be empty. set_config ignored!");
                    return false;
                }
            } catch (const std::exception& e) {
                RCLCPP_ERROR_STREAM(
                    get_logger(), "exception thrown while loading config file: "
                                      << request->config_file
                                      << ", exception details: " << e.what());
                return false;
            }

            SensorConfig config;
            if (!ouster::sdk::core::parse_and_validate_config(config_str, config)) {
                return false;
            }
            staged_config = config;
            response->config = config_str;
            // TODO: this is currently set to force_reinit but it doesn't
            // need to be the case if it was possible to know that the new
            // config would result in a reinit when a reinit is not forced
            reset_sensor(true);
            return true;
        });

    RCLCPP_INFO(get_logger(), "set_config service created");
}

void OusterSensor::create_set_zone_monitor_live_ids_service() {
    set_zone_monitor_live_ids_srv = create_service<SetZoneMonitorLiveIds>(
        "set_zone_monitor_live_ids",
        [this](const std::shared_ptr<SetZoneMonitorLiveIds::Request> request,
               std::shared_ptr<SetZoneMonitorLiveIds::Response> response) {
            response->success = false;
            response->live_ids.clear();
            response->message = "";

            try {
                auto http_client =
                    ouster::sdk::sensor::SensorHttp::create(sensor_hostname);
                http_client->set_zone_monitor_live_ids(request->zone_ids);
                response->live_ids = http_client->get_zone_monitor_live_ids();
                response->success = true;
                RCLCPP_INFO_STREAM(
                    get_logger(),
                    "zone monitor live zones switched successfully, "
                    "live zone count: " << response->live_ids.size());
            } catch (const std::exception& e) {
                response->message = e.what();
                RCLCPP_ERROR_STREAM(
                    get_logger(),
                    "failed to switch zone monitor live zones, details: "
                        << e.what());
            }

            return response->success;
        });

    RCLCPP_INFO(get_logger(), "set_zone_monitor_live_ids service created");
}

std::unique_ptr<ouster::sdk::sensor::SensorPacketSource>
OusterSensor::create_sensor_packet_source(const std::string& hostname,
                                   const SensorConfig& config) {
    using ouster::sdk::sensor::Sensor;
    using ouster::sdk::sensor::SensorPacketSource;

    auto udp_dest = config.udp_dest ? config.udp_dest.value() : "";
    const bool multicast = ouster::sdk::sensor::in_multicast(udp_dest);

    RCLCPP_INFO_STREAM(get_logger(),
                       "Starting sensor " << hostname << " initialization...");

    // the sensor is already configured (or, for multicast, owned by the main
    // client): bind to the ports reported by the sensor metadata without
    // reconfiguring the sensor
    const double config_timeout_sec = 60;
    auto sensor_info = Sensor(hostname, SensorConfig{})
                           .fetch_metadata(static_cast<int>(config_timeout_sec));
    const int lidar_port = sensor_info.config.udp_port_lidar.value_or(0);
    const int imu_port = sensor_info.config.udp_port_imu.value_or(0);
    RCLCPP_INFO_STREAM(get_logger(),
                       "Using ports: " << lidar_port << "/" << imu_port);
    // SensorPacketSource also binds the zone monitoring port reported by the
    // sensor metadata, zone monitoring packets are received alongside lidar
    // and imu packets
    if (sensor_info.format.zone_monitoring_enabled &&
        sensor_info.config.udp_port_zm.value_or(0) != 0) {
        RCLCPP_INFO_STREAM(get_logger(),
                           "Using zone monitoring port: "
                               << sensor_info.config.udp_port_zm.value());
    }
    if (lidar_port == 0 && imu_port == 0) {
        auto error_msg =
            "Both lidar and imu ports are set to 0 (disabled) on the sensor, "
            "no data will be received";
        RCLCPP_ERROR_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }

    auto source = std::make_unique<SensorPacketSource>(
        std::vector<Sensor>{Sensor(hostname, SensorConfig{})},
        std::vector<SensorInfo>{sensor_info}, config_timeout_sec,
        0 /* buffer_time_sec */, multicast /* reuse_ports */);

    if (!source || source->sensor_info().empty()) {
        auto error_msg = "Failed to initialize sensor packet source";
        RCLCPP_ERROR_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }

    if (multicast) {
        // mtp_dest is an advanced override, otherwise receive on the interface
        // that routes to the sensor
        auto interface_address = is_arg_set(mtp_dest)
                                     ? mtp_dest
                                     : resolve_interface_to_sensor(hostname);
        if (is_arg_set(interface_address)) {
            join_multicast_group_on_interface(*source, udp_dest,
                                              interface_address);
            auto udp_dest_zm = sensor_info.config.udp_dest_zm.value_or("");
            if (udp_dest_zm != udp_dest &&
                ouster::sdk::sensor::in_multicast(udp_dest_zm))
                join_multicast_group_on_interface(*source, udp_dest_zm,
                                                  interface_address);
        } else
            RCLCPP_WARN(get_logger(),
                        "Could not determine the interface routing to the "
                        "sensor, will receive multicast data on the default "
                        "interface");
    }

    return source;
}

std::string OusterSensor::resolve_interface_to_sensor(
    const std::string& hostname) {
    // connecting a UDP socket sends no packets, it only makes the kernel pick
    // the local address it would use to reach the sensor. The port is
    // arbitrary (it only needs to be non-zero for connect()), it is not
    // related to the lidar/imu ports configured on the sensor.
    constexpr const char* routing_probe_port = "7502";
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    if (getaddrinfo(hostname.c_str(), routing_probe_port, &hints, &res) != 0 || !res)
        return {};

    std::string result;
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock >= 0) {
        sockaddr_in local{};
        socklen_t len = sizeof(local);
        char buf[INET_ADDRSTRLEN];
        if (connect(sock, res->ai_addr, res->ai_addrlen) == 0 &&
            getsockname(sock, reinterpret_cast<sockaddr*>(&local), &len) == 0 &&
            inet_ntop(AF_INET, &local.sin_addr, buf, sizeof(buf)))
            result = buf;
        close(sock);
    }
    freeaddrinfo(res);
    return result;
}

void OusterSensor::join_multicast_group_on_interface(
    ouster::sdk::sensor::SensorPacketSource& source, const std::string& group,
    const std::string& interface_address) {
    // SensorPacketSource joins multicast groups on the default interface,
    // additionally join the group on the interface requested via mtp_dest
    ip_mreq mreq{};
    mreq.imr_multiaddr.s_addr = inet_addr(group.c_str());
    mreq.imr_interface.s_addr = inet_addr(interface_address.c_str());
    for (auto sock : source.sockets()) {
        if (setsockopt(sock, IPPROTO_IP, IP_ADD_MEMBERSHIP,
                       reinterpret_cast<char*>(&mreq), sizeof(mreq)) != 0) {
            // EADDRINUSE: the default interface is already the mtp_dest one
            RCLCPP_DEBUG_STREAM(get_logger(),
                                "joining multicast group " << group << " on "
                                    << interface_address << " failed");
        }
    }
    RCLCPP_INFO_STREAM(get_logger(), "Joined multicast group " << group
                                         << " on interface " << interface_address);
}

void OusterSensor::parse_udp_port(const std::string& param_name,
                                  ouster::sdk::core::optional<uint16_t>& port) {
    auto port_value = get_parameter(param_name).as_int();
    if (port_value < -1 || port_value > 65535) {
        auto error_msg = "Invalid " + param_name +
                         " number! port value should be in the range "
                         "[0, 65535] or -1 (unspecified).";
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }

    if (port_value == -1) {
        // keep whatever port is currently assigned on the sensor
        return;
    }

    RCLCPP_WARN_EXPRESSION(
        get_logger(), port_value == 0,
        "%s set to zero, the sensor will not send data over this port!",
        param_name.c_str());
    port = static_cast<uint16_t>(port_value);
}

void OusterSensor::parse_udp_dest_and_ports(SensorConfig& config) {
    auto udp_dest = get_parameter("udp_dest").as_string();
    if (!is_arg_set(udp_dest))
        udp_dest = get_parameter("computer_ip").as_string();

    auto mtp_dest_arg = get_parameter("mtp_dest").as_string();
    auto mtp_main_arg = get_parameter("mtp_main").as_bool();

    if (is_arg_set(udp_dest)) {
        config.udp_dest = udp_dest;
        if (ouster::sdk::sensor::in_multicast(udp_dest)) {
            mtp_dest = is_arg_set(mtp_dest_arg) ? mtp_dest_arg : std::string{};
            mtp_main = mtp_main_arg;
        }
    } else {
        auto_udp_allowed = true;
    }

    parse_udp_port("lidar_port", config.udp_port_lidar);
    parse_udp_port("imu_port", config.udp_port_imu);
}

namespace {
bool is_zone_monitoring_profile(UDPProfileLidar profile) {
    return profile == UDPProfileLidar::RNG15_RFL8_NIR8_ZONE16 ||
           profile == UDPProfileLidar::RNG19_RFL8_SIG16_NIR16_ZONE16;
}
}  // namespace

void OusterSensor::parse_zone_dest_and_port(SensorConfig& config) {
    // only forward the zone monitoring settings to the sensor when zone
    // monitoring was actually asked for, either through a lidar profile that
    // carries zone data or by explicitly picking a zone port. sensors that
    // don't support the feature have no use for these config params.
    bool zone_profile_requested =
        config.udp_profile_lidar &&
        is_zone_monitoring_profile(config.udp_profile_lidar.value());
    bool zone_port_requested = get_parameter("zone_port").as_int() != -1;
    if (!zone_profile_requested && !zone_port_requested) return;

    // a zone port of -1 leaves the sensor on the zone monitoring port it is
    // already configured with, 0 disables the zone monitoring stream
    parse_udp_port("zone_port", config.udp_port_zm);

    if (config.udp_dest) config.udp_dest_zm = config.udp_dest;
}

void OusterSensor::parse_udp_profile_lidar(SensorConfig& config) {
    auto udp_profile_lidar_arg = get_parameter("udp_profile_lidar").as_string();
    if (!is_arg_set(udp_profile_lidar_arg)) {
        return;
    }

    auto udp_profile_lidar =
        ouster::sdk::core::udp_profile_lidar_of_string(udp_profile_lidar_arg);
    if (!udp_profile_lidar) {
        auto error_msg =
            "Invalid udp profile lidar: " + udp_profile_lidar_arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.udp_profile_lidar = udp_profile_lidar;
}

void OusterSensor::parse_columns_per_packet(SensorConfig& config) {
    auto columns_per_packet = get_parameter("columns_per_packet").as_int();
    if (columns_per_packet == 0) {
        return;
    }
    auto valid_values = std::vector<int>{1, 2, 4, 8, 16, 32, 64};
    if (std::find(valid_values.begin(), valid_values.end(), columns_per_packet) == valid_values.end()) {
        RCLCPP_FATAL(get_logger(), "columns_per_packet needs to be one of the values: {1, 2, 4, 8, 16, 32, 64}");
        throw std::runtime_error("invalid columns_per_packet value!");
    }
    config.columns_per_packet = columns_per_packet;
}

void OusterSensor::parse_udp_profile_imu_and_settings(SensorConfig& config) {
    auto udp_profile_imu_arg = get_parameter("udp_profile_imu").as_string();

    if (is_arg_set(udp_profile_imu_arg)) {
        auto udp_profile_imu =
            ouster::sdk::core::udp_profile_imu_of_string(udp_profile_imu_arg);
        if (!udp_profile_imu) {
            auto error_msg =
                "Invalid udp profile imu: " + udp_profile_imu_arg;
            RCLCPP_FATAL_STREAM(get_logger(), error_msg);
            throw std::runtime_error(error_msg);
        }
        config.udp_profile_imu = udp_profile_imu;
    }


    auto imu_packets_per_frame = get_parameter("imu_packets_per_frame").as_int();
    if (imu_packets_per_frame != 0) {
        auto valid_values = std::vector<int>{1, 2, 4, 8};
        if (std::find(valid_values.begin(), valid_values.end(),
                        imu_packets_per_frame) == valid_values.end()) {
            RCLCPP_FATAL(get_logger(),
                "imu_packets_per_frame needs to be one of the values: {1, 2, 4, 8}");
            throw std::runtime_error("invalid imu_packets_per_frame value!");
        }
        config.imu_packets_per_frame = imu_packets_per_frame;
    }

    auto gyro_fsr_arg = get_parameter("gyro_fsr").as_string();
    if (is_arg_set(gyro_fsr_arg)) {
        auto gyro_fsr = ouster::sdk::core::full_scale_range_of_string(gyro_fsr_arg);
        if (!gyro_fsr) {
            auto error_msg = "Invalid gyro fsr: " + gyro_fsr_arg;
            RCLCPP_FATAL_STREAM(get_logger(), error_msg);
            throw std::runtime_error(error_msg);
        }
        config.gyro_fsr = gyro_fsr.value();
    }

    auto accel_fsr_arg = get_parameter("accel_fsr").as_string();
    if (is_arg_set(accel_fsr_arg)) {
        auto accel_fsr = ouster::sdk::core::full_scale_range_of_string(accel_fsr_arg);
        if (!accel_fsr) {
            auto error_msg = "Invalid accel fsr: " + accel_fsr_arg;
            RCLCPP_FATAL_STREAM(get_logger(), error_msg);
            throw std::runtime_error(error_msg);
        }
        config.accel_fsr = accel_fsr.value();
    }
}

void OusterSensor::parse_lidar_mode(SensorConfig& config) {
    auto lidar_mode_arg = get_parameter("lidar_mode").as_string();
    if (!is_arg_set(lidar_mode_arg)) {
        return;
    }

    auto lidar_mode = ouster::sdk::core::lidar_mode_of_string(lidar_mode_arg);
    if (!lidar_mode) {
        auto error_msg = "Invalid lidar mode: " + lidar_mode_arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.lidar_mode = lidar_mode.value();
}

void OusterSensor::parse_timestamp_mode(SensorConfig& config) {
    auto timestamp_mode_arg = get_parameter("timestamp_mode").as_string();
    if (!is_arg_set(timestamp_mode_arg)) {
        return;
    }

    // In case the option TIME_FROM_ROS_TIME is set then leave the
    // sensor timestamp_mode unmodified
    if (timestamp_mode_arg == "TIME_FROM_ROS_TIME" ||
        timestamp_mode_arg == "TIME_FROM_ROS_RECEPTION") {
        RCLCPP_INFO(get_logger(),
                    "TIME_FROM_ROS_TIME timestamp mode specified."
                    " IMU and pointcloud messages will use ros time");
    } else {
        auto timestamp_mode =
            ouster::sdk::core::timestamp_mode_of_string(timestamp_mode_arg);
        if (!timestamp_mode) {
            auto error_msg =
                "Invalid timestamp mode: " + timestamp_mode_arg;
            RCLCPP_FATAL_STREAM(get_logger(), error_msg);
            throw std::runtime_error(error_msg);
        }
        config.timestamp_mode = timestamp_mode.value();
    }
}

void OusterSensor::parse_azimuth_window(SensorConfig& config) {
    auto azimuth_window_start = get_parameter("azimuth_window_start").as_int();
    auto azimuth_window_end = get_parameter("azimuth_window_end").as_int();
    if (azimuth_window_start < MIN_AZW || azimuth_window_start > MAX_AZW ||
        azimuth_window_end < MIN_AZW || azimuth_window_end > MAX_AZW) {
        auto error_msg = "azimuth window values must be between " +
                    to_string(MIN_AZW) + " and " + to_string(MAX_AZW);
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }

    config.azimuth_window = {azimuth_window_start, azimuth_window_end};
}

void OusterSensor::parse_operating_mode(SensorConfig& config) {
    auto operating_mode_arg = get_parameter("operating_mode").as_string();
    if (!is_arg_set(operating_mode_arg)) {
        return;
    }

    auto operating_mode = ouster::sdk::core::operating_mode_of_string(operating_mode_arg);
    if (!operating_mode) {
        auto error_msg = "Invalid operating mode: " + operating_mode_arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.operating_mode = operating_mode.value();
}

void OusterSensor::parse_signal_multiplier(SensorConfig& config) {
    auto signal_multiplier = get_parameter("signal_multiplier").as_double();
    try {
        ouster::sdk::core::check_signal_multiplier(signal_multiplier);
    } catch (const std::exception& e) {
        auto error_msg = "Invalid signal multiplier: " + to_string(signal_multiplier) +
                         ", exception details: " + e.what();
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.signal_multiplier = signal_multiplier;
}

void OusterSensor::parse_multipurpose_io_mode(SensorConfig& config) {
    auto arg = get_parameter("multipurpose_io_mode").as_string();
    if (!is_arg_set(arg)) {
        return;
    }
    auto mode = ouster::sdk::core::multipurpose_io_mode_of_string(arg);
    if (!mode) {
        auto error_msg = "Invalid multipurpose io mode: " + arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.multipurpose_io_mode = mode.value();
}

void OusterSensor::parse_nmea_in_polarity(SensorConfig& config) {
    auto arg = get_parameter("nmea_in_polarity").as_string();
    if (!is_arg_set(arg)) {
        return;
    }
    auto polarity = ouster::sdk::core::polarity_of_string(arg);
    if (!polarity) {
        auto error_msg = "Invalid nmea in polarity: " + arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.nmea_in_polarity = polarity.value();
}

void OusterSensor::parse_nmea_ignore_valid_char(SensorConfig& config) {
    config.nmea_ignore_valid_char =
        get_parameter("nmea_ignore_valid_char").as_bool();
}

void OusterSensor::parse_nmea_baud_rate(SensorConfig& config) {
    auto arg = get_parameter("nmea_baud_rate").as_string();
    if (!is_arg_set(arg)) {
        return;
    }
    auto rate = ouster::sdk::core::nmea_baud_rate_of_string(arg);
    if (!rate) {
        auto error_msg = "Invalid nmea baud rate: " + arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.nmea_baud_rate = rate.value();
}

void OusterSensor::parse_nmea_leap_seconds(SensorConfig& config) {
    config.nmea_leap_seconds = get_parameter("nmea_leap_seconds").as_int();
}

void OusterSensor::parse_sync_pulse_in_polarity(SensorConfig& config) {
    auto arg = get_parameter("sync_pulse_in_polarity").as_string();
    if (!is_arg_set(arg)) {
        return;
    }
    auto polarity = ouster::sdk::core::polarity_of_string(arg);
    if (!polarity) {
        auto error_msg = "Invalid sync pulse in polarity: " + arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.sync_pulse_in_polarity = polarity.value();
}

void OusterSensor::parse_sync_pulse_out_polarity(SensorConfig& config) {
    auto arg = get_parameter("sync_pulse_out_polarity").as_string();
    if (!is_arg_set(arg)) {
        return;
    }
    auto polarity = ouster::sdk::core::polarity_of_string(arg);
    if (!polarity) {
        auto error_msg = "Invalid sync pulse out polarity: " + arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.sync_pulse_out_polarity = polarity.value();
}

void OusterSensor::parse_sync_pulse_out_frequency(SensorConfig& config) {
    auto val = get_parameter("sync_pulse_out_frequency").as_int();
    if (val < 0) {
        return;
    }
    config.sync_pulse_out_frequency = val;
}

void OusterSensor::parse_sync_pulse_out_angle(SensorConfig& config) {
    auto val = get_parameter("sync_pulse_out_angle").as_int();
    if (val < 0) {
        return;
    }
    config.sync_pulse_out_angle = val;
}

void OusterSensor::parse_sync_pulse_out_pulse_width(SensorConfig& config) {
    auto val = get_parameter("sync_pulse_out_pulse_width").as_int();
    if (val < 0) {
        return;
    }
    config.sync_pulse_out_pulse_width = val;
}

void OusterSensor::parse_phase_lock_and_offset(SensorConfig& config) {
    config.phase_lock_enable = get_parameter("phase_lock_enable").as_bool();
    auto phase_lock_offset = get_parameter("phase_lock_offset").as_int();
    if (phase_lock_offset < MIN_AZW || phase_lock_offset > MAX_AZW) {
        auto error_msg = "phase_lock_offset must be between 0 and 360000 millidegrees";
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.phase_lock_offset = phase_lock_offset;
}

void OusterSensor::parse_min_distance(SensorConfig& config) {
    auto val = get_parameter("min_distance").as_int();
    if (val < 0) {
        return;
    }
    auto valid = std::vector<int>{0, 30, 50};
    if (std::find(valid.begin(), valid.end(), val) == valid.end()) {
        auto error_msg =
            "Invalid min_distance: " + to_string(val) +
            "; must be -1 (unset) or one of {0, 30, 50} (cm)";
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.min_range_threshold_cm = val;
}

void OusterSensor::parse_lidar_frame_azimuth_offset(SensorConfig& config) {
    auto azimuth_offset = get_parameter("lidar_frame_azimuth_offset").as_int();
    if (azimuth_offset < 0) {
        return;
    }
    config.lidar_frame_azimuth_offset = azimuth_offset;
}

void OusterSensor::parse_return_order(SensorConfig& config) {
    auto return_order_arg = get_parameter("return_order").as_string();
    if (!is_arg_set(return_order_arg)) {
        return;
    }

    auto return_order = ouster::sdk::core::return_order_of_string(return_order_arg);
    if (!return_order) {
        auto error_msg = "Invalid return order: " + return_order_arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.return_order = return_order.value();
}

void OusterSensor::parse_bloom_reduction_optimization(SensorConfig& config) {
    auto bloom_reduction_arg = get_parameter("bloom_reduction_optimization").as_string();
    if (!is_arg_set(bloom_reduction_arg)) {
        return;
    }
    auto bloom_reduction = ouster::sdk::core::bloom_reduction_optimization_of_string(bloom_reduction_arg);
    if (!bloom_reduction) {
        auto error_msg = "Invalid bloom reduction optimization: " + bloom_reduction_arg;
        RCLCPP_FATAL_STREAM(get_logger(), error_msg);
        throw std::runtime_error(error_msg);
    }
    config.bloom_reduction_optimization = bloom_reduction.value();
}

void OusterSensor::parse_persist_config_flag() {
    persist_config = get_parameter("persist_config").as_bool();
}

SensorConfig OusterSensor::parse_config_from_ros_parameters() {
    SensorConfig config;
    parse_udp_dest_and_ports(config);
    parse_udp_profile_lidar(config);
    parse_zone_dest_and_port(config);
    parse_columns_per_packet(config);
    parse_udp_profile_imu_and_settings(config);
    parse_lidar_mode(config);
    parse_timestamp_mode(config);
    parse_azimuth_window(config);
    parse_operating_mode(config);
    parse_signal_multiplier(config);
    parse_multipurpose_io_mode(config);
    parse_nmea_in_polarity(config);
    parse_nmea_ignore_valid_char(config);
    parse_nmea_baud_rate(config);
    parse_nmea_leap_seconds(config);
    parse_sync_pulse_in_polarity(config);
    parse_sync_pulse_out_polarity(config);
    parse_sync_pulse_out_frequency(config);
    parse_sync_pulse_out_angle(config);
    parse_sync_pulse_out_pulse_width(config);
    parse_phase_lock_and_offset(config);
    parse_min_distance(config);
    parse_lidar_frame_azimuth_offset(config);
    parse_return_order(config);
    parse_bloom_reduction_optimization(config);
    parse_persist_config_flag();
    return config;
}

uint8_t OusterSensor::compose_config_flags(
    const ouster::sdk::core::SensorConfig& config) {
    uint8_t config_flags = 0;
    if (config.udp_dest) {
        RCLCPP_INFO_STREAM(get_logger(),
                           "Will send UDP data to " << config.udp_dest.value());
        if (ouster::sdk::sensor::in_multicast(*config.udp_dest)) {
            if (is_arg_set(mtp_dest)) {
                RCLCPP_INFO_STREAM(
                    get_logger(),
                    "Will receive data via multicast on " << mtp_dest);
            } else {
                RCLCPP_INFO(
                    get_logger(),
                    "mtp_dest was not set, will receive data via multicast "
                    "on the interface routing to the sensor");
            }
        }
    } else {
        RCLCPP_INFO(get_logger(), "Will use automatic UDP destination");
        config_flags |= ouster::sdk::sensor::CONFIG_UDP_DEST_AUTO;
    }

    if (force_sensor_reinit) {
        force_sensor_reinit = false;
        RCLCPP_INFO(get_logger(), "Forcing sensor to reinitialize");
        config_flags |= ouster::sdk::sensor::CONFIG_FORCE_REINIT;
    }

    if (persist_config) {
        persist_config = false; // avoid persisting configs implicitly on restarts
        RCLCPP_INFO(get_logger(), "Configuration will be persisted");
        config_flags |= ouster::sdk::sensor::CONFIG_PERSIST;
    }

    return config_flags;
}

bool OusterSensor::configure_sensor(
    const std::string& hostname, SensorConfig& config) {
    if (config.udp_dest && ouster::sdk::sensor::in_multicast(config.udp_dest.value()) &&
        !mtp_main) {
        try {
            config = ouster::sdk::sensor::get_config(hostname, true);
        } catch (const std::exception& ex) {
            RCLCPP_ERROR_STREAM(get_logger(), "Error getting active config, details: "
                                                  << ex.what());
            return false;
        }

        RCLCPP_INFO(get_logger(), "Retrieved active config of sensor");
        return true;
    }

    uint8_t config_flags = compose_config_flags(config);
    RCLCPP_INFO_STREAM(get_logger(), "Contacting sensor " << hostname << " ...");
    try {
        ouster::sdk::sensor::set_config(hostname, config, config_flags);
    } catch (const std::exception& ex) {
        RCLCPP_ERROR_STREAM(get_logger(), "Error connecting to sensor " << hostname <<
        ", details: " << ex.what());
        return false;
    }

    RCLCPP_INFO_STREAM(get_logger(),
                       "Sensor " << hostname << " configured successfully");
    return true;
}

namespace {
// Compares a locally supplied zone set against the one active on the sensor.
// ZoneSet::operator== can't be used directly: when given an STL only zone set
// the sensor renders and stores a ZRB per zone, so the active config always
// carries ZRBs the local one lacks. ZRBs are therefore only compared when the
// local zone set provides them.
bool same_zone_set(const ouster::sdk::core::ZoneSet& local,
                   const ouster::sdk::core::ZoneSet& active) {
    if (local.zones.size() != active.zones.size() ||
        local.power_on_live_ids != active.power_on_live_ids ||
        local.sensor_to_body_transform != active.sensor_to_body_transform ||
        local.label != active.label)
        return false;

    for (const auto& kv : local.zones) {
        auto it = active.zones.find(kv.first);
        if (it == active.zones.end()) return false;
        const auto& lz = kv.second;
        const auto& az = it->second;
        if (lz.point_count != az.point_count ||
            lz.frame_count != az.frame_count || lz.mode != az.mode ||
            lz.label != az.label || lz.stl != az.stl)
            return false;
        if (lz.zrb && lz.zrb != az.zrb) return false;
    }
    return true;
}
}  // namespace

bool OusterSensor::upload_zone_monitor_config(const std::string& hostname,
                                              const std::string& zip_file) {
    auto zip_bytes = impl::read_binary_file(zip_file);
    if (zip_bytes.empty()) {
        RCLCPP_ERROR_STREAM(
            get_logger(),
            "failed to read zone monitor configuration file: " << zip_file);
        return false;
    }

    try {
        auto http_client = ouster::sdk::sensor::SensorHttp::create(hostname);

        // skip the upload (and the sensor reinitialize that comes with it)
        // when the sensor already runs the same zone monitor configuration
        try {
            ouster::sdk::core::ZoneSet local_zone_set(zip_bytes);
            ouster::sdk::core::ZoneSet active_zone_set(
                http_client->get_zone_monitor_config_zip(false));
            if (same_zone_set(local_zone_set, active_zone_set)) {
                RCLCPP_INFO_STREAM(
                    get_logger(),
                    "Sensor " << hostname
                              << " already has the zone monitor configuration "
                                 "in "
                              << zip_file << ", skipping upload");
                return true;
            }
        } catch (const std::exception& e) {
            // e.g. no active config on the sensor yet [404]; just upload
            RCLCPP_DEBUG_STREAM(
                get_logger(),
                "couldn't compare against the sensor's active zone monitor "
                "configuration, details: " << e.what());
        }

        RCLCPP_INFO_STREAM(get_logger(),
                           "Uploading zone monitor configuration from "
                               << zip_file << " to sensor " << hostname
                               << "...");
        http_client->set_zone_monitor_config_zip(zip_bytes);
        http_client->apply_zone_monitor_staged_config_to_active();
        http_client->reinitialize();
        RCLCPP_INFO(get_logger(),
                    "zone monitor configuration uploaded and applied "
                    "successfully");
    } catch (const std::exception& e) {
        RCLCPP_ERROR_STREAM(
            get_logger(),
            "failed to upload zone monitor configuration, details: "
                << e.what());
        return false;
    }

    return true;
}

// fill in values that could not be parsed from metadata
void OusterSensor::populate_metadata_defaults(
    SensorInfo& info) {
    ouster::sdk::core::Version v = ouster::sdk::core::version_from_string(info.image_rev);
    if (v == ouster::sdk::core::INVALID_VERSION)
        RCLCPP_WARN(
            get_logger(),
            "Unknown sensor firmware version; output may not be reliable");
    else if (v < ouster::sdk::sensor::MIN_VERSION)
        RCLCPP_WARN(get_logger(),
                    "Firmware < %s not supported; output may not be reliable",
                    ouster::sdk::sensor::MIN_VERSION.to_string().c_str());

    if (!info.prod_line.size()) info.prod_line = "UNKNOWN";

    if (info.beam_azimuth_angles.empty() || info.beam_altitude_angles.empty()) {
        RCLCPP_ERROR(get_logger(),
                     "Beam angles not found in metadata; using design values");
        info.beam_azimuth_angles = ouster::sdk::core::GEN1_AZIMUTH_ANGLES;
        info.beam_altitude_angles = ouster::sdk::core::GEN1_ALTITUDE_ANGLES;
    }
}

void OusterSensor::on_metadata_updated(const SensorInfo&) {}

void OusterSensor::metadata_updated(const SensorInfo& info) {
    display_lidar_info(info);
    on_metadata_updated(info);
}

void OusterSensor::create_services() {
    create_reset_service();
    create_get_metadata_service();
    create_get_config_service();
    create_set_config_service();
    create_set_zone_monitor_live_ids_service();
}

void OusterSensor::create_publishers() {
    bool use_system_default_qos =
        get_parameter("use_system_default_qos").as_bool();
    rclcpp::QoS selected_qos =
        use_system_default_qos ?
            static_cast<rclcpp::QoS>(rclcpp::SystemDefaultsQoS()) :
            static_cast<rclcpp::QoS>(rclcpp::SensorDataQoS());
    lidar_packet_pub = create_publisher<PacketMsg>(
        "lidar_packets",
        rclcpp::QoS(selected_qos).keep_last(lidar_packets_per_frame(info)));
    imu_packet_pub = create_publisher<PacketMsg>(
        "imu_packets",
        rclcpp::QoS(selected_qos).keep_last(info.format.imu_packets_per_frame));
    if (zone_monitoring_enabled())
        zone_packet_pub = create_publisher<PacketMsg>(
            "zone_packets", rclcpp::QoS(selected_qos).keep_last(1));
    else
        RCLCPP_INFO(get_logger(),
                    "zone monitoring is not enabled on the sensor, "
                    "no zone packets will be published");
}

bool OusterSensor::zone_monitoring_enabled() const {
    return info.format.zone_monitoring_enabled &&
           info.config.udp_port_zm.value_or(0) != 0;
}

void OusterSensor::allocate_buffers() {
    auto& pf = ouster::sdk::core::get_format(info);
    auto packet_format = std::make_shared<PacketFormat>(pf);
    lidar_packet = std::make_unique<LidarPacket>(packet_format);
    lidar_packet_msg.buf.resize(pf.lidar_packet_size);
    imu_packet = std::make_unique<ImuPacket>(packet_format);
    imu_packet_msg.buf.resize(pf.imu_packet_size);
    zone_packet = std::make_unique<ZonePacket>(packet_format);
    zone_packet_msg.buf.resize(pf.zone_packet_size);
}

bool OusterSensor::init_id_changed(const PacketFormat& pf,
                                   const LidarPacket& lidar_packet) {
    uint32_t current_init_id = pf.init_id(lidar_packet.buf.data());
    if (!last_init_id) {
        last_init_id = current_init_id + 1;
    }
    if (reset_last_init_id && last_init_id != current_init_id) {
        last_init_id = current_init_id;
        reset_last_init_id = false;
        return false;
    }
    if (last_init_id == current_init_id) return false;
    last_init_id = current_init_id;
    return true;
}

void OusterSensor::handle_poll_client_error() {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 100,
                         "SensorPacketSource::get_packet() returned error or timed out");
    // in case error continues for a while attempt to recover by
    // performing sensor reset
    if (++poll_client_error_count > max_poll_client_error_count) {
        RCLCPP_ERROR(
            get_logger(),
            "maximum number of allowed errors from "
            "SensorPacketSource::get_packet() reached, performing self reset...");
        poll_client_error_count = 0;
        reset_sensor(true);
    }
}

void OusterSensor::read_lidar_packet(ouster::sdk::core::Packet& packet,
                                     const PacketFormat& pf) {
    if (packet.buf.size() == pf.lidar_packet_size) {
        read_lidar_packet_errors = 0;
        std::swap(lidar_packet->buf, packet.buf);
        lidar_packet->host_timestamp = packet.host_timestamp;
        if (!is_legacy_lidar_profile(info) && init_id_changed(pf, *lidar_packet)) {
            // TODO: short circuit reset if no breaking changes occurred?
            RCLCPP_WARN(get_logger(), "sensor init_id has changed! reactivating..");
            reset_sensor(false);
        }
        handle_lidar_packet(*lidar_packet);
    } else {
        if (++read_lidar_packet_errors > max_read_lidar_packet_errors) {
            RCLCPP_ERROR(
                get_logger(),
                "maximum number of allowed lidar packet errors (unexpected "
                "packet size) reached, reactivating...");
            read_lidar_packet_errors = 0;
            reset_sensor(true);
        }
    }
}

void OusterSensor::handle_lidar_packet(const LidarPacket& lidar_packet) {
    on_lidar_packet_msg(lidar_packet);
}

void OusterSensor::read_imu_packet(ouster::sdk::core::Packet& packet,
                                  const PacketFormat& pf) {
    if (packet.buf.size() == pf.imu_packet_size) {
        read_imu_packet_errors = 0;
        std::swap(imu_packet->buf, packet.buf);
        imu_packet->host_timestamp = packet.host_timestamp;
        handle_imu_packet(*imu_packet);
    } else {
        if (++read_imu_packet_errors > max_read_imu_packet_errors) {
            RCLCPP_ERROR(
                get_logger(),
                "maximum number of allowed imu packet errors (unexpected "
                "packet size) reached, reactivating...");
            read_imu_packet_errors = 0;
            reactivate_sensor(true);
        }
    }
}

void OusterSensor::handle_imu_packet(const ImuPacket& imu_packet) {
    on_imu_packet_msg(imu_packet);
}

void OusterSensor::read_zone_packet(ouster::sdk::core::Packet& packet,
                                    const PacketFormat& pf) {
    // drop zone packets that the metadata doesn't account for
    if (!zone_monitoring_enabled()) return;

    if (packet.buf.size() == pf.zone_packet_size) {
        read_zone_packet_errors = 0;
        std::swap(zone_packet->buf, packet.buf);
        zone_packet->host_timestamp = packet.host_timestamp;
        handle_zone_packet(*zone_packet);
    } else {
        if (++read_zone_packet_errors > max_read_zone_packet_errors) {
            RCLCPP_ERROR(
                get_logger(),
                "maximum number of allowed zone packet errors (unexpected "
                "packet size) reached, reactivating...");
            read_zone_packet_errors = 0;
            reactivate_sensor(true);
        }
    }
}

void OusterSensor::handle_zone_packet(const ZonePacket& zone_packet) {
    on_zone_packet_msg(zone_packet);
}

void OusterSensor::cleanup() {
    sensor_source.reset();
    lidar_packet_pub.reset();
    imu_packet_pub.reset();
    zone_packet_pub.reset();
    get_metadata_srv.reset();
    get_config_srv.reset();
    set_config_srv.reset();
    sensor_connection_thread.reset();
}

void OusterSensor::connection_loop(ouster::sdk::sensor::SensorPacketSource& source,
                                   const PacketFormat& pf) {
    using ouster::sdk::sensor::ClientEvent;
    const auto poll_start = std::chrono::steady_clock::now();
    auto event = source.get_packet(poll_timeout_sec);
    switch (event.type) {
        case ClientEvent::EXIT:
            RCLCPP_INFO(get_logger(), "get_packet: sensor packet source closed, exiting!");
            return;
        case ClientEvent::ERR:
            handle_poll_client_error();
            return;
        case ClientEvent::POLL_TIMEOUT: {
            // get_packet also reports a timeout, without waiting the full
            // period, when it drops a packet from an unknown source or of an
            // unknown type; only count actual timeouts as errors
            const std::chrono::duration<double> elapsed =
                std::chrono::steady_clock::now() - poll_start;
            if (elapsed.count() >= poll_timeout_sec) handle_poll_client_error();
            return;
        }
        case ClientEvent::PACKET:
            break;
    }

    poll_client_error_count = 0;
    auto& packet = event.packet();
    switch (packet.type()) {
        case ouster::sdk::core::PacketType::Lidar:
            read_lidar_packet(packet, pf);
            break;
        case ouster::sdk::core::PacketType::Imu:
            read_imu_packet(packet, pf);
            break;
        case ouster::sdk::core::PacketType::Zone:
            read_zone_packet(packet, pf);
            break;
        default:
            break;
    }
}

void OusterSensor::start_sensor_connection_thread() {
    sensor_connection_active = true;
    sensor_connection_thread = std::make_unique<std::thread>([this]() {
        RCLCPP_DEBUG(get_logger(), "sensor_connection_thread active.");
        auto& pf = ouster::sdk::core::get_format(info);
        while (rclcpp::ok() && sensor_connection_active) {
            connection_loop(*sensor_source, pf);
        }
        RCLCPP_DEBUG(get_logger(), "sensor_connection_thread done.");
    });
}

void OusterSensor::stop_sensor_connection_thread() {
    RCLCPP_DEBUG(get_logger(), "sensor_connection_thread stopping.");
    if (sensor_connection_thread != nullptr &&
        sensor_connection_thread->joinable()) {
        sensor_connection_active = false;
        sensor_connection_thread->join();
    }
}

void OusterSensor::on_lidar_packet_msg(const LidarPacket&) {
    static_cast<std::vector<uint8_t>&>(lidar_packet_msg.buf)
        .swap(lidar_packet->buf);
    lidar_packet_pub->publish(lidar_packet_msg);
}

void OusterSensor::on_imu_packet_msg(const ImuPacket&) {
    static_cast<std::vector<uint8_t>&>(imu_packet_msg.buf)
        .swap(imu_packet->buf);
    imu_packet_pub->publish(imu_packet_msg);
}

void OusterSensor::on_zone_packet_msg(const ZonePacket&) {
    static_cast<std::vector<uint8_t>&>(zone_packet_msg.buf)
        .swap(zone_packet->buf);
    zone_packet_pub->publish(zone_packet_msg);
}

}  // namespace ouster_ros

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(ouster_ros::OusterSensor)
