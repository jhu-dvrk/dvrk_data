// SPDX-License-Identifier: MIT
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <std_msgs/msg/bool.hpp>
#include "ros_node.hpp"
#include "ui.hpp"
#include "video_stream.hpp"

// Include the full application-data definition here because the callbacks
// access its members.

void ros_record_callback(const std_msgs::msg::Bool::SharedPtr msg, AppData* ad) {
    bool should_record = msg->data;
    std::lock_guard<std::mutex> lock(ad->data_mutex);
    if (should_record != ad->global_recording) {
        g_idle_add(toggle_recording_idle, ad);
    }
}

void open_bag_writer(AppData* ad, const std::string& path) {
    if (ad->ros_topics.empty()) return;

    if (ad->bag_writer) {
        ad->bag_writer.reset();
    }

    // Create new bag
    ad->bag_writer = std::make_unique<rosbag2_cpp::Writer>();

    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = path;
    storage_options.storage_id = "mcap";

    rosbag2_cpp::ConverterOptions converter_options;

    try {
        ad->bag_writer->open(storage_options, converter_options);

        // Reset message counter
        std::lock_guard<std::mutex> lock(ad->data_mutex);
        ad->bag_messages_recorded = 0;

        auto topic_names_and_types = ad->node->get_topic_names_and_types();
        for (const auto& topic_cfg : ad->ros_topics) {
             std::string topic = topic_cfg.name;
             if (topic_names_and_types.count(topic)) {
                 std::string type = topic_names_and_types[topic][0];
                 rosbag2_storage::TopicMetadata tm;
                 tm.name = topic;
                 tm.type = type;
                 tm.serialization_format = "cdr";
                 ad->bag_writer->create_topic(tm);
             }
        }
    } catch (const std::exception& e) {
        std::cerr << "Failed to open bag: " << e.what() << std::endl;
        ad->bag_writer.reset();
    }
}

void close_bag_writer(AppData* ad) {
    // Note: Mutex handling should ideally be done by caller or here.
    // Since toggle_recording operates on UI thread, and writes happen on ROS thread,
    // we have a race condition on bag_writer.
    // However, toggle_recording sets global_recording=false first?
    // The callback checks global_recording && bag_writer under lock.
    // So if we take lock here, we are safe.

    std::lock_guard<std::mutex> lock(ad->data_mutex);
    if (ad->bag_writer) {
        ad->bag_writer.reset();
    }
}

static rclcpp::QoS select_subscription_qos(const rclcpp::Node& node, const std::string& topic) {
    rclcpp::QoS qos(10);
    const auto publishers = node.get_publishers_info_by_topic(topic);
    if (publishers.empty()) {
        // No publisher discovered yet; best-effort + volatile matches any future publisher.
        qos.best_effort();
        qos.durability_volatile();
        return qos;
    }

    bool any_best_effort = false;
    bool all_transient_local = true;
    for (const auto& pub : publishers) {
        const auto& pub_qos = pub.qos_profile();
        if (pub_qos.reliability() == rclcpp::ReliabilityPolicy::BestEffort) {
            any_best_effort = true;
        }
        if (pub_qos.durability() != rclcpp::DurabilityPolicy::TransientLocal) {
            all_transient_local = false;
        }
    }

    if (any_best_effort) {
        qos.best_effort();
    } else {
        qos.reliable();
    }

    if (all_transient_local) {
        qos.transient_local();
    } else {
        qos.durability_volatile();
    }

    return qos;
}

void setup_ros_monitoring(AppData* ad) {
    if (!ad || !ad->node) return;
    if (!ad->ros_topics.empty() && !ad->timers.empty()) return;
    
    // Timer-based check for generic topics (bags)
    auto timer_cb = [ad]() {
        if (!ad->node) return;
        auto topic_names_and_types = ad->node->get_topic_names_and_types();

        // Update topic count stats
        {
             std::lock_guard<std::mutex> lock(ad->data_mutex);
             // We can check how many requested topics we found
             int found = 0;
             for (const auto& t : ad->ros_topics) {
                 if (topic_names_and_types.count(t.name) > 0) found++;
             }
             ad->bag_topics_found = found;
        }

        std::lock_guard<std::mutex> lock(ad->data_mutex);

        for (auto& topic_cfg : ad->ros_topics) {
            std::string topic = topic_cfg.name;
            bool is_continuous = topic_cfg.continuous;

            if (ad->subscribed_topics.count(topic)) continue;

            if (topic_names_and_types.count(topic)) {
                std::string type = topic_names_and_types[topic][0];
                // Removed print found topic

                auto callback = [ad, topic, type, is_continuous](std::shared_ptr<rclcpp::SerializedMessage> msg) {
                    std::lock_guard<std::mutex> lock(ad->data_mutex);
                    bool enabled = false;
                    for (const auto& cfg : ad->ros_topics) {
                        if (cfg.name == topic) {
                            enabled = cfg.enabled;
                            break;
                        }
                    }
                    if ((ad->global_recording || (is_continuous && ad->any_recording_started)) && 
                        ad->bag_writer &&
                        enabled) {
                        try {
                             rosbag2_storage::TopicMetadata tm;
                             tm.name = topic;
                             tm.type = type;
                             tm.serialization_format = "cdr";
                             try { ad->bag_writer->create_topic(tm); } catch(...) {} // Ignore "already exists"

                             ad->bag_writer->write(msg, topic, type, ad->node->now());
                             ad->bag_messages_recorded++;
                        } catch (const std::exception& e) {
                             // std::cerr << "Write failed: " << e.what() << std::endl;
                        }
                    }
                };

                try {
                    auto qos = select_subscription_qos(*ad->node, topic);
                    auto sub = ad->node->create_generic_subscription(
                        topic, type, qos, callback
                    );
                    ad->bag_subs.push_back(sub);
                    ad->subscribed_topics.insert(topic);
                } catch (const std::exception& e) {
                    std::cerr << "Failed to subscribe to " << topic << ": " << e.what() << std::endl;
                }
            }
        }
    };

    // Only start bag monitoring if there are requested topics
    if (!ad->ros_topics.empty()) {
        // Initial check
        timer_cb();

        // Create timer (1s period)
        auto timer = ad->node->create_wall_timer(std::chrono::seconds(1), timer_cb);
        ad->timers.push_back(timer);
    }
}
