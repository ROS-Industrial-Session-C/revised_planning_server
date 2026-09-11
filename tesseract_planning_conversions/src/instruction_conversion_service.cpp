//
// Created by fabian on 13.08.26.
//

#include <rclcpp/rclcpp.hpp>

#include <tesseract/common/any_poly.h>
#include <tesseract/common/serialization.h>

#include <tesseract/common/cereal_serialization.h>
#include <tesseract/command_language/cereal_serialization.h>

#include "tesseract_planning_conversions/cpp_ros_conversion.h"
#include "tesseract_planning_conversions/trajectory_conversions.hpp"

#include <tesseract_planning_instruction_msgs/srv/instruction_conversion_ros_to_tesseract.hpp>
#include <tesseract_planning_instruction_msgs/srv/instruction_conversion_tesseract_to_ros.hpp>
#include <tesseract_planning_instruction_msgs/srv/trajectory_conversion_ros_to_tesseract.hpp>


bool ros2tesseract(std::string& xml_string, const std::vector<tesseract_planning_instruction_msgs::msg::MoveInstruction>& instruction_messages) {

    tesseract::command_language::CompositeInstruction instructions;
    for (const auto& message : instruction_messages) {
        tesseract::command_language::MoveInstructionPoly move_instruction;
        if (!tesseract_planning_conversions::cpp_ros_conversion::fromMsg(move_instruction, message)) {

            return false;
        }
        instructions.push_back(move_instruction);
    }

    xml_string = tesseract::common::Serialization::toArchiveStringXML(tesseract::common::AnyPoly(instructions));

    return true;
}

bool tesseract2ros(std::vector<tesseract_planning_instruction_msgs::msg::MoveInstruction>& instruction_messages, const tesseract::command_language::CompositeInstruction& instructions) {


    for (const auto& instruction : instructions) {

        if (instruction.isCompositeInstruction()) {

            RCUTILS_LOG_INFO("Recursive composite instruction");
            tesseract2ros(instruction_messages, instruction.as<tesseract::command_language::CompositeInstruction>());
            continue;
        }

        if (!instruction.isMoveInstruction()) {
            RCUTILS_LOG_WARN("Skipping non-move instruction in tesseract2ros conversion");
            // TODO: Return error if non MoveInstructions are found and "strict" (or something similar) is set in request
            continue;
        }
        RCUTILS_LOG_INFO("Converting move instruction.");

        const auto& move_instruction = instruction.as<tesseract::command_language::MoveInstructionPoly>();
        tesseract_planning_instruction_msgs::msg::MoveInstruction message;
        if (!tesseract_planning_conversions::cpp_ros_conversion::toMsg(message, move_instruction)) {
            return false;
        }
        instruction_messages.push_back(message);
    }
    return true;
}

bool tesseract2ros(std::vector<tesseract_planning_instruction_msgs::msg::MoveInstruction>& instruction_messages, const std::string& xml_string) {
    auto any_poly = tesseract::common::Serialization::fromArchiveStringXML<tesseract::common::AnyPoly>(xml_string);

    if (any_poly.getType() != typeid(tesseract::command_language::CompositeInstruction)) {
        RCUTILS_LOG_ERROR("Failed to convert from tesseract to ros. Type wrapped in AnyPoly is not a CompositeInstruction.");
        return false;
    }
    auto composite = any_poly.as<tesseract::command_language::CompositeInstruction>();

    return tesseract2ros(instruction_messages, composite);
}


int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("instruction_conversion_service");

    RCUTILS_LOG_INFO("Starting conversion serivces");

    auto service_ros2tesseract = node->create_service<tesseract_planning_instruction_msgs::srv::InstructionConversionRosToTesseract>(
        "/instruction_conversion/ros_to_tesseract",
        [](const std::shared_ptr<tesseract_planning_instruction_msgs::srv::InstructionConversionRosToTesseract::Request> &request,
           const std::shared_ptr<tesseract_planning_instruction_msgs::srv::InstructionConversionRosToTesseract::Response> &response) {
            ros2tesseract(response->instruction_anypoly_xml, request->instructions);
        }
    );
    auto service_tesseract2ros = node->create_service<tesseract_planning_instruction_msgs::srv::InstructionConversionTesseractToRos>(
        "/instruction_conversion/tesseract_to_ros",
        [](const std::shared_ptr<tesseract_planning_instruction_msgs::srv::InstructionConversionTesseractToRos::Request> &request,
           const std::shared_ptr<tesseract_planning_instruction_msgs::srv::InstructionConversionTesseractToRos::Response> &response) {
            tesseract2ros(response->instructions, request->instruction_anypoly_xml);
        }
    );
    auto service_trajectory_ros2tesseract =
        node->create_service<tesseract_planning_instruction_msgs::srv::TrajectoryConversionRosToTesseract>(
            "/trajectory_conversion/ros_to_tesseract",
            [](const std::shared_ptr<
                   tesseract_planning_instruction_msgs::srv::TrajectoryConversionRosToTesseract::Request>& request,
               const std::shared_ptr<
                   tesseract_planning_instruction_msgs::srv::TrajectoryConversionRosToTesseract::Response>& response) {
                response->successful = tesseract_planning_conversions::toMsg(response->trajectory,
                                                                              request->trajectory,
                                                                              request->initial_state,
                                                                              request->monitor_namespace,
                                                                              request->description,
                                                                              response->status_message);
                if (response->successful)
                    response->status_message = "Trajectory converted successfully";
            });

    RCUTILS_LOG_INFO("Conversion ready");
    rclcpp::spin(node);
    rclcpp::shutdown();
}
