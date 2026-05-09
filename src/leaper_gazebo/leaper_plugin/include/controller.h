#include <memory>
#include <kdl/frames.hpp>
#include "mathTypes.h"
#include "mathTools.h"
#include <vector>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <std_msgs/msg/string.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace leaper_controller
{
    struct StateController
    {
        std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
            commandInterfaceTorques;
        std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
            commandInterfacePositions;
        std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
            commandInterfaceVelocities;
        std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
            commandInterfaceKps;
        std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
            commandInterfaceKds;

        std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
            stateInterfaceTorques;
        std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
            stateInterfacePositions;
        std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
            stateInterfaceVelocities;
        std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
            stateInterfaceImu;

        StateController() = default;

        void clear()
        {
            commandInterfaceTorques.clear();
            commandInterfacePositions.clear();
            commandInterfaceVelocities.clear();
            commandInterfaceKds.clear();
            commandInterfaceKps.clear();

            stateInterfaceTorques.clear();
            stateInterfacePositions.clear();
            stateInterfaceVelocities.clear();
            stateInterfaceImu.clear();
        }
    };

    class LeaperController final : public controller_interface::ControllerInterface
    {
    public:
        StateController stateCtrl;

        CONTROLLER_INTERFACE_PUBLIC
        LeaperController() = default;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_init() override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State &previous_state) override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State &previous_state) override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_error(
            const rclcpp_lifecycle::State &previous_state) override;

        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_shutdown(
            const rclcpp_lifecycle::State &previous_state) override;

    protected:
        double positions[12] = {0};
        double velocities[12] = {0};
        double torques[12] = {0};
        double kps[12] = {0};
        double kds[12] = {0};
        std::string imuName, baseName, commandPrefix;
        std::vector<std::string> jointNames, feetNames, commandInterfaceTypes, stateInterfaceTypes, imuInterfaceTypes;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subPosition, subVelocity, subTorque, subPd;

        std::unordered_map<
            std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> *>
            commandInterfaceMap = {
                {"effort", &stateCtrl.commandInterfaceTorques},
                {"position", &stateCtrl.commandInterfacePositions},
                {"velocity", &stateCtrl.commandInterfaceVelocities},
                {"kp", &stateCtrl.commandInterfaceKps},
                {"kd", &stateCtrl.commandInterfaceKds}};

        std::unordered_map<
            std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> *>
            stateInterfaceMap = {
                {"position", &stateCtrl.stateInterfacePositions},
                {"effort", &stateCtrl.stateInterfaceTorques},
                {"velocity", &stateCtrl.stateInterfaceVelocities}};
    };

}
