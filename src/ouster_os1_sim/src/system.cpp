#include "os1_system.hpp"
namespace soyai {
class OS1 final : public OS1System<false> {};
}
IGNITION_ADD_PLUGIN(soyai::OS1, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPostUpdate)
