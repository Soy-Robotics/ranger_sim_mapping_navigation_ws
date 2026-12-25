#include "os1_system.hpp"
namespace soyai {
class OS1Rev8 final : public OS1System<true> {};
}
IGNITION_ADD_PLUGIN(soyai::OS1Rev8, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPostUpdate)
