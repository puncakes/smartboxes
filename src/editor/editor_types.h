#pragma once

namespace mech {

// Editor domain types shared by the editor and its UI (no UI geometry here: see ui/ui_types.h).

// Subsystem: a controller (id = subsystem id, 0 = main), selected from the Robot tab.
enum class SelType { None, Part, Joint, Thruster, Sensor, RaySensor, Scanner, MultiPart, Subsystem };
enum class Tool {
    Select,
    AddBox,
    AddCircle,
    AddJoint,
    AddThruster,
    AddSensor,
    AddRaySensor,
    AddCapsule,
    AddPolygon,
    AddPiston,
    AddWheel,
    AddScanner,
    AddJumpPad,
    AddGun,
    PlacePreset
};

}  // namespace mech
