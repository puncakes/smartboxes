#pragma once
// Numeric fields of the properties panels. Each field is one row of a table for the kind of object
// it edits: the row gives its name (the id used for editing, tooltips and --screenshot-tooltip),
// label, how its value is shown, how a typed value is clamped and stored, and its tooltip. The
// layout, the edit commit and the tooltips all read the same row.
//
// Adding a field: add a row to the table of its object type in property_fields.cpp and one
// fieldRow(object, "name", id) line to the layout. Anything beyond storing the value (keeping
// joints attached, live updates of a running simulation) is in the after-edit step of
// Editor::commitPropertyEdit.
#include <cstddef>
#include <string>

namespace mech {

struct DesignPart;
struct DesignJoint;
struct DesignThruster;
struct DesignSensor;
struct DesignRaySensor;
struct DesignScanner;
struct BrainConfig;
class RobotDesign;
struct EvolutionConfig;
struct GeneratorParams;
struct TerrainDesign;
struct TerrainObstacle;
struct TerrainSurface;
struct LevelData;
struct LevelZone;
struct LevelItem;
struct LevelEnemy;
struct LevelProp;
struct LevelSpawner;
struct LevelEvent;
struct LevelNpc;

template <typename T>
struct ItemField {
    const char* name;
    const char* label;
    int decimals;  // of the displayed value; -1 = whole number
    double (*get)(const T&);  // displayed value (display units, e.g. degrees)
    void (*set)(T&, double);  // from a typed value: converts units and clamps
    const char* help;  // tooltip
};

template <typename T>
struct FieldTable {
    const ItemField<T>* rows = nullptr;
    size_t count = 0;
    const ItemField<T>* find(const std::string& name) const {
        for (size_t i = 0; i < count; ++i)
            if (name == rows[i].name) return &rows[i];
        return nullptr;
    }
    const ItemField<T>* begin() const { return rows; }
    const ItemField<T>* end() const { return rows + count; }
};

// The table for an object type: DesignPart, DesignJoint, DesignThruster, DesignSensor,
// DesignRaySensor, DesignScanner, BrainConfig, RobotDesign (gravity), EvolutionConfig (Train tab),
// GeneratorParams, TerrainDesign, TerrainObstacle, TerrainSurface, LevelData, LevelZone, LevelItem.
template <typename T>
const FieldTable<T>& fieldTable();
template <>
const FieldTable<LevelData>& fieldTable();
template <>
const FieldTable<LevelZone>& fieldTable();
template <>
const FieldTable<LevelItem>& fieldTable();
template <>
const FieldTable<LevelEnemy>& fieldTable();
template <>
const FieldTable<LevelProp>& fieldTable();
template <>
const FieldTable<LevelSpawner>& fieldTable();
template <>
const FieldTable<LevelEvent>& fieldTable();
template <>
const FieldTable<LevelNpc>& fieldTable();
template <>
const FieldTable<DesignPart>& fieldTable();
template <>
const FieldTable<DesignJoint>& fieldTable();
template <>
const FieldTable<DesignThruster>& fieldTable();
template <>
const FieldTable<DesignSensor>& fieldTable();
template <>
const FieldTable<DesignRaySensor>& fieldTable();
template <>
const FieldTable<DesignScanner>& fieldTable();
template <>
const FieldTable<BrainConfig>& fieldTable();
template <>
const FieldTable<RobotDesign>& fieldTable();
template <>
const FieldTable<EvolutionConfig>& fieldTable();
template <>
const FieldTable<GeneratorParams>& fieldTable();
template <>
const FieldTable<TerrainDesign>& fieldTable();
template <>
const FieldTable<TerrainObstacle>& fieldTable();
template <>
const FieldTable<TerrainSurface>& fieldTable();

// "1.50" for decimals = 2, "3" for -1.
std::string formatFieldValue(double value, int decimals);

// The field's displayed value ("" if T has no such field).
template <typename T>
std::string fieldText(const T& object, const std::string& name) {
    const ItemField<T>* f = fieldTable<T>().find(name);
    return f ? formatFieldValue(f->get(object), f->decimals) : std::string();
}

// Stores a typed value; false if T has no such field.
template <typename T>
bool setField(T& object, const std::string& name, double value) {
    const ItemField<T>* f = fieldTable<T>().find(name);
    if (!f) return false;
    f->set(object, value);
    return true;
}

// Label and tooltip of any field, by name (null if unknown). Also covers the fields that have their
// own edit code (names, multi-selection, terrain vertices, controller settings).
const char* fieldLabel(const std::string& name);
const char* fieldHelp(const std::string& name);

}  // namespace mech
