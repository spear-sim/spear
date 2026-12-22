//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <string>

#include <HAL/IConsoleManager.h> // ECVF_SetByCode, EConsoleVariableFlags, GetConsoleVariableSetByName, IConsoleVariable
#include <HAL/Platform.h>        // SPCORE_API

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/Unreal.h"

// Saves the value of a console variable when constructed, and restores the saved value when destroyed. Saving and
// restoring are ref-counted per console variable, i.e., if there are multiple ScopedConsoleVariable objects for the same
// console variable, the value is saved when the first object is constructed, and restored when the last object is
// destroyed, so the objects don't need to be destroyed in the reverse order of construction. Unreal ignores attempts
// to set a console variable with a lower priority than the priority it was last set with, so we restore the saved
// value with the console variable's current priority. ScopedConsoleVariable objects are movable but not copyable. A
// default-constructed or moved-from object is empty, i.e., it doesn't refer to a console variable, and it doesn't
// restore anything when it is destroyed. If verbose is true when setting a value, then setting and restoring the value
// are logged. ScopedConsoleVariable objects must only be constructed, assigned, and destroyed on the game thread.
class SPCORE_API ScopedConsoleVariable
{
public:
    ScopedConsoleVariable() = default;
    explicit ScopedConsoleVariable(const std::string& name);

    // If set_with_current_priority is true, set_by is ignored.
    template <CConsoleVariableValue TValue>
    ScopedConsoleVariable(const std::string& name, const TValue& value, bool verbose = false, EConsoleVariableFlags set_by = ECVF_SetByCode, const std::string& tag = "", bool set_with_current_priority = false) : ScopedConsoleVariable(name)
    {
        if (set_with_current_priority) {
            setValueWithCurrentPriority(value, verbose, tag);
        } else {
            setValue(value, verbose, set_by, tag);
        }
    }

    ~ScopedConsoleVariable();

    // Copying is not allowed because it would interfere with reference counting.
    ScopedConsoleVariable(const ScopedConsoleVariable&) = delete;
    ScopedConsoleVariable& operator=(const ScopedConsoleVariable&) = delete;

    // Moving transfers ownership of the saved value, so the moved-from object doesn't restore anything. Move-assigning
    // to an object that isn't empty releases that object's console variable first.
    ScopedConsoleVariable(ScopedConsoleVariable&& other) noexcept;
    ScopedConsoleVariable& operator=(ScopedConsoleVariable&& other);

    const std::string& getName() const;

    bool getValueAsBool() const;
    int getValueAsInt() const;
    float getValueAsFloat() const;
    std::string getValueAsString() const;

    // The value when the first ScopedConsoleVariable object for this console variable was constructed, i.e., the value
    // that will be restored when the last ScopedConsoleVariable object for this console variable is destroyed.
    bool getInitialValueAsBool() const;
    int getInitialValueAsInt() const;
    float getInitialValueAsFloat() const;
    std::string getInitialValueAsString() const;

    // Setting a console variable executes its on-changed callbacks even if the value doesn't change, and some callbacks
    // are expensive (e.g., the r.CustomDepth callback flushes rendering commands and reregisters every component, see
    // OnCustomDepthChanged(...) in Engine/Source/Runtime/Engine/Private/SceneUtils.cpp). So we skip setting the value if
    // the console variable already has the same value and the same priority. We don't skip if a tag is specified,
    // because Unreal records tagged values in the console variable's history. If verbose is true, then restoring the
    // value is also logged.
    template <CConsoleVariableValue TValue>
    void setValue(const TValue& value, bool verbose = false, EConsoleVariableFlags set_by = ECVF_SetByCode, const std::string& tag = "")
    {
        if (verbose) {
            verbose_ = true;
        }

        if (hasValue(value) && set_by == getCurrentSetBy() && tag.empty()) {
            if (verbose) {
                SP_LOG("Not setting console variable ", name_, " because it already has the value ", getValueAsString(), " with the same priority (set_by: ", Unreal::toStdString(GetConsoleVariableSetByName(set_by)), ", tag: \"", tag, "\")");
            }
            return;
        }

        std::string old_value;
        if (verbose) {
            old_value = getValueAsString();
        }
        Unreal::setConsoleVariableValue(cvar_, value, set_by, tag);
        if (verbose) {
            SP_LOG("Set console variable ", name_, " from its current value ", old_value, " to ", getValueAsString(), " (set_by: ", Unreal::toStdString(GetConsoleVariableSetByName(set_by)), ", tag: \"", tag, "\")");
        }
    }

    template <CConsoleVariableValue TValue>
    void setValueWithCurrentPriority(const TValue& value, bool verbose = false, const std::string& tag = "")
    {
        setValue(value, verbose, getCurrentSetBy(), tag);
    }

private:
    void release();

    // The console variable's current priority, see Unreal::setConsoleVariableValueWithCurrentPriority(...).
    EConsoleVariableFlags getCurrentSetBy() const;

    bool hasValue(bool value) const;
    bool hasValue(int value) const;
    bool hasValue(float value) const;
    bool hasValue(const std::string& value) const;

    std::string name_;
    IConsoleVariable* cvar_ = nullptr;
    bool verbose_ = false;
};
