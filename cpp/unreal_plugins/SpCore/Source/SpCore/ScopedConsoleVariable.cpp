//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/ScopedConsoleVariable.h"

#include <map>
#include <string>
#include <utility> // std::move

#include <Containers/UnrealString.h>  // FString
#include <CoreGlobals.h>              // IsInGameThread
#include <HAL/IConsoleManager.h>      // EConsoleVariableFlags, GetConsoleVariableSetByName, IConsoleVariable
#include <Misc/CString.h>             // FCString

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

struct ScopedConsoleVariableEntry
{
    int ref_count                 = 0;
    bool initial_value_as_bool   = false;
    int initial_value_as_int     = 0;
    float initial_value_as_float = 0.0f;
    std::string initial_value_as_string;
};

// Defined in the .cpp file rather than as an inline static member, because each module is a separate DLL on Windows,
// and inline static members are duplicated across DLLs.
static std::map<const IConsoleVariable*, ScopedConsoleVariableEntry> s_scoped_console_variable_entries;

ScopedConsoleVariable::ScopedConsoleVariable(const std::string& name)
{
    name_ = name;
    cvar_ = Unreal::getConsoleVariable(name);

    ScopedConsoleVariableEntry& entry = s_scoped_console_variable_entries[cvar_];
    if (entry.ref_count == 0) {
        entry.initial_value_as_bool   = Unreal::getConsoleVariableValueAsBool(cvar_);
        entry.initial_value_as_int    = Unreal::getConsoleVariableValueAsInt(cvar_);
        entry.initial_value_as_float  = Unreal::getConsoleVariableValueAsFloat(cvar_);
        entry.initial_value_as_string = Unreal::getConsoleVariableValueAsString(cvar_);
    }
    entry.ref_count++;
}

ScopedConsoleVariable::~ScopedConsoleVariable()
{
    if (cvar_) {
        release();
    }
}

ScopedConsoleVariable::ScopedConsoleVariable(ScopedConsoleVariable&& other) noexcept
{
    name_    = std::move(other.name_);
    cvar_    = other.cvar_;
    verbose_ = other.verbose_;
    other.name_.clear();
    other.cvar_    = nullptr;
    other.verbose_ = false;
}

ScopedConsoleVariable& ScopedConsoleVariable::operator=(ScopedConsoleVariable&& other)
{
    if (this != &other) {
        if (cvar_) {
            release();
        }
        name_    = std::move(other.name_);
        cvar_    = other.cvar_;
        verbose_ = other.verbose_;
        other.name_.clear();
        other.cvar_    = nullptr;
        other.verbose_ = false;
    }
    return *this;
}

void ScopedConsoleVariable::release()
{
    SP_ASSERT(IsInGameThread()); // s_scoped_console_variable_entries is accessed before any Unreal:: helpers are called
    SP_ASSERT(cvar_);

    SP_ASSERT(Std::containsKey(s_scoped_console_variable_entries, cvar_));
    ScopedConsoleVariableEntry& entry = s_scoped_console_variable_entries.at(cvar_);
    SP_ASSERT(entry.ref_count > 0);

    // We only restore the initial value if it is different from the current value, see setValue(...) in
    // ScopedConsoleVariable.h.
    entry.ref_count--;
    if (entry.ref_count == 0) {
        std::string old_value = Unreal::getConsoleVariableValueAsString(cvar_);
        EConsoleVariableFlags set_by = getCurrentSetBy();
        std::string tag = "";
        std::string type = Unreal::getConsoleVariableTypeAsString(cvar_);
        bool restored = false;
        if (type == "bool") {
            if (!hasValue(entry.initial_value_as_bool)) {
                Unreal::setConsoleVariableValueWithCurrentPriority(cvar_, entry.initial_value_as_bool, tag);
                restored = true;
            }
        } else if (type == "int") {
            if (!hasValue(entry.initial_value_as_int)) {
                Unreal::setConsoleVariableValueWithCurrentPriority(cvar_, entry.initial_value_as_int, tag);
                restored = true;
            }
        } else if (type == "float") {
            if (!hasValue(entry.initial_value_as_float)) {
                Unreal::setConsoleVariableValueWithCurrentPriority(cvar_, entry.initial_value_as_float, tag);
                restored = true;
            }
        } else if (type == "string") {
            if (!hasValue(entry.initial_value_as_string)) {
                Unreal::setConsoleVariableValueWithCurrentPriority(cvar_, entry.initial_value_as_string, tag);
                restored = true;
            }
        } else {
            SP_ASSERT(false);
        }

        if (verbose_) {
            if (restored) {
                SP_LOG("Restored console variable ", name_, " from ", old_value, " to its initial value of ", Unreal::getConsoleVariableValueAsString(cvar_), " (set_by: ", Unreal::toStdString(GetConsoleVariableSetByName(set_by)), ", tag: \"", tag, "\")");
            } else {
                SP_LOG("Not restoring console variable ", name_, " because it already has its initial value ", old_value);
            }
        }

        Std::remove(s_scoped_console_variable_entries, cvar_);
    }

    name_.clear();
    cvar_    = nullptr;
    verbose_ = false;
}

const std::string& ScopedConsoleVariable::getName() const
{
    return name_;
}

bool ScopedConsoleVariable::getValueAsBool() const
{
    return Unreal::getConsoleVariableValueAsBool(cvar_);
}

int ScopedConsoleVariable::getValueAsInt() const
{
    return Unreal::getConsoleVariableValueAsInt(cvar_);
}

float ScopedConsoleVariable::getValueAsFloat() const
{
    return Unreal::getConsoleVariableValueAsFloat(cvar_);
}

std::string ScopedConsoleVariable::getValueAsString() const
{
    return Unreal::getConsoleVariableValueAsString(cvar_);
}

bool ScopedConsoleVariable::getInitialValueAsBool() const
{
    return s_scoped_console_variable_entries.at(cvar_).initial_value_as_bool;
}

int ScopedConsoleVariable::getInitialValueAsInt() const
{
    return s_scoped_console_variable_entries.at(cvar_).initial_value_as_int;
}

float ScopedConsoleVariable::getInitialValueAsFloat() const
{
    return s_scoped_console_variable_entries.at(cvar_).initial_value_as_float;
}

std::string ScopedConsoleVariable::getInitialValueAsString() const
{
    return s_scoped_console_variable_entries.at(cvar_).initial_value_as_string;
}

EConsoleVariableFlags ScopedConsoleVariable::getCurrentSetBy() const
{
    return Unreal::getConsoleVariableSetBy(cvar_);
}

// Returns true if setting the console variable to value would leave it unchanged. Unreal converts every value to a
// string before parsing it as the console variable's type (see IConsoleVariable::Set(...) in
// Engine/Source/Runtime/Core/Public/HAL/IConsoleManager.h), so we mimic these conversions where they're
// straightforward, and conservatively return false otherwise (e.g., when setting an int console variable to a float
// value), see Unreal::getConsoleVariableTypeAsString(...). The Python ScopedConsoleVariable class implements the same
// logic, see python/spear/scoped_console_variable.py.

bool ScopedConsoleVariable::hasValue(bool value) const
{
    SP_ASSERT(cvar_);
    std::string type = Unreal::getConsoleVariableTypeAsString(cvar_);
    if (type == "bool") {
        return getValueAsBool() == value;
    } else if (type == "int") {
        return getValueAsInt() == static_cast<int>(value);
    } else if (type == "float") {
        return getValueAsFloat() == static_cast<float>(value);
    } else {
        return false;
    }
}

bool ScopedConsoleVariable::hasValue(int value) const
{
    SP_ASSERT(cvar_);
    std::string type = Unreal::getConsoleVariableTypeAsString(cvar_);
    if (type == "bool") {
        return (value == 0 || value == 1) && getValueAsBool() == (value == 1);
    } else if (type == "int") {
        return getValueAsInt() == value;
    } else if (type == "float") {
        return getValueAsFloat() == static_cast<float>(value);
    } else {
        return false;
    }
}

bool ScopedConsoleVariable::hasValue(float value) const
{
    SP_ASSERT(cvar_);
    std::string type = Unreal::getConsoleVariableTypeAsString(cvar_);
    if (type == "float") {
        // IConsoleVariable::Set(float) formats the value with %g, i.e., with 6 significant digits, so we compare
        // against the rounded value. We also compare against the unrounded value, so release() doesn't replace an
        // unrounded initial value with its rounded equivalent.
        float current_value = getValueAsFloat();
        float rounded_value = FCString::Atof(*FString::Printf(TEXT("%g"), value));
        return current_value == value || current_value == rounded_value;
    } else {
        return false;
    }
}

bool ScopedConsoleVariable::hasValue(const std::string& value) const
{
    SP_ASSERT(cvar_);
    std::string type = Unreal::getConsoleVariableTypeAsString(cvar_);
    if (type == "string") {
        return getValueAsString() == value;
    } else {
        return false;
    }
}
