//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

//
// This implementation participates in SP_PLATFORM_PURE builds.
//

#include "SpCore/Platform.h"

#include <stdarg.h> // va_end, va_list, va_start
#include <stdio.h>  // vsscanf
#include <stdlib.h> // strtol

#include <string>

#include <boost/predef.h> // BOOST_OS_LINUX

#if SP_PLATFORM_UNREAL
    #include <HAL/PlatformProcess.h> // FPlatformProcess
    #include <Misc/Guid.h>           // EGuidFormats, FGuid

    #include "SpCore/Assert.h"
    #include "SpCore/Unreal.h"
#endif

#if SP_PLATFORM_UNREAL
    #if BOOST_OS_LINUX
        SP_EXTERN_C long int __isoc23_sscanf(const char *str, const char *format, ...)
        {
            va_list args;
            va_start(args, format);
            int result = vsscanf(str, format, args);
            va_end(args);
            return result;
        }

        SP_EXTERN_C long int __isoc23_strtol(const char* str, char** endptr, int base)
        {
            return strtol(str, endptr, base);
        }
    #endif
#endif

#if SP_PLATFORM_UNREAL
    void Platform::initialize()
    {
        SP_ASSERT(!s_initialized_);
        std::string computer_name = Unreal::toStdString(FPlatformProcess::ComputerName());
        std::string guid = Unreal::toStdString(FGuid::NewGuid().ToString(EGuidFormats::DigitsWithHyphens));
        s_application_instance_key_ = computer_name + ":" + guid;
        s_initialized_ = true;
    }

    void Platform::terminate()
    {
        SP_ASSERT(s_initialized_);
        s_application_instance_key_ = "";
        s_initialized_ = false;
    }

    std::string Platform::getApplicationInstanceKey()
    {
        SP_ASSERT(s_initialized_);
        return s_application_instance_key_;
    }
#endif
