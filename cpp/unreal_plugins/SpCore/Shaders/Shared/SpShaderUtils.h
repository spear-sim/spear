//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

// Included by both our C++ code and our shaders, like the headers in Engine/Shaders/Shared. C++ code includes this file
// as "SpCore/Shaders/Shared/SpShaderUtils.h", see SpCore/Source/SpCore/SpCore.Build.cs, and shaders include it
// as "/Plugin/SpCore/Shared/SpShaderUtils.h".

#pragma once

#ifdef __cplusplus
    #include <HLSLTypeAliases.h> // UE::HLSL::float4, UE::HLSL::uint
    #include <Math/Vector4.h>    // FVector4f

    namespace SP::HLSL
    {
        using namespace UE::HLSL;
#endif

inline float4 SpGetIdAsColor(uint Id)
{
    return float4(float((Id >> 16) & 0xff), float((Id >> 8) & 0xff), float((Id >> 0) & 0xff), 255.0f) / 255.0f;
}

#ifdef __cplusplus
    }
#endif
