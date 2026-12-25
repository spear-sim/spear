//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <functional> // std::function
#include <map>
#include <set>
#include <string>

#include <HAL/Platform.h>           // SPCORE_API
#include <MaterialSceneTextureId.h> // ESceneTextureId
#include <UObject/ObjectMacros.h>   // UENUM

#include "SpRendererUtils.generated.h"

class AActor;
class UWorld;

// Each value (other than None) identifies a /SpCore/Materials/PPM_<value> post-process material, see SpRendererUtils
// and USpSceneCaptureComponent2D::SceneTexture. Each value's name must match its material name exactly, because we get
// the material name from the value's name, e.g., with Unreal::getStringFromEnumValue(...).
UENUM(BlueprintType)
enum class ESpSceneTexture : uint8
{
    None,
    AmbientOcclusion,
    Anisotropy,
    BaseColorAsStoredInGBuffer,
    BaseColorForLighting,
    CustomDepth,
    CustomStencil,
    DiffuseColor,
    MaterialAO,
    Metallic,
    Opacity,
    PathTracingAlbedo,
    PathTracingDenoisedRadiance,
    PathTracingNormal,
    PathTracingRadiance,
    PathTracingVariance,
    PostProcessInput0,
    PostProcessInput1,
    PostProcessInput2,
    PostProcessInput3,
    PostProcessInput4,
    PostProcessInput5,
    PostProcessInput6,
    Roughness,
    SceneDepth,
    SeparateTranslucency,
    ShadingModelColor,
    ShadingModelID,
    SpDepthMeters,
    SpecularAsStoredInGBuffer,
    SpecularColor,
    SpecularForLighting,
    SpViewNormal,
    SpWorldPosition,
    SubsurfaceColor,
    Velocity,
    WorldNormal,
    WorldTangent
};

class SPCORE_API SpRendererUtils
{
public:
    SpRendererUtils() = delete;
    ~SpRendererUtils() = delete;

    //
    // Visualizer registry. Only one visualizer (e.g., ASpRendererVisualizer or ASpProxyIdsComponentManagerVisualizer)
    // can be initialized in each world at a time. A visualizer calls terminateVisualizers(...) with its world before it
    // initializes, then calls registerVisualizer(...) with a function that terminates it. It must call unregisterVisualizer(...)
    // when it terminates, and before it is destroyed.
    //

    static void registerVisualizer(AActor* visualizer, const std::function<void()>& terminate_func);
    static void unregisterVisualizer(AActor* visualizer);
    static void terminateVisualizers(const UWorld* world);

    //
    // Scene texture names. Each name identifies a post-process material, i.e., /SpCore/Materials/PPM_<name> (see
    // editor/create_asset_m_ppm_materials.py), and is also used as the public name of a user scene texture that is
    // written by that material, see USpSceneCaptureComponent2D::UserSceneTextureNames and editor/create_asset_bp_camera_sensor_ust.py.
    //

    // Returns the name of the PPM_<name> material that reads scene_texture, e.g., "SpecularForLighting" for PPI_Specular.
    // The corresponding visualizer material is PPM_<name>_Visualizer, see editor/create_asset_m_ppm_visualizer_materials.py.
    static std::string getSceneTextureName(ESceneTextureId scene_texture);

    // Returns the scene textures that the PPM_<name> material reads, e.g., {PPI_WorldNormal} for "SpViewNormal". Path
    // tracing materials (e.g., "PathTracingRadiance") don't read any scene textures.
    static std::set<ESceneTextureId> getSceneTextures(const std::string& name);

    // Returns the path of the /SpCore/Materials/PPM_<name> material, e.g., "SceneDepth_Visualizer" returns the path of
    // PPM_SceneDepth_Visualizer.
    static std::string getMaterialPath(const std::string& name);

private:
    // The terminate function of every initialized visualizer, see registerVisualizer(...).
    inline static std::map<AActor*, std::function<void()>> s_terminate_funcs_;
};
