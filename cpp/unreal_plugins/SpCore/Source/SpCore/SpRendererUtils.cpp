//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpRendererUtils.h"

#include <functional> // std::function
#include <map>
#include <set>
#include <string>
#include <vector>

#include <Engine/World.h>           // UWorld
#include <GameFramework/Actor.h>
#include <MaterialSceneTextureId.h> // ESceneTextureId

#include "SpCore/Assert.h"
#include "SpCore/Std.h"

// See editor/create_asset_m_ppm_materials.py and editor/create_asset_m_ppm_visualizer_materials.py.
static const std::map<ESceneTextureId, std::string> s_scene_texture_names = {
    {PPI_AmbientOcclusion,     "AmbientOcclusion"},
    {PPI_Anisotropy,           "Anisotropy"},
    {PPI_StoredBaseColor,      "BaseColorAsStoredInGBuffer"},
    {PPI_BaseColor,            "BaseColorForLighting"},
    {PPI_CustomDepth,          "CustomDepth"},
    {PPI_CustomStencil,        "CustomStencil"},
    {PPI_DiffuseColor,         "DiffuseColor"},
    {PPI_MaterialAO,           "MaterialAO"},
    {PPI_Metallic,             "Metallic"},
    {PPI_Opacity,              "Opacity"},
    {PPI_PostProcessInput0,    "PostProcessInput0"},
    {PPI_PostProcessInput1,    "PostProcessInput1"},
    {PPI_PostProcessInput2,    "PostProcessInput2"},
    {PPI_PostProcessInput3,    "PostProcessInput3"},
    {PPI_PostProcessInput4,    "PostProcessInput4"},
    {PPI_PostProcessInput5,    "PostProcessInput5"},
    {PPI_PostProcessInput6,    "PostProcessInput6"},
    {PPI_Roughness,            "Roughness"},
    {PPI_SceneDepth,           "SceneDepth"},
    {PPI_SeparateTranslucency, "SeparateTranslucency"},
    {PPI_ShadingModelColor,    "ShadingModelColor"},
    {PPI_ShadingModelID,       "ShadingModelID"},
    {PPI_StoredSpecular,       "SpecularAsStoredInGBuffer"},
    {PPI_SpecularColor,        "SpecularColor"},
    {PPI_Specular,             "SpecularForLighting"},
    {PPI_SubsurfaceColor,      "SubsurfaceColor"},
    {PPI_Velocity,             "Velocity"},
    {PPI_WorldNormal,          "WorldNormal"},
    {PPI_WorldTangent,         "WorldTangent"}};

// The scene textures that each material that isn't in s_scene_texture_names reads, see editor/create_asset_m_ppm_materials.py.
// PPM_SpDepthMeters and PPM_SpWorldPosition read the post-process WorldPosition expression, which is computed from scene
// depth.
static const std::map<std::string, std::set<ESceneTextureId>> s_custom_material_scene_textures = {
    {"PathTracingAlbedo",           {}},
    {"PathTracingDenoisedRadiance", {}},
    {"PathTracingNormal",           {}},
    {"PathTracingRadiance",         {}},
    {"PathTracingVariance",         {}},
    {"SpDepthMeters",               {PPI_SceneDepth}},
    {"SpViewNormal",                {PPI_WorldNormal}},
    {"SpWorldPosition",             {PPI_SceneDepth}}};

void SpRendererUtils::registerVisualizer(AActor* visualizer, const std::function<void()>& terminate_func)
{
    SP_ASSERT(visualizer);
    SP_ASSERT(terminate_func);
    Std::insert(s_terminate_funcs_, visualizer, terminate_func);
}

void SpRendererUtils::unregisterVisualizer(AActor* visualizer)
{
    SP_ASSERT(visualizer);
    Std::remove(s_terminate_funcs_, visualizer);
}

void SpRendererUtils::terminateVisualizers(const UWorld* world)
{
    SP_ASSERT(world);

    // Each visualizer unregisters itself when it terminates, which destroys its terminate function, so we iterate over
    // a copy of the registered visualizers, and we call a copy of each terminate function.
    std::vector<AActor*> visualizers = Std::keys(s_terminate_funcs_);
    for (AActor* visualizer : visualizers) {
        if (visualizer->GetWorld() == world) {
            SP_ASSERT(Std::containsKey(s_terminate_funcs_, visualizer));
            std::function<void()> terminate_func = s_terminate_funcs_.at(visualizer);
            terminate_func();
            SP_ASSERT(!Std::containsKey(s_terminate_funcs_, visualizer));
        }
    }
}

std::string SpRendererUtils::getSceneTextureName(ESceneTextureId scene_texture)
{
    SP_ASSERT(Std::containsKey(s_scene_texture_names, scene_texture));
    return s_scene_texture_names.at(scene_texture);
}

std::set<ESceneTextureId> SpRendererUtils::getSceneTextures(const std::string& name)
{
    if (Std::containsKey(s_custom_material_scene_textures, name)) {
        return s_custom_material_scene_textures.at(name);
    }

    for (auto& [scene_texture, scene_texture_name] : s_scene_texture_names) {
        if (scene_texture_name == name) {
            return {scene_texture};
        }
    }

    SP_ASSERT(false);
    return {};
}

std::string SpRendererUtils::getMaterialPath(const std::string& name)
{
    std::string material_name = "PPM_" + name;
    return "/SpCore/Materials/" + material_name + "." + material_name;
}
