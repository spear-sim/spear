//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpProxyIdDesc.h"

#include <Components/ActorComponent.h>
#include <GameFramework/Actor.h>
#include <Materials/MaterialInterface.h>

#include "SpCore/Assert.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

void FSpProxyIdDesc::setComponent(const UActorComponent* component, bool include_debug_info)
{
    SP_ASSERT(Unreal::isValid(component));
    Component           = Unreal::toFString(UnrealUtils::toStringFromPtr(component));
    ComponentStableName = Unreal::toFString(UnrealUtils::getStableName(component));
    ComponentUnrealName = Unreal::toFString(Unreal::getUnrealName(component));
    if (include_debug_info) {
        ComponentPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(component));
    }
}

void FSpProxyIdDesc::setMaterial(const UMaterialInterface* material, bool include_debug_info)
{
    SP_ASSERT(Unreal::isValid(material));
    Material           = Unreal::toFString(UnrealUtils::toStringFromPtr(material));
    MaterialUnrealName = Unreal::toFString(Unreal::getUnrealName(material));
    if (include_debug_info) {
        MaterialPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(material));
    }
}

void FSpProxyIdDesc::setActor(const AActor* actor, bool include_debug_info)
{
    SP_ASSERT(Unreal::isValid(actor));
    Actor               = Unreal::toFString(UnrealUtils::toStringFromPtr(actor));
    ActorStableName     = Unreal::toFString(UnrealUtils::getStableName(actor, false)); // include_unreal_id=false
    ActorUnrealIdString = Unreal::toFString(Unreal::getUnrealIdString(actor));
    if (include_debug_info) {
        ActorPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(actor));
    }
}
