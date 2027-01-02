//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <vector>

#include <Containers/Array.h>
#include <Containers/UnrealString.h>        // FString
#include <Engine/EngineBaseTypes.h>         // ETickingGroup
#include <Engine/HitResult.h>
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>                   // uint64
#include <Math/Vector.h>
#include <Templates/Casts.h>
#include <UObject/ObjectMacros.h>           // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY
#include <UObject/WeakObjectPtrTemplates.h> // TWeakObjectPtr

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpActorHitManager.generated.h"

class USpStableNameComponent;

USTRUCT() // not intended to be Blueprint-accessible
struct FSpActorHitDesc
{
    GENERATED_BODY()

    UPROPERTY()
    FString SelfActor = "0x0";
    UPROPERTY()
    FString OtherActor = "0x0";
    UPROPERTY()
    FVector NormalImpulse = FVector::ZeroVector;
    UPROPERTY()
    FHitResult HitResult;

    // Optional debug info
    UPROPERTY()
    FString SelfActorPropertiesString;
    UPROPERTY()
    FString OtherActorPropertiesString;
};

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class ASpActorHitManager : public AActor
{
    GENERATED_BODY()
public:
    ASpActorHitManager()
    {
        SP_LOG_CURRENT_FUNCTION();

        PrimaryActorTick.bCanEverTick = true;
        PrimaryActorTick.bTickEvenWhenPaused = false;
        PrimaryActorTick.TickGroup = ETickingGroup::TG_PrePhysics;
    }

    ~ASpActorHitManager() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    // AActor interface
    void Tick(float delta_time) override
    {
        AActor::Tick(delta_time);
        actor_hit_descs_.clear(); // will be cleared during ETickingGroup::TG_PrePhysics, i.e., before any hit events happen for this frame
    }

    UFUNCTION()
    void SubscribeToActor(AActor* Actor) // not intended to be BlueprintCallable
    {
        SP_ASSERT(Unreal::isValid(Actor));
        Actor->OnActorHit.AddDynamic(this, &ASpActorHitManager::ActorHitHandler);
    }

    UFUNCTION()
    void UnsubscribeFromActor(AActor* Actor) // not intended to be BlueprintCallable
    {
        SP_ASSERT(Unreal::isValid(Actor));
        Actor->OnActorHit.RemoveDynamic(this, &ASpActorHitManager::ActorHitHandler);
    }

    UFUNCTION()
    TArray<FSpActorHitDesc> GetActorHitDescs(bool bIncludeDebugInfo = false) const // TArray<FSpActorHitDesc> not supported for BlueprintCallable
    {
        TArray<FSpActorHitDesc> actor_hit_descs;

        for (const auto& desc : actor_hit_descs_) {
            FSpActorHitDesc actor_hit_desc;

            AActor* self_actor = Unreal::toPtr(desc.self_actor_);
            SP_ASSERT(self_actor);
            actor_hit_desc.SelfActor = Unreal::toFString(UnrealUtils::toStringFromPtr(self_actor));
            if (bIncludeDebugInfo) {
                actor_hit_desc.SelfActorPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(self_actor));
            }

            AActor* other_actor = Unreal::toPtr(desc.other_actor_);
            actor_hit_desc.OtherActor = Unreal::toFString(UnrealUtils::toStringFromPtr(other_actor));
            if (bIncludeDebugInfo && other_actor) {
                actor_hit_desc.OtherActorPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(other_actor));
            }

            actor_hit_desc.NormalImpulse = desc.normal_impulse_;
            actor_hit_desc.HitResult     = desc.hit_result_;

            actor_hit_descs.Add(actor_hit_desc);
        }

        return actor_hit_descs;
    }

private:
    UFUNCTION()
    void ActorHitHandler(AActor* SelfActor, AActor* OtherActor, FVector NormalImpulse, const FHitResult& HitResult) // needs to be a UFUNCTION
    {
        SP_ASSERT(SelfActor);
        SP_ASSERT(OtherActor);

        ActorHitDesc actor_hit_desc;

        actor_hit_desc.self_actor_     = SelfActor;
        actor_hit_desc.other_actor_    = OtherActor;
        actor_hit_desc.normal_impulse_ = NormalImpulse;
        actor_hit_desc.hit_result_     = HitResult;

        actor_hit_descs_.push_back(actor_hit_desc);
    }

    struct ActorHitDesc
    {
        TWeakObjectPtr<AActor> self_actor_;
        TWeakObjectPtr<AActor> other_actor_;
        FVector normal_impulse_ = FVector::ZeroVector;
        FHitResult hit_result_;
    };

    std::vector<ActorHitDesc> actor_hit_descs_;
};
