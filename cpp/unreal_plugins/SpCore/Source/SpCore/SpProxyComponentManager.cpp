//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpProxyComponentManager.h"

#include <Engine/EngineBaseTypes.h> // ETickingGroup
#include <Engine/EngineTypes.h>     // EEndPlayReason
#include <GameFramework/Actor.h>

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/SpStableNameManager.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

ASpProxyComponentManager::ASpProxyComponentManager()
{
    SP_LOG_CURRENT_FUNCTION();

    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bTickEvenWhenPaused = true;
    PrimaryActorTick.TickGroup = ETickingGroup::TG_PrePhysics;

    SpStableNameComponent = UnrealUtils::createComponentInsideOwnerConstructor<USpStableNameComponent>(this, "sp_stable_name_component");
    SP_ASSERT(SpStableNameComponent);
}

ASpProxyComponentManager::~ASpProxyComponentManager()
{
    SP_LOG_CURRENT_FUNCTION();
}

void ASpProxyComponentManager::BeginPlay()
{
    SP_LOG_CURRENT_FUNCTION();

    AActor::BeginPlay();

    // If we're in a PIE world and our editor world counterpart is initialized, it means the user called Initialize() in
    // the editor, then pressed play to initiate a PIE session. In this case, we need to defer initialization to
    // Tick(...) because some actors in the PIE session might not be initialized yet. bIsInitialized is transient, so it
    // isn't saved with the level, but this means it isn't duplicated into the PIE world either, so we check our
    // counterpart instead.
    ASpProxyComponentManager* editor_world_counterpart = Unreal::getEditorWorldCounterpartActor(this);
    if (editor_world_counterpart && editor_world_counterpart->IsInitialized()) {
        request_reinitialize_ = true;
    }
}

void ASpProxyComponentManager::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    SP_LOG_CURRENT_FUNCTION();

    Terminate();
    AActor::EndPlay(end_play_reason);
}

void ASpProxyComponentManager::Destroyed()
{
    SP_LOG_CURRENT_FUNCTION();

    // In the editor, deleting an actor that hasn't begun play calls Destroyed(), but not EndPlay(...), and BeginDestroy()
    // isn't called until the next garbage collection, so we would stay initialized until then (e.g., a visualizer would
    // keep rendering the viewport). So we terminate here, while our components are still registered.
    Terminate();
    AActor::Destroyed();
}

void ASpProxyComponentManager::Tick(float delta_time)
{
    AActor::Tick(delta_time);

    //
    // We must take care to handle the case where an ASpProxyComponentManager actor in the editor world has
    // already been initialized, and we press play in the editor. In this case, BeginPlay() requests
    // re-initialization, because the internal state of the ASpProxyComponentManager isn't duplicated into the PIE
    // world. Proxy components are marked as transient, so they are not duplicated into the PIE world either. So we
    // re-initialize here and create new proxy components in the PIE world. We can't do this re-initialization step in
    // BeginPlay() because there might be some actors and components that haven't been created yet.
    //

    if (request_reinitialize_) {
        request_reinitialize_ = false;
        Terminate(); // no-op unless Initialize() has already been called in the PIE world
        Initialize();
    } else if (IsInitialized() && bUpdateProxyIdsEveryTick) {
        getProxyComponentManager()->update();
    }
}

void ASpProxyComponentManager::Initialize()
{
    if (IsInitialized()) {
        return;
    }

    initializeImpl();
}

void ASpProxyComponentManager::Terminate()
{
    if (!IsInitialized()) {
        return;
    }

    terminateImpl();
}

void ASpProxyComponentManager::Update()
{
    if (!IsInitialized()) {
        return;
    }

    getProxyComponentManager()->update();
}

void ASpProxyComponentManager::Rebuild()
{
    if (!IsInitialized()) {
        return;
    }

    getProxyComponentManager()->rebuild();
}

void ASpProxyComponentManager::initializeImpl()
{
    initialized_ = true;
    bIsInitialized = true;
    getProxyComponentManager()->initialize();
}

void ASpProxyComponentManager::terminateImpl()
{
    getProxyComponentManager()->terminate();
    initialized_ = false;
    bIsInitialized = false;
}
