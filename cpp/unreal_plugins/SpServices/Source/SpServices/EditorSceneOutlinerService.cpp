//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpServices/EditorSceneOutlinerService.h"

#include <memory> // std::make_unique

#include "SpCore/Assert.h"

std::unique_ptr<EditorSceneOutlinerService> EditorSceneOutlinerService::create()
{
    std::unique_ptr<EditorSceneOutlinerService> service = std::make_unique<EditorSceneOutlinerService>();
    SP_ASSERT(service);
    return service;
}
