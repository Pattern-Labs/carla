// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Sensor/CarlaLidarSubsystem.h"
#include "Carla.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Sensor/ChaosLidarRayCaster.h"
#include "Carla/Sensor/RayCastSemanticLidar.h"
#include "Carla/Sensor/SensorManager.h"

#include <util/ue-header-guard-begin.h>
#include "Async/ParallelFor.h"
#include "PhysicsEngine/PhysicsObjectExternalInterface.h"
#include <util/ue-header-guard-end.h>

static TAutoConsoleVariable<int32> CVarLidarBatch(
    TEXT("carla.Lidar.Batch"), 1,
    TEXT("Simulate multiple LiDARs in parallel (1) or one after another (0)."));

void UCarlaLidarSubsystem::Deinitialize()
{
  if (LidarSimulationTask.IsValid())
  {
    FTaskGraphInterface::Get().WaitUntilTaskCompletes(LidarSimulationTask);
    LidarSimulationTask = nullptr;
  }
  LidarsToSimulate.Empty();
  ActiveLidars.Empty();
  EmbreeScene.Reset();
  Super::Deinitialize();
}

void UCarlaLidarSubsystem::RegisterLidar(ARayCastSemanticLidar *Lidar)
{
  if (Lidar != nullptr)
  {
    ActiveLidars.AddUnique(Lidar);

    // Remove from FSensorManager so this subsystem is the sole manager of LiDAR ticking
    UCarlaEpisode* CurrentEpisode = UCarlaStatics::GetCurrentEpisode(GetWorld());
    if (CurrentEpisode != nullptr)
    {
      CurrentEpisode->GetSensorManager().DeRegisterSensor(Lidar);
    }
  }
}

void UCarlaLidarSubsystem::UnregisterLidar(ARayCastSemanticLidar *Lidar)
{
  ActiveLidars.Remove(Lidar);
  ActiveLidars.RemoveAll([](const TWeakObjectPtr<ARayCastSemanticLidar>& Ptr) { return !Ptr.IsValid(); });
}

void UCarlaLidarSubsystem::StartLidarSimulations(UWorld *World, [[maybe_unused]] float DeltaSeconds)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(UCarlaLidarSubsystem::StartLidarSimulations);

  if (World == nullptr || World->GetPhysicsScene() == nullptr || !HasActiveLidars())
  {
    return;
  }

  // Snapshot on the game thread; the task must not read ActiveLidars while the game thread can modify it.
  LidarsToSimulate.Reset();
  for (const TWeakObjectPtr<ARayCastSemanticLidar> &WeakLidar : ActiveLidars)
  {
    ARayCastSemanticLidar *Lidar = WeakLidar.Get();
    if (Lidar != nullptr && Lidar->IsReadyToTick())
    {
      LidarsToSimulate.Add(Lidar);
    }
  }

  if (LidarsToSimulate.Num() == 0)
  {
    return;
  }

  const bool bBatch = (CVarLidarBatch.GetValueOnGameThread() != 0) && (LidarsToSimulate.Num() > 1);
  const ELidarCaster RequestedCaster = GetRequestedLidarCaster();
  if (RequestedCaster != LoggedCaster)
  {
    UE_LOG(LogCarla, Warning, TEXT("carla.Lidar.Caster is now %d"), static_cast<int32>(RequestedCaster));
    LoggedCaster = RequestedCaster;
  }

  // Dispatch raycast simulation as a high-priority Task Graph job on worker threads.
  // Each LiDAR uses its own tick-interval delta, not the physics substep delta.
  LidarSimulationTask = FFunctionGraphTask::CreateAndDispatchWhenReady(
    [this, World, bBatch, RequestedCaster]()
    {
      TRACE_CPUPROFILER_EVENT_SCOPE(TaskGraphLidarSimulations);
      auto LockedPhysObject = FPhysicsObjectExternalInterface::LockRead(World->GetPhysicsScene());
      FrameCaster = RequestedCaster;
      if (FrameCaster == ELidarCaster::Embree && !UpdateEmbreeScene(*World))
      {
        FrameCaster = ELidarCaster::EngineTrace;
      }

      if (bBatch)
      {
        ParallelFor(LidarsToSimulate.Num(), [this](int32 Index)
        {
          ARayCastSemanticLidar *Lidar = LidarsToSimulate[Index];
          Lidar->SimulateLidar(Lidar->GetReadyToTickDeltaSeconds(), /*bLockPhysics=*/false);
        });
      }
      else
      {
        for (ARayCastSemanticLidar *Lidar : LidarsToSimulate)
        {
          Lidar->SimulateLidar(Lidar->GetReadyToTickDeltaSeconds(), /*bLockPhysics=*/false);
        }
      }

      FrameCaster = ELidarCaster::EngineTrace;
      LockedPhysObject.Release();
    },
    TStatId(),
    nullptr,
    ENamedThreads::AnyBackgroundHiPriTask
  );
}

TUniquePtr<ILidarRayCaster> UCarlaLidarSubsystem::MakeFastCaster(const ARayCastSemanticLidar &Lidar) const
{
  switch (FrameCaster)
  {
    case ELidarCaster::DirectChaos:
      return MakeUnique<FChaosLidarRayCaster>(*Lidar.GetWorld(), ARayCastSemanticLidar::TraceChannel, Lidar.MakeTraceParams());
    case ELidarCaster::Embree:
      return MakeUnique<FEmbreeLidarRayCaster>(*EmbreeScene);
    default:
      return nullptr;
  }
}

bool UCarlaLidarSubsystem::UpdateEmbreeScene(const UWorld &World)
{
  if (!EmbreeScene.IsValid())
  {
    EmbreeScene = MakeUnique<FEmbreeLidarScene>();
  }
  TArray<uint32> IgnoredOwnerIds;
  TArray<FVector> LidarLocations;
  for (const ARayCastSemanticLidar *Lidar : LidarsToSimulate)
  {
    IgnoredOwnerIds.Append(Lidar->MakeTraceParams().GetIgnoredSourceObjects());
    LidarLocations.Add(Lidar->GetActorLocation());
  }
  const Chaos::Filter::FQueryFilterData FilterData =
      MakeLidarQueryFilterData(ARayCastSemanticLidar::TraceChannel, LidarsToSimulate[0]->MakeTraceParams());
  return EmbreeScene->Update(*World.GetPhysicsScene(), FilterData, IgnoredOwnerIds, LidarLocations);
}

void UCarlaLidarSubsystem::FinishLidarSimulations(UWorld *World, [[maybe_unused]] float DeltaSeconds)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(UCarlaLidarSubsystem::FinishLidarSimulations);

  if (LidarSimulationTask.IsValid())
  {
    FTaskGraphInterface::Get().WaitUntilTaskCompletes(LidarSimulationTask);
    LidarSimulationTask = nullptr;
  }

  // Streaming and ROS2 publishing stay on the game thread.
  {
    TRACE_CPUPROFILER_EVENT_SCOPE(LidarSendData);
    for (ARayCastSemanticLidar *Lidar : LidarsToSimulate)
    {
      if (IsValid(Lidar))
      {
        Lidar->SendData(Lidar->GetReadyToTickDeltaSeconds());
        Lidar->ClearReadyToTick();
      }
    }
  }
  LogLidarCasterComparisonEvery100Frames();
  LidarsToSimulate.Reset();
}
