#pragma once

#include "Carla/Sensor/LidarRayCaster.h"

#include <util/ue-header-guard-begin.h>
#include "Chaos/ISpatialAcceleration.h"
#include "Chaos/ParticleHandle.h"
#include <util/ue-header-guard-end.h>

class UWorld;

/**
 * Caster 1 of carla.Lidar.Caster: walks the game-thread Chaos acceleration structure with the narrow phase
 * of the engine's single line trace, without its per-ray filter setup and hit conversion.
 * Construct and cast under the physics scene's read lock.
 */
class FChaosLidarRayCaster final : public ILidarRayCaster
{
public:
  FChaosLidarRayCaster(const UWorld &World, ECollisionChannel TraceChannel, const FCollisionQueryParams &TraceParams);

  bool Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const override;

private:
  friend class FChaosLidarVisitor;

  const Chaos::ISpatialAcceleration<Chaos::FAccelerationStructureHandle, Chaos::FReal, 3> *SpatialAcceleration;
  Chaos::Filter::FQueryFilterData FilterData;
  TArray<uint32, TInlineAllocator<4>> IgnoredOwnerIds;
};
