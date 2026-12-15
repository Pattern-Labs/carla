#pragma once

#include "Carla/Sensor/LidarRayCaster.h"

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Templates/UniquePtr.h"
#include <util/ue-header-guard-end.h>

class FPhysScene_Chaos;

/**
 * Caster 2 of carla.Lidar.Caster: an Embree copy of the shapes of a Chaos scene that block the lidar trace,
 * one Embree geometry per unique Chaos geometry, placed by instances.
 */
class FEmbreeLidarScene
{
public:
  FEmbreeLidarScene();

  ~FEmbreeLidarScene();

  /**
   * Brings the copy up to date with the game-thread physics data; call under the physics read lock, never during Cast.
   * @param IgnoredOwnerIds unique ids of the actors whose shapes the lidars skip.
   * @param LidarLocations world locations of the lidars about to cast; the single-precision frame stays near them.
   * @return whether the copy represents the scene; if not, the lidars must cast with caster 0.
   */
  bool Update(
      const FPhysScene_Chaos &PhysScene,
      const Chaos::Filter::FQueryFilterData &FilterData,
      TConstArrayView<uint32> IgnoredOwnerIds,
      TConstArrayView<FVector> LidarLocations);

  /** Thread safe between updates. */
  bool Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const;

private:
  class FImpl;
  TUniquePtr<FImpl> Impl;
};

/** Casts one lidar's rays in a scene the subsystem updated this frame. */
class FEmbreeLidarRayCaster final : public ILidarRayCaster
{
public:
  explicit FEmbreeLidarRayCaster(const FEmbreeLidarScene &InScene) : Scene(InScene) {}

  bool Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const override { return Scene.Cast(Ray, OutImpactPoint); }

private:
  const FEmbreeLidarScene &Scene;
};
