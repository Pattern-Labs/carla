#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "CollisionQueryParams.h"
#include "Engine/EngineTypes.h"
#include "Engine/HitResult.h"
#include "Chaos/CollisionFilterData.h"
#include <util/ue-header-guard-end.h>

namespace Chaos { class FPerShapeData; }

/** The ray casters selectable with the console variable carla.Lidar.Caster. */
enum class ELidarCaster : int32
{
  EngineTrace = 0,
  DirectChaos = 1,
  Embree = 2,
};

/** The caster carla.Lidar.Caster asks for; read it on the game thread. */
ELidarCaster GetRequestedLidarCaster();

/** Whether carla.Lidar.CasterCompare asks to check every ray of a fast caster against caster 0. */
bool IsLidarCasterCompareEnabled();

/** A ray as UWorld::ParallelLineTraceSingleByChannel casts it: unit direction and a single-precision length. */
struct FLidarRay
{
  FLidarRay(const FVector &InStart, const FVector &End);

  FVector Start;
  FVector Dir;
  float LengthCm;
};

/** Casts single lidar rays against the geometry that blocks the lidar's trace channel. */
class ILidarRayCaster
{
public:
  virtual ~ILidarRayCaster() = default;

  /** @return whether the ray hits; if so, OutImpactPoint is the world hit point. */
  virtual bool Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const = 0;
};

/** The query filter the engine builds for a single line trace with these parameters. */
Chaos::Filter::FQueryFilterData MakeLidarQueryFilterData(ECollisionChannel TraceChannel, const FCollisionQueryParams &TraceParams);

/**
 * Whether a single line trace with FilterData stops at Shape, as FCollisionQueryFilterCallback::PreFilter decides.
 * @param IgnoredOwnerIds unique ids of the actors whose shapes the trace skips.
 */
bool IsLidarBlockingShape(
    const Chaos::Filter::FQueryFilterData &FilterData,
    TConstArrayView<uint32> IgnoredOwnerIds,
    const Chaos::FPerShapeData &Shape);

/** Agreement between a fast caster and caster 0 over the same rays. */
class FLidarCasterComparison
{
public:
  /** Adds one ray; logs the first rays whose impact points differ by more than 1 mm. */
  void Add(const FVector &Start, bool bFastHit, const FVector &FastImpactPoint, bool bEngineHit, const FHitResult &EngineHit);

  void Merge(const FLidarCasterComparison &Other);

  FString Summary() const;

  uint64 RayCount() const { return Rays; }

private:
  static constexpr double HistogramBinMm = 0.001;
  static constexpr int32 HistogramBins = 10000;

  double PercentileMm(double Fraction) const;

  uint64 Rays = 0;
  uint64 BothHits = 0;
  uint64 FastOnlyHits = 0;
  uint64 EngineOnlyHits = 0;
  uint64 DifferencesOver1Mm = 0;
  double MaxDifferenceMm = 0.0;
  /** Impact point distances of rays both casters hit; the last bin holds everything beyond the histogram. */
  TArray<uint64> DifferenceHistogram;
};

/** Adds one lidar channel's comparison to the one LogLidarCasterComparisonEvery100Frames logs. */
void AccumulateLidarCasterComparison(const FLidarCasterComparison &Comparison);

/** Call once per simulated frame; every 100 calls, logs the accumulated comparison if it saw rays and resets it. */
void LogLidarCasterComparisonEvery100Frames();
