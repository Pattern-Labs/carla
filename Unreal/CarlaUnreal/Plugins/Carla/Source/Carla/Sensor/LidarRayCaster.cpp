#include "Carla/Sensor/LidarRayCaster.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "ChaosInterfaceWrapperCore.h"
#include "Chaos/ShapeInstance.h"
#include "HAL/IConsoleManager.h"
#include "Misc/ScopeLock.h"
#include "Physics/PhysicsInterfaceUtils.h"
#include <util/ue-header-guard-end.h>

#include <atomic>

static TAutoConsoleVariable<int32> CVarLidarCaster(
    TEXT("carla.Lidar.Caster"), 0,
    TEXT("Ray caster of ray_cast lidars: 0 engine line trace, 1 direct Chaos query, 2 Embree. ")
    TEXT("Semantic lidars, and scenes the selected caster cannot represent, use 0."));

static TAutoConsoleVariable<int32> CVarLidarCasterCompare(
    TEXT("carla.Lidar.CasterCompare"), 0,
    TEXT("1: also cast every ray of caster 1 or 2 with caster 0 and log their differences every 100 frames."));

ELidarCaster GetRequestedLidarCaster()
{
  switch (CVarLidarCaster.GetValueOnGameThread())
  {
    case 1: return ELidarCaster::DirectChaos;
    case 2: return ELidarCaster::Embree;
    default: return ELidarCaster::EngineTrace;
  }
}

bool IsLidarCasterCompareEnabled()
{
  return CVarLidarCasterCompare.GetValueOnAnyThread() != 0;
}

FLidarRay::FLidarRay(const FVector &InStart, const FVector &End)
  : Start(InStart)
{
  const FVector Delta = End - Start;
  const float DeltaSize = Delta.Size();
  LengthCm = FMath::IsNearlyZero(DeltaSize) ? 0.f : DeltaSize;
  Dir = LengthCm > 0.f ? (Delta / LengthCm) : FVector(1, 0, 0);
}

Chaos::Filter::FQueryFilterData MakeLidarQueryFilterData(ECollisionChannel TraceChannel, const FCollisionQueryParams &TraceParams)
{
  return CreateChaosQueryFilterData(TraceChannel, TraceParams.bTraceComplex,
      FCollisionResponseParams::DefaultResponseParam.CollisionResponse, TraceParams,
      FCollisionObjectQueryParams::DefaultObjectQueryParam, /*bMultitrace=*/false);
}

bool IsLidarBlockingShape(
    const Chaos::Filter::FQueryFilterData &FilterData,
    TConstArrayView<uint32> IgnoredOwnerIds,
    const Chaos::FPerShapeData &Shape)
{
  using Chaos::EFilterFlags;
  if (!Shape.GetQueryEnabled())
  {
    return false;
  }
  const Chaos::Filter::FCombinedShapeFilterData CombinedFilter = ChaosInterface::GetCombinedShapeFilterData(Shape);
  const Chaos::Filter::FShapeFilterData &ShapeFilter = CombinedFilter.GetShapeFilterData();
  const EFilterFlags CommonFlags = ShapeFilter.GetFlags() & FilterData.GetFlags();
  if (!EnumHasAnyFlags(CommonFlags, EFilterFlags::SimpleCollision | EFilterFlags::ComplexCollision))
  {
    return false;
  }
  if (FilterData.NarrowFilter(ShapeFilter) != Chaos::Filter::ENarrowFilterResult::Block)
  {
    return false;
  }
  return !IgnoredOwnerIds.Contains(CombinedFilter.GetInstanceData().GetOwnerId());
}

static std::atomic<int32> GLoggedLidarCasterOutliers{0};

void FLidarCasterComparison::Add(const FVector &Start, bool bFastHit, const FVector &FastImpactPoint, bool bEngineHit, const FHitResult &EngineHit)
{
  const FVector &EngineImpactPoint = EngineHit.ImpactPoint;
  ++Rays;
  if (bFastHit != bEngineHit)
  {
    ++(bFastHit ? FastOnlyHits : EngineOnlyHits);
    return;
  }
  if (!bFastHit)
  {
    return;
  }
  ++BothHits;
  const double DifferenceMm = FVector::Distance(FastImpactPoint, EngineImpactPoint) * 10.0;
  MaxDifferenceMm = FMath::Max(MaxDifferenceMm, DifferenceMm);
  DifferencesOver1Mm += DifferenceMm > 1.0;
  if (DifferenceMm > 1.0 && GLoggedLidarCasterOutliers++ < 50)
  {
    UE_LOG(LogCarla, Warning, TEXT("LIDAROUTLIER start %s fast range %.4f cm engine range %.4f cm at %s on %s"),
        *Start.ToString(), FVector::Distance(Start, FastImpactPoint), FVector::Distance(Start, EngineImpactPoint),
        *EngineImpactPoint.ToString(), *GetPathNameSafe(EngineHit.GetComponent()));
  }
  if (DifferenceHistogram.IsEmpty())
  {
    DifferenceHistogram.SetNumZeroed(HistogramBins);
  }
  ++DifferenceHistogram[FMath::Min(static_cast<int32>(DifferenceMm / HistogramBinMm), HistogramBins - 1)];
}

void FLidarCasterComparison::Merge(const FLidarCasterComparison &Other)
{
  Rays += Other.Rays;
  BothHits += Other.BothHits;
  FastOnlyHits += Other.FastOnlyHits;
  EngineOnlyHits += Other.EngineOnlyHits;
  DifferencesOver1Mm += Other.DifferencesOver1Mm;
  MaxDifferenceMm = FMath::Max(MaxDifferenceMm, Other.MaxDifferenceMm);
  if (Other.DifferenceHistogram.IsEmpty())
  {
    return;
  }
  if (DifferenceHistogram.IsEmpty())
  {
    DifferenceHistogram.SetNumZeroed(HistogramBins);
  }
  for (int32 Bin = 0; Bin < HistogramBins; ++Bin)
  {
    DifferenceHistogram[Bin] += Other.DifferenceHistogram[Bin];
  }
}

double FLidarCasterComparison::PercentileMm(double Fraction) const
{
  const uint64 Rank = static_cast<uint64>(FMath::CeilToDouble(Fraction * BothHits));
  uint64 Counted = 0;
  for (int32 Bin = 0; Bin < DifferenceHistogram.Num(); ++Bin)
  {
    Counted += DifferenceHistogram[Bin];
    if (Counted >= Rank)
    {
      return (Bin + 1) * HistogramBinMm;
    }
  }
  return 0.0;
}

FString FLidarCasterComparison::Summary() const
{
  return FString::Printf(
      TEXT("rays %llu both-hit %llu fast-only %llu engine-only %llu | impact distance mm: max %.4f p99.9 <= %.3f p99 <= %.3f over-1mm %llu"),
      Rays, BothHits, FastOnlyHits, EngineOnlyHits, MaxDifferenceMm, PercentileMm(0.999), PercentileMm(0.99), DifferencesOver1Mm);
}

static FCriticalSection GLidarCasterComparisonLock;
static FLidarCasterComparison GLidarCasterComparison;
static int32 GLidarCasterComparisonFrames = 0;

void AccumulateLidarCasterComparison(const FLidarCasterComparison &Comparison)
{
  FScopeLock Lock(&GLidarCasterComparisonLock);
  GLidarCasterComparison.Merge(Comparison);
}

void LogLidarCasterComparisonEvery100Frames()
{
  if (++GLidarCasterComparisonFrames < 100)
  {
    return;
  }
  GLidarCasterComparisonFrames = 0;
  FScopeLock Lock(&GLidarCasterComparisonLock);
  if (!IsLidarCasterCompareEnabled() || GLidarCasterComparison.RayCount() == 0)
  {
    return;
  }
  UE_LOG(LogCarla, Warning, TEXT("LIDARCOMPARE caster %d vs 0 over 100 frames: %s"),
      CVarLidarCaster.GetValueOnGameThread(), *GLidarCasterComparison.Summary());
  GLidarCasterComparison = FLidarCasterComparison();
}
