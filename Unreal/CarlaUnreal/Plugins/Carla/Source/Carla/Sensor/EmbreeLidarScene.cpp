#include "Carla/Sensor/EmbreeLidarScene.h"
#include "Carla.h"

#if defined(USE_EMBREE) && USE_EMBREE

#include <util/ue-header-guard-begin.h>
#include "Chaos/Box.h"
#include "Chaos/Convex.h"
#include "Chaos/HeightField.h"
#include "Chaos/ImplicitObjectScaled.h"
#include "Chaos/ImplicitObjectTransformed.h"
#include "Chaos/ImplicitObjectUnion.h"
#include "Chaos/ISpatialAcceleration.h"
#include "Chaos/ParticleHandle.h"
#include "Chaos/ShapeInstance.h"
#include "Chaos/TriangleMeshImplicitObject.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Async/ParallelFor.h"
#include <util/ue-header-guard-end.h>

#include <embree4/rtcore.h>

#include <cmath>
#include <limits>

namespace
{

constexpr double RebaseDistanceCm = 500.0 * 100.0;

/** Embree's single-precision hit is re-measured by Chaos in double over this stretch of the ray around it. */
constexpr double RefineBeforeHitCm = 50.0;
constexpr double RefineAfterHitCm = 1.0;

using FAccelerationPayload = Chaos::FAccelerationStructureHandle;

/** The two top-level scenes: bodies Chaos simulates as static change rarely, the others every frame. */
enum ETopScene : int32
{
  StaticTop = 0,
  DynamicTop = 1,
  TopSceneCount = 2,
};

/** A Chaos geometry without union, transform, scale or instance wrappers, and the Embree instance placing it. */
struct FPlacedLeaf
{
  const Chaos::FImplicitObject *Leaf;
  FMatrix LeafToParticle;
  unsigned InstanceId = RTC_INVALID_GEOMETRY_ID;
};

using FPlacedLeaves = TArray<FPlacedLeaf, TInlineAllocator<2>>;

/** What a top-level instance places, in double precision, indexed by its Embree instance id. */
struct FInstanceRecord
{
  const Chaos::FImplicitObject *Leaf = nullptr;
  FMatrix WorldToLeaf;
};

/** @return false if Implicit holds a geometry without bounds, which this scene cannot copy. */
bool CollectLeaves(const Chaos::FImplicitObject &Implicit, const FMatrix &ToParticle, FPlacedLeaves &Leaves)
{
  using namespace Chaos;
  if (const FImplicitObjectUnion *Union = Implicit.AsA<FImplicitObjectUnion>())
  {
    for (const FImplicitObjectPtr &Child : Union->GetObjects())
    {
      if (!CollectLeaves(*Child, ToParticle, Leaves))
      {
        return false;
      }
    }
    return true;
  }
  if (const TImplicitObjectTransformed<FReal, 3> *Transformed = Implicit.GetObject<TImplicitObjectTransformed<FReal, 3>>())
  {
    return CollectLeaves(*Transformed->GetTransformedObject(), Transformed->GetTransform().ToMatrixWithScale() * ToParticle, Leaves);
  }
  if (const FImplicitObjectScaled *Scaled = Implicit.AsA<FImplicitObjectScaled>())
  {
    return CollectLeaves(*Scaled->GetInnerObject().Get(), FScaleMatrix(Scaled->GetScale()) * ToParticle, Leaves);
  }
  if (const FImplicitObjectInstanced *Instanced = Implicit.AsA<FImplicitObjectInstanced>())
  {
    return CollectLeaves(*Instanced->GetInnerObject().Get(), ToParticle, Leaves);
  }
  if (!Implicit.HasBoundingBox())
  {
    return false;
  }
  Leaves.Add({&Implicit, ToParticle});
  return true;
}

/** Chaos skips mesh triangles facing away from the ray when the mesh is not double sided; Embree sees the instance-local ray here. */
void CullBackFaces(const RTCFilterFunctionNArguments *Args)
{
  for (unsigned Index = 0; Index < Args->N; ++Index)
  {
    const float DirDotNormal =
        RTCRayN_dir_x(Args->ray, Args->N, Index) * RTCHitN_Ng_x(Args->hit, Args->N, Index) +
        RTCRayN_dir_y(Args->ray, Args->N, Index) * RTCHitN_Ng_y(Args->hit, Args->N, Index) +
        RTCRayN_dir_z(Args->ray, Args->N, Index) * RTCHitN_Ng_z(Args->hit, Args->N, Index);
    if (DirDotNormal > 0.f)
    {
      Args->valid[Index] = 0;
    }
  }
}

float RoundDown(double Value) { return std::nextafter(static_cast<float>(Value), -std::numeric_limits<float>::infinity()); }
float RoundUp(double Value) { return std::nextafter(static_cast<float>(Value), std::numeric_limits<float>::infinity()); }

void BoundChaosLeaf(const RTCBoundsFunctionArguments *Args)
{
  const Chaos::FAABB3 Bounds = static_cast<const Chaos::FImplicitObject *>(Args->geometryUserPtr)->BoundingBox();
  *Args->bounds_o = RTCBounds{
      RoundDown(Bounds.Min().X), RoundDown(Bounds.Min().Y), RoundDown(Bounds.Min().Z), 0.f,
      RoundUp(Bounds.Max().X), RoundUp(Bounds.Max().Y), RoundUp(Bounds.Max().Z), 0.f};
}

/** Intersects with the leaf's own Chaos raycast, in double precision from the instance-local ray. */
void IntersectChaosLeaf(const RTCIntersectFunctionNArguments *Args)
{
  check(Args->N == 1);
  if (Args->valid[0] == 0)
  {
    return;
  }
  RTCRayN *Ray = RTCRayHitN_RayN(Args->rayhit, 1);
  RTCHitN *Hit = RTCRayHitN_HitN(Args->rayhit, 1);
  const FVector Start(RTCRayN_org_x(Ray, 1, 0), RTCRayN_org_y(Ray, 1, 0), RTCRayN_org_z(Ray, 1, 0));
  const FVector ScaledDir(RTCRayN_dir_x(Ray, 1, 0), RTCRayN_dir_y(Ray, 1, 0), RTCRayN_dir_z(Ray, 1, 0));
  const double LocalCmPerRayUnit = ScaledDir.Size();
  if (LocalCmPerRayUnit <= 0.0)
  {
    return;
  }
  Chaos::FReal Time = 0.0;
  Chaos::FVec3 Position, Normal;
  int32 FaceIndex = INDEX_NONE;
  const Chaos::FImplicitObject *Leaf = static_cast<const Chaos::FImplicitObject *>(Args->geometryUserPtr);
  if (!Leaf->Raycast(Start, ScaledDir / LocalCmPerRayUnit, RTCRayN_tfar(Ray, 1, 0) * LocalCmPerRayUnit, /*Thickness=*/0.0,
          Time, Position, Normal, FaceIndex))
  {
    return;
  }
  const float RayTime = static_cast<float>(Time / LocalCmPerRayUnit);
  if (RayTime < RTCRayN_tnear(Ray, 1, 0) || RayTime > RTCRayN_tfar(Ray, 1, 0))
  {
    return;
  }
  RTCRayN_tfar(Ray, 1, 0) = RayTime;
  RTCHitN_Ng_x(Hit, 1, 0) = Normal.X;
  RTCHitN_Ng_y(Hit, 1, 0) = Normal.Y;
  RTCHitN_Ng_z(Hit, 1, 0) = Normal.Z;
  RTCHitN_u(Hit, 1, 0) = 0.f;
  RTCHitN_v(Hit, 1, 0) = 0.f;
  RTCHitN_primID(Hit, 1, 0) = Args->primID;
  RTCHitN_geomID(Hit, 1, 0) = Args->geomID;
  RTCHitN_instID(Hit, 1, 0, 0) = Args->context->instID[0];
}

void LogEmbreeError([[maybe_unused]] void *UserPtr, RTCError Code, const char *Message)
{
  UE_LOG(LogCarla, Error, TEXT("Embree error %d: %hs"), static_cast<int32>(Code), Message);
}

/** Visits every particle the acceleration structure holds whose shapes may pass FilterData. */
class FParticleCollector final : public Chaos::ISpatialVisitor<FAccelerationPayload, Chaos::FReal>
{
public:
  FParticleCollector(const Chaos::Filter::FQueryFilterData &InFilterData, TFunctionRef<void(const Chaos::FGeometryParticle &)> InVisit)
    : FilterData(InFilterData), Visit(InVisit) {}

  bool Overlap(const Chaos::TSpatialVisitorData<FAccelerationPayload> &Instance) override
  {
    const Chaos::FGeometryParticle *Particle = Instance.Payload.GetExternalGeometryParticle_ExternalThread();
    if (Particle != nullptr && Particle->UniqueIdx() == Instance.Payload.UniqueIdx())
    {
      Visit(*Particle);
    }
    return true;
  }

  bool Raycast(const Chaos::TSpatialVisitorData<FAccelerationPayload> &Instance, Chaos::FQueryFastData &CurData) override { return true; }

  bool Sweep(const Chaos::TSpatialVisitorData<FAccelerationPayload> &Instance, Chaos::FQueryFastData &CurData) override { return true; }

  bool PrePreFilter(const FAccelerationPayload &Payload) const override { return Payload.PrePreFilter(FilterData); }

private:
  const Chaos::Filter::FQueryFilterData &FilterData;
  TFunctionRef<void(const Chaos::FGeometryParticle &)> Visit;
};

} // namespace

/** Which of a particle's shapes block lidars, and whether a lidar owns one of the blocking shapes. */
struct FShapeBlocking
{
  TArray<bool, TInlineAllocator<4>> ShapeBlocks;
  bool bLidarOwnsBlockingShape = false;

  bool operator==(const FShapeBlocking &Other) const
  {
    return ShapeBlocks == Other.ShapeBlocks && bLidarOwnsBlockingShape == Other.bLidarOwnsBlockingShape;
  }
};

FShapeBlocking ComputeShapeBlocking(
    const Chaos::FGeometryParticle &Particle,
    const Chaos::Filter::FQueryFilterData &FilterData,
    TConstArrayView<uint32> IgnoredOwnerIds)
{
  FShapeBlocking Blocking;
  for (const TUniquePtr<Chaos::FPerShapeData> &Shape : Particle.ShapesArray())
  {
    const bool bBlocksAnyLidar = IsLidarBlockingShape(FilterData, {}, *Shape);
    Blocking.ShapeBlocks.Add(bBlocksAnyLidar);
    Blocking.bLidarOwnsBlockingShape |= bBlocksAnyLidar && !IsLidarBlockingShape(FilterData, IgnoredOwnerIds, *Shape);
  }
  return Blocking;
}

ETopScene TopSceneOf(const Chaos::FGeometryParticle &Particle)
{
  return Particle.ObjectState() == Chaos::EObjectStateType::Static ? StaticTop : DynamicTop;
}

class FEmbreeLidarScene::FImpl
{
public:
  FImpl();

  ~FImpl();

  bool Update(
      const FPhysScene_Chaos &PhysScene,
      const Chaos::Filter::FQueryFilterData &FilterData,
      TConstArrayView<uint32> IgnoredOwnerIds,
      TConstArrayView<FVector> LidarLocations);

  bool Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const;

private:
  struct FLeafScene
  {
    RTCScene Scene = nullptr;
    int32 Users = 0;
  };

  struct FBody
  {
    const Chaos::FGeometryParticle *Particle = nullptr;
    /** Keeps the particle's geometry, and so every leaf pointer below, alive while Embree copies it. */
    Chaos::FImplicitObjectPtr Geometry;
    Chaos::FVec3 X;
    Chaos::FRotation3 R;
    FShapeBlocking Blocking;
    ETopScene Top = StaticTop;
    bool bRepresentable = true;
    uint64 SeenInUpdate = 0;
    FPlacedLeaves Leaves;
  };

  /** Statistics of the leaf geometries built, for the log. */
  struct FLeafCounts
  {
    int32 TriangleMeshes = 0;
    int32 HeightFields = 0;
    int32 Convexes = 0;
    int32 Boxes = 0;
    int32 ChaosAnalytic = 0;
    int64 Triangles = 0;
  };

  /** Thread safe: reads only. */
  static bool IsInSync(const FBody &Body, const Chaos::FGeometryParticle &Particle, const FShapeBlocking &Blocking);

  void SyncBody(const Chaos::FGeometryParticle &Particle, const Chaos::Filter::FQueryFilterData &FilterData, TConstArrayView<uint32> IgnoredOwnerIds);

  void KeepFrameNear(TConstArrayView<FVector> LidarLocations);

  void AddInstances(FBody &Body);

  void PlaceInstances(FBody &Body);

  void RemoveInstances(FBody &Body);

  void SetInstanceTransform(RTCGeometry Instance, const FMatrix &LeafToWorld) const;

  RTCScene AcquireLeafScene(const Chaos::FImplicitObject &Leaf);

  void ReleaseLeafScene(const Chaos::FImplicitObject &Leaf);

  RTCScene MakeLeafScene(const Chaos::FImplicitObject &Leaf);

  RTCScene MakeTriangleScene(const TArray<FVector3f> &Vertices, const TArray<uint32> &Indices, bool bCullBackFaces);

  RTCScene CommitLeafGeometry(RTCGeometry Geometry);

  void RecordInstance(ETopScene Top, unsigned InstanceId, const Chaos::FImplicitObject *Leaf, const FMatrix &LeafToWorld);

  double RefineHitTime(const FInstanceRecord &Instance, const FLidarRay &Ray, double EmbreeTime) const;

  void LogTimings(double SyncMs, double CommitMs, bool bCommittedStatic);

  RTCDevice Device = nullptr;
  RTCScene TopScenes[TopSceneCount] = {};
  bool bTopSceneDirty[TopSceneCount] = {};
  TArray<FInstanceRecord> InstanceRecords[TopSceneCount];
  TMap<const Chaos::FImplicitObject *, FLeafScene> LeafScenes;
  TMap<int32, FBody> Bodies;
  int32 UnrepresentableBodies = 0;
  bool bLoggedUnrepresentable = false;
  /** World location of the single-precision frame Embree traces in. */
  FVector FrameOrigin = FVector::ZeroVector;
  bool bHasFrameOrigin = false;
  uint64 UpdateCount = 0;
  int32 InstanceCount = 0;
  FLeafCounts LeafCounts;
  double SyncMsSum = 0.0, SyncMsMax = 0.0, CommitMsSum = 0.0, CommitMsMax = 0.0;
  int32 StaticCommits = 0, TimedUpdates = 0;
};

FEmbreeLidarScene::FImpl::FImpl()
{
  Device = rtcNewDevice(nullptr);
  rtcSetDeviceErrorFunction(Device, &LogEmbreeError, nullptr);
  for (int32 Top = 0; Top < TopSceneCount; ++Top)
  {
    TopScenes[Top] = rtcNewScene(Device);
    rtcSetSceneFlags(TopScenes[Top], RTC_SCENE_FLAG_ROBUST);
  }
  rtcSetSceneFlags(TopScenes[DynamicTop], RTC_SCENE_FLAG_ROBUST | RTC_SCENE_FLAG_DYNAMIC);
  rtcSetSceneBuildQuality(TopScenes[DynamicTop], RTC_BUILD_QUALITY_LOW);
  for (int32 Top = 0; Top < TopSceneCount; ++Top)
  {
    rtcCommitScene(TopScenes[Top]);
  }
}

FEmbreeLidarScene::FImpl::~FImpl()
{
  for (int32 Top = 0; Top < TopSceneCount; ++Top)
  {
    rtcReleaseScene(TopScenes[Top]);
  }
  for (const TPair<const Chaos::FImplicitObject *, FLeafScene> &Leaf : LeafScenes)
  {
    rtcReleaseScene(Leaf.Value.Scene);
  }
  rtcReleaseDevice(Device);
}

bool FEmbreeLidarScene::FImpl::Update(
    const FPhysScene_Chaos &PhysScene,
    const Chaos::Filter::FQueryFilterData &FilterData,
    TConstArrayView<uint32> IgnoredOwnerIds,
    TConstArrayView<FVector> LidarLocations)
{
  const Chaos::ISpatialAcceleration<FAccelerationPayload, Chaos::FReal, 3> *Acceleration = PhysScene.GetSpacialAcceleration();
  if (Acceleration == nullptr)
  {
    return false;
  }
  const double StartSeconds = FPlatformTime::Seconds();
  ++UpdateCount;
  KeepFrameNear(LidarLocations);

  TArray<const Chaos::FGeometryParticle *> Particles;
  Particles.Reserve(Bodies.Num());
  const TFunction<void(const Chaos::FGeometryParticle &)> Collect = [&Particles](const Chaos::FGeometryParticle &Particle)
  {
    Particles.Add(&Particle);
  };
  FParticleCollector Collector(FilterData, Collect);
  Acceleration->Overlap(Chaos::FAABB3::FullAABB(), Collector);

  TArray<FBody *> InSyncBodies;
  InSyncBodies.SetNumZeroed(Particles.Num());
  ParallelFor(Particles.Num(), [&](int32 Index)
  {
    const Chaos::FGeometryParticle &Particle = *Particles[Index];
    FBody *Body = Bodies.Find(Particle.UniqueIdx().Idx);
    if (Body != nullptr && IsInSync(*Body, Particle, ComputeShapeBlocking(Particle, FilterData, IgnoredOwnerIds)))
    {
      InSyncBodies[Index] = Body;
    }
  });
  for (FBody *Body : InSyncBodies)
  {
    if (Body != nullptr)
    {
      Body->SeenInUpdate = UpdateCount;
    }
  }
  for (int32 Index = 0; Index < Particles.Num(); ++Index)
  {
    if (InSyncBodies[Index] == nullptr)
    {
      SyncBody(*Particles[Index], FilterData, IgnoredOwnerIds);
    }
  }
  for (TMap<int32, FBody>::TIterator It = Bodies.CreateIterator(); It; ++It)
  {
    if (It->Value.SeenInUpdate != UpdateCount)
    {
      RemoveInstances(It->Value);
      UnrepresentableBodies -= It->Value.bRepresentable ? 0 : 1;
      It.RemoveCurrent();
    }
  }

  const double CommitSeconds = FPlatformTime::Seconds();
  const bool bCommitStatic = bTopSceneDirty[StaticTop];
  for (int32 Top = 0; Top < TopSceneCount; ++Top)
  {
    if (bTopSceneDirty[Top])
    {
      rtcCommitScene(TopScenes[Top]);
      bTopSceneDirty[Top] = false;
    }
  }
  const double EndSeconds = FPlatformTime::Seconds();
  LogTimings((CommitSeconds - StartSeconds) * 1e3, (EndSeconds - CommitSeconds) * 1e3, bCommitStatic);

  if (UnrepresentableBodies > 0 && !bLoggedUnrepresentable)
  {
    UE_LOG(LogCarla, Warning, TEXT("Embree lidar scene: %d bodies hold a shape it cannot copy (no bounds, or a blocking shape on a lidar); lidars use caster 0."),
        UnrepresentableBodies);
    bLoggedUnrepresentable = true;
  }
  return UnrepresentableBodies == 0;
}

void FEmbreeLidarScene::FImpl::SyncBody(
    const Chaos::FGeometryParticle &Particle,
    const Chaos::Filter::FQueryFilterData &FilterData,
    TConstArrayView<uint32> IgnoredOwnerIds)
{
  FBody &Body = Bodies.FindOrAdd(Particle.UniqueIdx().Idx);
  if (Body.SeenInUpdate == UpdateCount)
  {
    return;
  }
  Body.SeenInUpdate = UpdateCount;

  const Chaos::FShapesArray &Shapes = Particle.ShapesArray();
  FShapeBlocking Blocking = ComputeShapeBlocking(Particle, FilterData, IgnoredOwnerIds);
  const ETopScene Top = TopSceneOf(Particle);

  const bool bSameShapes = Body.Particle == &Particle && Body.Geometry.GetReference() == Particle.GetGeometry() &&
      Body.Blocking == Blocking && Body.Top == Top;
  if (bSameShapes)
  {
    if (Body.X != Particle.GetX() || !(Body.R == Particle.GetR()))
    {
      Body.X = Particle.GetX();
      Body.R = Particle.GetR();
      PlaceInstances(Body);
    }
    return;
  }

  RemoveInstances(Body);
  UnrepresentableBodies -= Body.bRepresentable ? 0 : 1;
  Body.Particle = &Particle;
  Body.Geometry = Chaos::FImplicitObjectPtr(Particle.GetGeometry());
  Body.X = Particle.GetX();
  Body.R = Particle.GetR();
  Body.Blocking = MoveTemp(Blocking);
  Body.Top = Top;
  Body.bRepresentable = !Body.Blocking.bLidarOwnsBlockingShape;
  for (int32 ShapeIndex = 0; ShapeIndex < Shapes.Num() && Body.bRepresentable; ++ShapeIndex)
  {
    if (Body.Blocking.ShapeBlocks[ShapeIndex])
    {
      Body.bRepresentable = CollectLeaves(*Shapes[ShapeIndex]->GetGeometry(), FMatrix::Identity, Body.Leaves);
    }
  }
  if (!Body.bRepresentable)
  {
    Body.Leaves.Reset();
    ++UnrepresentableBodies;
    return;
  }
  AddInstances(Body);
}

bool FEmbreeLidarScene::FImpl::IsInSync(const FBody &Body, const Chaos::FGeometryParticle &Particle, const FShapeBlocking &Blocking)
{
  return Body.Particle == &Particle && Body.Geometry.GetReference() == Particle.GetGeometry() && Body.Blocking == Blocking &&
      Body.Top == TopSceneOf(Particle) && Body.X == Particle.GetX() && Body.R == Particle.GetR();
}

void FEmbreeLidarScene::FImpl::KeepFrameNear(TConstArrayView<FVector> LidarLocations)
{
  if (LidarLocations.IsEmpty())
  {
    return;
  }
  bool bFar = !bHasFrameOrigin;
  for (const FVector &Location : LidarLocations)
  {
    bFar |= FVector::Distance(Location, FrameOrigin) > RebaseDistanceCm;
  }
  if (!bFar)
  {
    return;
  }
  FrameOrigin = LidarLocations[0];
  bHasFrameOrigin = true;
  for (TPair<int32, FBody> &Body : Bodies)
  {
    PlaceInstances(Body.Value);
  }
}

void FEmbreeLidarScene::FImpl::AddInstances(FBody &Body)
{
  const FMatrix ParticleToWorld = Chaos::FRigidTransform3(Body.X, Body.R).ToMatrixNoScale();
  for (FPlacedLeaf &Leaf : Body.Leaves)
  {
    RTCGeometry Instance = rtcNewGeometry(Device, RTC_GEOMETRY_TYPE_INSTANCE);
    rtcSetGeometryInstancedScene(Instance, AcquireLeafScene(*Leaf.Leaf));
    const FMatrix LeafToWorld = Leaf.LeafToParticle * ParticleToWorld;
    SetInstanceTransform(Instance, LeafToWorld);
    rtcCommitGeometry(Instance);
    Leaf.InstanceId = rtcAttachGeometry(TopScenes[Body.Top], Instance);
    rtcReleaseGeometry(Instance);
    RecordInstance(Body.Top, Leaf.InstanceId, Leaf.Leaf, LeafToWorld);
  }
  InstanceCount += Body.Leaves.Num();
  bTopSceneDirty[Body.Top] |= !Body.Leaves.IsEmpty();
}

void FEmbreeLidarScene::FImpl::PlaceInstances(FBody &Body)
{
  const FMatrix ParticleToWorld = Chaos::FRigidTransform3(Body.X, Body.R).ToMatrixNoScale();
  for (const FPlacedLeaf &Leaf : Body.Leaves)
  {
    RTCGeometry Instance = rtcGetGeometry(TopScenes[Body.Top], Leaf.InstanceId);
    const FMatrix LeafToWorld = Leaf.LeafToParticle * ParticleToWorld;
    SetInstanceTransform(Instance, LeafToWorld);
    rtcCommitGeometry(Instance);
    RecordInstance(Body.Top, Leaf.InstanceId, Leaf.Leaf, LeafToWorld);
  }
  bTopSceneDirty[Body.Top] |= !Body.Leaves.IsEmpty();
}

void FEmbreeLidarScene::FImpl::RemoveInstances(FBody &Body)
{
  for (const FPlacedLeaf &Leaf : Body.Leaves)
  {
    rtcDetachGeometry(TopScenes[Body.Top], Leaf.InstanceId);
    InstanceRecords[Body.Top][Leaf.InstanceId] = FInstanceRecord();
    ReleaseLeafScene(*Leaf.Leaf);
  }
  InstanceCount -= Body.Leaves.Num();
  bTopSceneDirty[Body.Top] |= !Body.Leaves.IsEmpty();
  Body.Leaves.Reset();
}

void FEmbreeLidarScene::FImpl::RecordInstance(ETopScene Top, unsigned InstanceId, const Chaos::FImplicitObject *Leaf, const FMatrix &LeafToWorld)
{
  TArray<FInstanceRecord> &Records = InstanceRecords[Top];
  if (Records.Num() <= static_cast<int32>(InstanceId))
  {
    Records.SetNum(InstanceId + 1);
  }
  Records[InstanceId] = {Leaf, LeafToWorld.Inverse()};
}

double FEmbreeLidarScene::FImpl::RefineHitTime(const FInstanceRecord &Instance, const FLidarRay &Ray, double EmbreeTime) const
{
  const double WindowStart = FMath::Max(0.0, EmbreeTime - RefineBeforeHitCm);
  const double WindowLength = FMath::Min(EmbreeTime + RefineAfterHitCm, static_cast<double>(Ray.LengthCm)) - WindowStart;
  const FVector LocalStart = Instance.WorldToLeaf.TransformPosition(Ray.Start + Ray.Dir * WindowStart);
  const FVector ScaledLocalDir = Instance.WorldToLeaf.TransformVector(Ray.Dir);
  const double LeafCmPerWorldCm = ScaledLocalDir.Size();
  Chaos::FReal Time = 0.0;
  Chaos::FVec3 Position, Normal;
  int32 FaceIndex = INDEX_NONE;
  if (WindowLength <= 0.0 || LeafCmPerWorldCm <= 0.0 ||
      !Instance.Leaf->Raycast(LocalStart, ScaledLocalDir / LeafCmPerWorldCm, WindowLength * LeafCmPerWorldCm, /*Thickness=*/0.0,
          Time, Position, Normal, FaceIndex))
  {
    return EmbreeTime;
  }
  return WindowStart + Time / LeafCmPerWorldCm;
}

void FEmbreeLidarScene::FImpl::SetInstanceTransform(RTCGeometry Instance, const FMatrix &LeafToWorld) const
{
  float ColumnMajor3x4[12];
  for (int32 Column = 0; Column < 3; ++Column)
  {
    for (int32 Row = 0; Row < 3; ++Row)
    {
      ColumnMajor3x4[3 * Column + Row] = static_cast<float>(LeafToWorld.M[Column][Row]);
    }
  }
  for (int32 Row = 0; Row < 3; ++Row)
  {
    ColumnMajor3x4[9 + Row] = static_cast<float>(LeafToWorld.M[3][Row] - FrameOrigin[Row]);
  }
  rtcSetGeometryTransform(Instance, 0, RTC_FORMAT_FLOAT3X4_COLUMN_MAJOR, ColumnMajor3x4);
}

RTCScene FEmbreeLidarScene::FImpl::AcquireLeafScene(const Chaos::FImplicitObject &Leaf)
{
  FLeafScene &Entry = LeafScenes.FindOrAdd(&Leaf);
  if (Entry.Scene == nullptr)
  {
    Entry.Scene = MakeLeafScene(Leaf);
  }
  ++Entry.Users;
  return Entry.Scene;
}

void FEmbreeLidarScene::FImpl::ReleaseLeafScene(const Chaos::FImplicitObject &Leaf)
{
  FLeafScene &Entry = LeafScenes.FindChecked(&Leaf);
  if (--Entry.Users == 0)
  {
    rtcReleaseScene(Entry.Scene);
    LeafScenes.Remove(&Leaf);
  }
}

template <typename IndexType>
void AppendTriangles(const TArray<Chaos::TVec3<IndexType>> &Triangles, TArray<uint32> &Indices)
{
  Indices.Reserve(Indices.Num() + 3 * Triangles.Num());
  for (const Chaos::TVec3<IndexType> &Triangle : Triangles)
  {
    Indices.Append({static_cast<uint32>(Triangle[0]), static_cast<uint32>(Triangle[1]), static_cast<uint32>(Triangle[2])});
  }
}

RTCScene FEmbreeLidarScene::FImpl::MakeLeafScene(const Chaos::FImplicitObject &Leaf)
{
  using namespace Chaos;
  TArray<FVector3f> Vertices;
  TArray<uint32> Indices;
  bool bCullBackFaces = false;
  switch (Leaf.GetType())
  {
    case ImplicitObjectType::TriangleMesh:
    {
      const FTriangleMeshImplicitObject &Mesh = Leaf.GetObjectChecked<FTriangleMeshImplicitObject>();
      const FTriangleMeshImplicitObject::ParticlesType &Particles = Mesh.Particles();
      for (uint32 Index = 0; Index < Particles.Size(); ++Index)
      {
        Vertices.Add(FVector3f(Particles.GetX(Index)));
      }
      const FTrimeshIndexBuffer &Elements = Mesh.Elements();
      if (Elements.RequiresLargeIndices())
      {
        AppendTriangles(Elements.GetLargeIndexBuffer(), Indices);
      }
      else
      {
        AppendTriangles(Elements.GetSmallIndexBuffer(), Indices);
      }
      bCullBackFaces = Mesh.GetCullsBackFaceRaycast();
      ++LeafCounts.TriangleMeshes;
      break;
    }
    case ImplicitObjectType::HeightField:
    {
      const FHeightField &HeightField = Leaf.GetObjectChecked<FHeightField>();
      const int32 Rows = HeightField.GetNumRows();
      const int32 Cols = HeightField.GetNumCols();
      for (int32 Index = 0; Index < Rows * Cols; ++Index)
      {
        Vertices.Add(FVector3f(HeightField.GetPointScaled(Index)));
      }
      for (int32 CellY = 0; CellY + 1 < Rows; ++CellY)
      {
        for (int32 CellX = 0; CellX + 1 < Cols; ++CellX)
        {
          if (HeightField.IsHole(CellX, CellY))
          {
            continue;
          }
          const uint32 Corner = CellY * Cols + CellX;
          Indices.Append({Corner, Corner + 1, Corner + Cols + 1, Corner, Corner + Cols + 1, Corner + Cols});
        }
      }
      ++LeafCounts.HeightFields;
      break;
    }
    case ImplicitObjectType::Convex:
    {
      const FConvex &Convex = Leaf.GetObjectChecked<FConvex>();
      for (int32 Index = 0; Index < Convex.NumVertices(); ++Index)
      {
        Vertices.Add(FVector3f(Convex.GetVertex(Index)));
      }
      for (int32 Plane = 0; Plane < Convex.NumPlanes(); ++Plane)
      {
        for (int32 Fan = 1; Fan + 1 < Convex.NumPlaneVertices(Plane); ++Fan)
        {
          Indices.Append({static_cast<uint32>(Convex.GetPlaneVertex(Plane, 0)),
              static_cast<uint32>(Convex.GetPlaneVertex(Plane, Fan)), static_cast<uint32>(Convex.GetPlaneVertex(Plane, Fan + 1))});
        }
      }
      ++LeafCounts.Convexes;
      break;
    }
    case ImplicitObjectType::Box:
    {
      const TBox<FReal, 3> &Box = Leaf.GetObjectChecked<TBox<FReal, 3>>();
      for (int32 Corner = 0; Corner < 8; ++Corner)
      {
        Vertices.Add(FVector3f(FVector((Corner & 1) ? Box.Max().X : Box.Min().X, (Corner & 2) ? Box.Max().Y : Box.Min().Y,
            (Corner & 4) ? Box.Max().Z : Box.Min().Z)));
      }
      Indices = {0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3, 0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6, 0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5};
      ++LeafCounts.Boxes;
      break;
    }
    default:
    {
      RTCGeometry Geometry = rtcNewGeometry(Device, RTC_GEOMETRY_TYPE_USER);
      rtcSetGeometryUserPrimitiveCount(Geometry, 1);
      rtcSetGeometryUserData(Geometry, const_cast<FImplicitObject *>(&Leaf));
      rtcSetGeometryBoundsFunction(Geometry, &BoundChaosLeaf, nullptr);
      rtcSetGeometryIntersectFunction(Geometry, &IntersectChaosLeaf);
      ++LeafCounts.ChaosAnalytic;
      return CommitLeafGeometry(Geometry);
    }
  }
  LeafCounts.Triangles += Indices.Num() / 3;
  return MakeTriangleScene(Vertices, Indices, bCullBackFaces);
}

RTCScene FEmbreeLidarScene::FImpl::MakeTriangleScene(const TArray<FVector3f> &Vertices, const TArray<uint32> &Indices, bool bCullBackFaces)
{
  if (Indices.IsEmpty())
  {
    RTCScene EmptyScene = rtcNewScene(Device);
    rtcCommitScene(EmptyScene);
    return EmptyScene;
  }
  RTCGeometry Geometry = rtcNewGeometry(Device, RTC_GEOMETRY_TYPE_TRIANGLE);
  FMemory::Memcpy(rtcSetNewGeometryBuffer(Geometry, RTC_BUFFER_TYPE_VERTEX, 0, RTC_FORMAT_FLOAT3, sizeof(FVector3f), Vertices.Num()),
      Vertices.GetData(), Vertices.Num() * sizeof(FVector3f));
  FMemory::Memcpy(rtcSetNewGeometryBuffer(Geometry, RTC_BUFFER_TYPE_INDEX, 0, RTC_FORMAT_UINT3, 3 * sizeof(uint32), Indices.Num() / 3),
      Indices.GetData(), Indices.Num() * sizeof(uint32));
  if (bCullBackFaces)
  {
    rtcSetGeometryIntersectFilterFunction(Geometry, &CullBackFaces);
  }
  return CommitLeafGeometry(Geometry);
}

RTCScene FEmbreeLidarScene::FImpl::CommitLeafGeometry(RTCGeometry Geometry)
{
  rtcCommitGeometry(Geometry);
  RTCScene Scene = rtcNewScene(Device);
  rtcSetSceneFlags(Scene, RTC_SCENE_FLAG_ROBUST);
  rtcSetSceneBuildQuality(Scene, RTC_BUILD_QUALITY_HIGH);
  rtcAttachGeometry(Scene, Geometry);
  rtcReleaseGeometry(Geometry);
  rtcCommitScene(Scene);
  return Scene;
}

void FEmbreeLidarScene::FImpl::LogTimings(double SyncMs, double CommitMs, bool bCommittedStatic)
{
  if (UpdateCount == 1)
  {
    UE_LOG(LogCarla, Warning, TEXT("EMBREELIDAR first build: sync %.1f ms (Embree geometry builds included), commit %.1f ms; bodies %d, instances %d; ")
        TEXT("leaf geometries: %d triangle meshes, %d height fields, %d convexes, %d boxes, %d Chaos analytic; %lld triangles"),
        SyncMs, CommitMs, Bodies.Num(), InstanceCount, LeafCounts.TriangleMeshes, LeafCounts.HeightFields, LeafCounts.Convexes,
        LeafCounts.Boxes, LeafCounts.ChaosAnalytic, LeafCounts.Triangles);
    return;
  }
  SyncMsSum += SyncMs;
  SyncMsMax = FMath::Max(SyncMsMax, SyncMs);
  CommitMsSum += CommitMs;
  CommitMsMax = FMath::Max(CommitMsMax, CommitMs);
  StaticCommits += bCommittedStatic ? 1 : 0;
  if (++TimedUpdates < 100)
  {
    return;
  }
  UE_LOG(LogCarla, Warning, TEXT("EMBREELIDAR per update ms: sync avg %.2f max %.2f, commit avg %.2f max %.2f; static commits %d; bodies %d, instances %d, leaf geometries %d"),
      SyncMsSum / TimedUpdates, SyncMsMax, CommitMsSum / TimedUpdates, CommitMsMax, StaticCommits, Bodies.Num(), InstanceCount, LeafScenes.Num());
  SyncMsSum = SyncMsMax = CommitMsSum = CommitMsMax = 0.0;
  StaticCommits = TimedUpdates = 0;
}

bool FEmbreeLidarScene::FImpl::Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const
{
  const FVector StartInFrame = Ray.Start - FrameOrigin;
  RTCRayHit RayHit;
  RayHit.ray.org_x = static_cast<float>(StartInFrame.X);
  RayHit.ray.org_y = static_cast<float>(StartInFrame.Y);
  RayHit.ray.org_z = static_cast<float>(StartInFrame.Z);
  RayHit.ray.tnear = 0.f;
  RayHit.ray.dir_x = static_cast<float>(Ray.Dir.X);
  RayHit.ray.dir_y = static_cast<float>(Ray.Dir.Y);
  RayHit.ray.dir_z = static_cast<float>(Ray.Dir.Z);
  RayHit.ray.time = 0.f;
  RayHit.ray.tfar = Ray.LengthCm;
  RayHit.ray.mask = ~0u;
  RayHit.ray.id = 0;
  RayHit.ray.flags = 0;
  RayHit.hit.geomID = RTC_INVALID_GEOMETRY_ID;
  RayHit.hit.instID[0] = RTC_INVALID_GEOMETRY_ID;
  rtcIntersect1(TopScenes[StaticTop], &RayHit);
  const float StaticHitTime = RayHit.ray.tfar;
  rtcIntersect1(TopScenes[DynamicTop], &RayHit);
  if (RayHit.hit.geomID == RTC_INVALID_GEOMETRY_ID)
  {
    return false;
  }
  const ETopScene HitTop = RayHit.ray.tfar < StaticHitTime ? DynamicTop : StaticTop;
  const FInstanceRecord &Instance = InstanceRecords[HitTop][RayHit.hit.instID[0]];
  OutImpactPoint = Ray.Start + Ray.Dir * RefineHitTime(Instance, Ray, RayHit.ray.tfar);
  return true;
}

FEmbreeLidarScene::FEmbreeLidarScene() : Impl(MakeUnique<FImpl>()) {}

FEmbreeLidarScene::~FEmbreeLidarScene() = default;

bool FEmbreeLidarScene::Update(
    const FPhysScene_Chaos &PhysScene,
    const Chaos::Filter::FQueryFilterData &FilterData,
    TConstArrayView<uint32> IgnoredOwnerIds,
    TConstArrayView<FVector> LidarLocations)
{
  return Impl->Update(PhysScene, FilterData, IgnoredOwnerIds, LidarLocations);
}

bool FEmbreeLidarScene::Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const
{
  return Impl->Cast(Ray, OutImpactPoint);
}

#else

class FEmbreeLidarScene::FImpl {};

FEmbreeLidarScene::FEmbreeLidarScene() = default;

FEmbreeLidarScene::~FEmbreeLidarScene() = default;

bool FEmbreeLidarScene::Update(
    [[maybe_unused]] const FPhysScene_Chaos &PhysScene,
    [[maybe_unused]] const Chaos::Filter::FQueryFilterData &FilterData,
    [[maybe_unused]] TConstArrayView<uint32> IgnoredOwnerIds,
    [[maybe_unused]] TConstArrayView<FVector> LidarLocations)
{
  return false;
}

bool FEmbreeLidarScene::Cast([[maybe_unused]] const FLidarRay &Ray, [[maybe_unused]] FVector &OutImpactPoint) const
{
  return false;
}

#endif
