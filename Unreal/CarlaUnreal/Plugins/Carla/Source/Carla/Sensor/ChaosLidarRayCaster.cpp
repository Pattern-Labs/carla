#include "Carla/Sensor/ChaosLidarRayCaster.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Chaos/ImplicitObject.h"
#include "Chaos/ShapeInstance.h"
#include "Engine/World.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include <util/ue-header-guard-end.h>

using FAccelerationPayload = Chaos::FAccelerationStructureHandle;

/** The narrow phase of TSQVisitor for a single blocking raycast on game-thread data, keeping the last hit it finds. */
class FChaosLidarVisitor final : public Chaos::ISpatialVisitor<FAccelerationPayload, Chaos::FReal>
{
public:
  FChaosLidarVisitor(const FChaosLidarRayCaster &InCaster, const FLidarRay &InRay)
    : Caster(InCaster), Ray(InRay) {}

  bool Overlap(const Chaos::TSpatialVisitorData<FAccelerationPayload> &Instance) override { return true; }

  bool Sweep(const Chaos::TSpatialVisitorData<FAccelerationPayload> &Instance, Chaos::FQueryFastData &CurData) override { return true; }

  bool PrePreFilter(const FAccelerationPayload &Payload) const override
  {
    return Payload.PrePreFilter(Caster.FilterData);
  }

  bool HasBlockingHit() const override { return bHasHit; }

  bool Raycast(const Chaos::TSpatialVisitorData<FAccelerationPayload> &Instance, Chaos::FQueryFastData &CurData) override;

  bool bHasHit = false;
  Chaos::FReal HitDistance = 0.0;
  FVector HitPosition = FVector::ZeroVector;

private:
  const FChaosLidarRayCaster &Caster;
  const FLidarRay &Ray;
};

bool FChaosLidarVisitor::Raycast(const Chaos::TSpatialVisitorData<FAccelerationPayload> &Instance, Chaos::FQueryFastData &CurData)
{
  const Chaos::FGeometryParticle *Particle = Instance.Payload.GetExternalGeometryParticle_ExternalThread();
  if (Particle == nullptr || !(Particle->UniqueIdx() == Instance.Payload.UniqueIdx()))
  {
    return true;
  }

  const Chaos::FShapesArray &Shapes = Particle->ShapesArray();
  const bool bTestShapeBounds = Shapes.Num() > 1;
  const Chaos::FRigidTransform3 ActorTM(Particle->GetX(), Particle->GetR());

  for (const TUniquePtr<Chaos::FPerShapeData> &Shape : Shapes)
  {
    if (bTestShapeBounds)
    {
      Chaos::FReal EntryTime, ExitTime;
      if (!Shape->GetWorldSpaceShapeBounds().RaycastFast(Ray.Start, CurData.Dir, CurData.InvDir, CurData.bParallel,
              CurData.CurrentLength, CurData.InvCurrentLength, EntryTime, ExitTime))
      {
        continue;
      }
    }
    if (!IsLidarBlockingShape(Caster.FilterData, Caster.IgnoredOwnerIds, *Shape))
    {
      continue;
    }

    const Chaos::FVec3 StartLocal = ActorTM.InverseTransformPositionNoScale(Ray.Start);
    const Chaos::FVec3 DirLocal = ActorTM.InverseTransformVectorNoScale(Ray.Dir);
    Chaos::FReal Distance = 0.0;
    Chaos::FVec3 LocalPosition, LocalNormal;
    int32 FaceIndex = INDEX_NONE;
    if (!Shape->GetGeometry()->Raycast(StartLocal, DirLocal, CurData.CurrentLength, /*Thickness=*/0.0, Distance, LocalPosition, LocalNormal, FaceIndex))
    {
      continue;
    }

    bHasHit = true;
    HitDistance = Distance;
    HitPosition = ActorTM.TransformPositionNoScale(LocalPosition);
    CurData.SetLength(FMath::Max(Chaos::FReal(0), Distance));
    if (CurData.CurrentLength == 0)
    {
      return false;
    }
  }
  return true;
}

FChaosLidarRayCaster::FChaosLidarRayCaster(const UWorld &World, ECollisionChannel TraceChannel, const FCollisionQueryParams &TraceParams)
  : SpatialAcceleration(World.GetPhysicsScene() != nullptr ? World.GetPhysicsScene()->GetSpacialAcceleration() : nullptr)
  , FilterData(MakeLidarQueryFilterData(TraceChannel, TraceParams))
  , IgnoredOwnerIds(TraceParams.GetIgnoredSourceObjects())
{
}

bool FChaosLidarRayCaster::Cast(const FLidarRay &Ray, FVector &OutImpactPoint) const
{
  if (SpatialAcceleration == nullptr || Ray.LengthCm <= 0.f)
  {
    return false;
  }
  FChaosLidarVisitor Visitor(*this, Ray);
  SpatialAcceleration->Raycast(Ray.Start, Ray.Dir, Ray.LengthCm, Visitor);
  if (!Visitor.bHasHit)
  {
    return false;
  }
  // The engine reports a hit at distance 0 (the ray starts inside the shape) at the ray's start.
  OutImpactPoint = Visitor.HitDistance > 0.0 ? Visitor.HitPosition : Ray.Start;
  return true;
}
