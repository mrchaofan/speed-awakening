#include "SAProps.h"
#include "SAChassis.h"
#include "ProceduralMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "PhysicsEngine/BodySetup.h"

const TMap<FString, FSAPropSpec>& FSAPropSpec::All()
{
	static TMap<FString, FSAPropSpec> L; if (L.Num()) return L; TArray<uint8> B;
	if (!FFileHelper::LoadFileToArray(B, *(FPaths::ProjectContentDir() / TEXT("Data/props.bin"))) || FMemory::Memcmp(B.GetData(), "SAPR", 4)) { UE_LOG(LogTemp, Error, TEXT("SA_PROP props.bin 读取失败")); return L; }
	const uint8* P = B.GetData() + 4; auto I = [&] { int32 V; FMemory::Memcpy(&V, P, 4); P += 4; return V; }; auto F = [&] { float V; FMemory::Memcpy(&V, P, 4); P += 4; return V; }; auto S = [&] { const FString X = UTF8_TO_TCHAR(reinterpret_cast<const char*>(P)); P += 32; return X; };
	const int32 N = I(); for (int32 K = 0; K < N; ++K)
	{
		FSAPropSpec& Q = L.Add(S()); Q.Kind = I(); Q.Break = F(); Q.P.SetNum(I());
		for (FSAPiece& X : Q.P) { X.Mesh = S(); X.Mass = F(); X.Off.X = F(); X.Off.Y = F(); X.Off.Z = F(); X.H.SetNum(I()); for (auto& H : X.H) { H.SetNum(I()); for (FVector& V : H) { V.X = F(); V.Y = F(); V.Z = F(); X.Box += V; Q.Box += V + X.Off; } X.HB.Add(FBox(H)); } }
	}
	return L;
}

USAPropBody::USAPropBody()
{
	Mobility = EComponentMobility::Movable; bHiddenInGame = true; SetGenerateOverlapEvents(false); BodyInstance.bNotifyRigidBodyCollision = true; BodyInstance.bUseCCD = true; BodyInstance.LinearDamping = .05f; BodyInstance.AngularDamping = .25f; BodyInstance.SetOverrideMaxDepenetrationVelocity(true); BodyInstance.SetMaxDepenetrationVelocity(120.f);
	SetCollisionObjectType(ECC_PhysicsBody); SetCollisionEnabled(ECollisionEnabled::NoCollision); SetCollisionResponseToAllChannels(ECR_Block); SetCollisionResponseToChannel(ECC_Visibility, ECR_Ignore); SetCollisionResponseToChannel(ECC_Camera, ECR_Ignore);
}
UBodySetup* USAPropBody::Make(UWorld* W, UObject* Outer, const TArray<TArray<FVector>>& H)
{
	UBodySetup* B = NewObject<UBodySetup>(Outer); B->BodySetupGuid = FGuid::NewGuid(); B->bGenerateMirroredCollision = false; B->CollisionTraceFlag = CTF_UseSimpleAsComplex; for (const auto& V : H) { FKConvexElem E; E.VertexData = V; E.UpdateElemBox(); B->AggGeom.ConvexElems.Add(E); }
	static TWeakObjectPtr<UPhysicalMaterial> M; if (!M.IsValid()) { UPhysicalMaterial* X = NewObject<UPhysicalMaterial>(); X->AddToRoot(); X->Friction = .55f; X->StaticFriction = .6f; X->Restitution = .18f; M = X; }
	TArray<Chaos::FConvexPtr> Q; USAChassis::CookHulls(W, B->AggGeom.ConvexElems, Q); for (int32 I = 0; I < Q.Num(); ++I) if (Q[I]) B->AggGeom.ConvexElems[I].SetConvexMeshObject(MoveTemp(Q[I]), FKConvexElem::EConvexDataUpdateMethod::UpdateConvexDataOnlyIfMissing);
	B->PhysMaterial = M.Get(); B->bHasCookedCollisionData = true; B->bCreatedPhysicsMeshes = true; return B;
}

ASAProp::ASAProp()
{
	PrimaryActorTick.bCanEverTick = false; Body = CreateDefaultSubobject<USAPropBody>(TEXT("Body")); RootComponent = Body;
	Mesh = CreateDefaultSubobject<UInstancedStaticMeshComponent>(TEXT("Mesh")); Mesh->SetupAttachment(Body); Mesh->SetMobility(EComponentMobility::Movable); Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision); Mesh->NumCustomDataFloats = 3;
}
void ASAProp::BeginPlay() { Super::BeginPlay(); Body->OnComponentHit.AddDynamic(this, &ASAProp::OnHit); }
void ASAProp::OnHit(UPrimitiveComponent*, AActor* O, UPrimitiveComponent* C, FVector, const FHitResult&)
{
	if (bHit || !bLive || !bDyn) return; if (USAChassis* Q = Cast<USAChassis>(C)) { By = Q; bHit = true; } else if (const ASAProp* P = Cast<ASAProp>(O); P && P->bFree && P->GetVelocity().SizeSquared() > 150 * 150) bHit = true;
}
void ASAProp::Start(const FTransform& T, float M, bool bDynamic)
{
	bLive = true; bFree = bHit = false; bDyn = bMover = false; Vel = FVector::ZeroVector; By = nullptr; Mass = M; Body->SetSimulatePhysics(false); Body->SetWorldTransform(T, false, nullptr, ETeleportType::ResetPhysics); Body->SetCollisionResponseToAllChannels(ECR_Ignore); Body->SetCollisionResponseToChannel(ECC_Vehicle, ECR_Block); Body->SetCollisionResponseToChannel(ECC_PhysicsBody, ECR_Block);
	Body->SetMassOverrideInKg(NAME_None, M, true); Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); Body->RecreatePhysicsState(); SetDynamic(bDynamic);
}
void ASAProp::Wake(const FSAPiece& P, const FTransform& T, bool bDynamic)
{
	static TMap<FString, TWeakObjectPtr<UBodySetup>> Cache; auto& W = Cache.FindOrAdd(P.Mesh); if (!W.IsValid()) { UBodySetup* B = USAPropBody::Make(GetWorld(), GetTransientPackage(), P.H); B->AddToRoot(); W = B; }
	Body->Body = W.Get(); Body->Box = P.Box; Start(T, P.Mass, bDynamic);
}
void ASAProp::WakeHull(const TArray<TArray<FVector>>& H, const FBox& B, const FTransform& T, float M) { Body->Body = USAPropBody::Make(GetWorld(), this, H); Body->Box = B; Start(T, M, true); }
/** 未断开时即使是动态刚体也不受重力，停在原地等待接触 */
void ASAProp::SetDynamic(bool b) { if (b == bDyn) return; bDyn = b; Body->SetEnableGravity(false); Body->SetSimulatePhysics(b); }
void ASAProp::Show(UStaticMesh* M, const TArray<float>& Data, const FVector& Sign) { Mesh->ClearInstances(); Mesh->SetStaticMesh(M); Mesh->SetRelativeScale3D(Sign); Mesh->AddInstance(FTransform::Identity); if (Data.Num() == 3) Mesh->SetCustomData(0, Data, true); Mesh->SetVisibility(true); }
void ASAProp::Free() { if (bFree) return; bFree = true; SetDynamic(true); Body->SetCollisionResponseToAllChannels(ECR_Block); Body->SetCollisionResponseToChannel(ECC_Visibility, ECR_Ignore); Body->SetCollisionResponseToChannel(ECC_Camera, ECR_Ignore); Body->SetEnableGravity(true); Body->WakeRigidBody(); }
void ASAProp::Sleep()
{
	bLive = bFree = bHit = bDyn = false; By = nullptr; Break = 0; Body->SetSimulatePhysics(false); Body->SetCollisionEnabled(ECollisionEnabled::NoCollision); Body->SetEnableGravity(false); Mesh->ClearInstances(); Mesh->SetStaticMesh(nullptr); if (Pm) { Pm->DestroyComponent(); Pm = nullptr; } SetActorLocation(FVector(0, 0, -50000));
}
