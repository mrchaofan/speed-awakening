// 停车点换车：15 辆车各停一处；停稳靠近按键换乘；旧车留在原地可换回，走远且看不见时回收；停车点同样条件下补全新车。
#include "SASpots.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "SARace.h"
#include "SASettings.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/AssetManager.h"
#include "Engine/StaticMesh.h"
#include "Engine/StreamableManager.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"

namespace
{
	constexpr float Away = 15000, FarOn = 70000, FarOff = 76000, NearOn = 4500, NearOff = 6500, HurtOn = 7500, HurtOff = 9500, Reach = 240; constexpr int32 MaxLeft = 3;   // 厘米
	FString Short(const FString& N) { int32 I = N.Len(); for (const TCHAR* K : { TEXT("（"), TEXT("，") }) if (const int32 J = N.Find(K); J > 0) I = FMath::Min(I, J); return N.Left(I); }
	int32 Sign(const TArray<FSADent>& D) { int32 H = D.Num() * 1000; for (const FSADent& X : D) H += FMath::RoundToInt(X.D.Size() * 10 + X.R); return H; }
	/** 这辆车零件化车身要用到的全部网格 */
	TArray<FSoftObjectPath> Meshes(const FSACarState& S)
	{
		const FSACarSpec& C = FSACarSpec::All()[FMath::Max(FSACarSpec::Find(S.Id), 0)]; TArray<FSoftObjectPath> O; auto Add = [&](const FString& N) { O.Emplace(TEXT("/Game/Cars/Meshes/") + N + TEXT(".") + N); };
		for (const FString& P : C.Parts) for (const TCHAR* K : { TEXT("K_"), TEXT("KG_") }) if (const FString N = K + C.Id + TEXT("_") + P; C.PartMeshes.Contains(N)) Add(N); for (const TCHAR* K : { TEXT("KW_"), TEXT("KB_") }) for (const TCHAR* E : { TEXT("_F"), TEXT("_R") }) Add(K + C.Id + E); return O;
	}
}
FVector2D USASpots::Half(const FString& Id) { const int32 I = FSACarSpec::Find(Id); return I < 0 ? FVector2D(230, 90) : FVector2D(FSACarSpec::All()[I].L * 50, FSACarSpec::All()[I].W * 50); }
/** 两个平面朝向盒的分离间距，负数为重叠 */
float USASpots::Gap(const FTransform& A, const FVector2D& D, const FTransform& B, const FVector2D& E)
{
	const FVector R = B.GetLocation() - A.GetLocation(), F = A.GetUnitAxis(EAxis::X).GetSafeNormal2D(), G = B.GetUnitAxis(EAxis::X).GetSafeNormal2D(), Fr(-F.Y, F.X, 0), Gr(-G.Y, G.X, 0); float O = -1e9f;
	for (const FVector& X : { F, Fr, G, Gr }) O = FMath::Max(O, float(FMath::Abs(R | X) - D.X * FMath::Abs(F | X) - D.Y * FMath::Abs(Fr | X) - E.X * FMath::Abs(G | X) - E.Y * FMath::Abs(Gr | X))); return O;
}

// ---------------------------------------------------------------- 画面

ASASpotCar::ASASpotCar()
{
	PrimaryActorTick.bCanEverTick = false; RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root")); RootComponent->SetMobility(EComponentMobility::Movable);
	Far = CreateDefaultSubobject<UInstancedStaticMeshComponent>(TEXT("Far")); Far->SetupAttachment(RootComponent); Far->SetMobility(EComponentMobility::Movable); Far->SetCollisionEnabled(ECollisionEnabled::NoCollision); Far->SetEvaluateWorldPositionOffset(false); Near = CreateDefaultSubobject<USACarBody>(TEXT("Near")); Near->SetupAttachment(RootComponent);
}
void ASASpotCar::Init(const FSACarState& S)
{
	const FLinearColor C = USACarBody::PaintOf(FMath::Max(FSACarSpec::Find(S.Id), 0), S.Kit); Far->NumCustomDataFloats = 4; Far->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("/Game/Cars/Meshes/T_car_%s.T_car_%s"), *S.Id, *S.Id))); Far->AddInstance(FTransform::Identity); Far->SetCustomData(0, { C.R, C.G, C.B, 0.f }, true); Dent(S.Dents);   // 第四个数 0：灯全灭
}
void ASASpotCar::Build(const FSACarState& S)
{
	Near->SetCar(FMath::Max(FSACarSpec::Find(S.Id), 0), S.Kit); Near->Wound(S.Lost, S.Loose); bNear = true; Shown = -1; Pose(S.Comp, S.Spin, S.Steer); Dent(S.Dents); Far->SetVisibility(false);
}
void ASASpotCar::Drop() { Far->SetVisibility(true); Near->Clear(); bNear = false; Shown = -1; }
/** 与 ASACar::PoseBody 同一套摆法，车灯熄灭 */
void ASASpotCar::Pose(const float* Comp, const float* Spin, float Steer)
{
	if (!bNear) return; float Su[4], St[4] = {}, Sp[4], Rise = 0; St[0] = St[1] = FMath::RadiansToDegrees(Steer); for (int32 I = 0; I < 4; ++I) { Su[I] = FMath::Clamp(Comp[I] * 100, -11.f, 14.f); Sp[I] = -FMath::RadiansToDegrees(Spin[I]); Rise = FMath::Max(Rise, Su[I] + Near->Drop() - Near->Spec().BumpM[I / 2] * 100.f); }
	for (float& X : Su) X -= Rise; Near->SetRelativeLocation(FVector(0, 0, Rise - Near->Drop())); Near->Pose(0, Su, St, Sp);
}
void ASASpotCar::Dent(const TArray<FSADent>& D)
{
	const int32 H = Sign(D); if (H == Shown) return; Shown = H; if (bNear) { Near->SetDents(D); return; } if (!D.Num() && !Mids.Num()) return;
	if (!Mids.Num()) { for (int32 I = 0; I < Far->GetNumMaterials(); ++I) if (UMaterialInterface* M = Far->GetMaterial(I)) { auto* X = UMaterialInstanceDynamic::Create(M, this); Far->SetMaterial(I, X); Mids.Add(X); } Far->SetEvaluateWorldPositionOffset(true); } for (auto& M : Mids) USAChassis::PushDents(M, D);
}

// ---------------------------------------------------------------- 数据与查询

ASAGameMode* USASpots::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }
ASACar* USASpots::Me() const { const ASAGameMode* G = Game(); return G && G->bPlaced ? G->Car.Get() : nullptr; }
void USASpots::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); if (!Game()) return; TArray<FString> L; if (!FFileHelper::LoadFileToStringArray(L, *(FPaths::ProjectContentDir() / TEXT("Data/spots.txt")))) { UE_LOG(LogTemp, Error, TEXT("SA_SPOT spots.txt 读取失败")); return; }
	for (const FString& X : L) { TArray<FString> V; X.ParseIntoArrayWS(V); if (V.Num() < 6 || FSACarSpec::Find(V[0]) < 0) continue; FSpot& S = Spots.AddDefaulted_GetRef(); S.Car = V[0]; S.Name = V[5]; S.P = FVector(FCString::Atod(*V[1]), -FCString::Atod(*V[2]), FCString::Atod(*V[3])) * 100; S.Yaw = -FCString::Atof(*V[4]); }
	Marked.SetNumZeroed(Spots.Num()); for (int32 I = 0; I < Spots.Num(); ++I) Fresh(I); UE_LOG(LogTemp, Display, TEXT("SA_SPOT 停车点 %d"), Spots.Num());
}
void USASpots::Deinitialize() { Held.Empty(); Pool.Empty(); Super::Deinitialize(); }
void USASpots::Leftover(TArray<FVector>& P, TArray<FString>& Car) const { P.Reset(); Car.Reset(); for (const FHeld& H : Held) if (H.Spot < 0) { P.Add(H.T.GetLocation()); Car.Add(H.S.Id); } }
void USASpots::Bodies(const FVector& C, float R, TFunctionRef<void(const FTransform&, const FVector2D&)> F) const { for (const FHeld& H : Held) if (H.bSet && !H.Rig.IsValid() && FVector::DistSquared(H.T.GetLocation(), C) < R * R) F(H.T, Half(H.S.Id)); }
FString USASpots::Prompt() const { const FHeld* H = Aim && Fade < 0 ? Find(Aim) : nullptr; if (!H) return FString(); const int32 I = FSACarSpec::Find(H->S.Id); return Short(FSACarSpec::All()[I].Name) + (H->Spot < 0 ? TEXT("（留下的车）") : H->bHurt ? TEXT("（受损）") : TEXT("")); }
/** 会不会被玩家看见出现或消失：在画面锥体内，并且近到会显示 */
bool USASpots::Seen(const FVector& P) const { const APlayerController* PC = GetWorld()->GetFirstPlayerController(); return PC && PC->PlayerCameraManager && FVector::DistSquared(PC->PlayerCameraManager->GetCameraLocation(), P) < FMath::Square(FarOff + 2000) && City.IsValid() && City->Seen(P + FVector(0, 0, 60), 350); }

/** 停车点的车：四轮贴地、悬挂处于静载。场景碰撞未就绪时返回 false，稍后再试 */
bool USASpots::Settle(FHeld& H) const { sa::Vehicle V; V.init(USAChassis::SpecOf(H.S.Id)); FTransform T; if (!ASACar::SettleOf(GetWorld(), V, H.T.GetLocation(), H.T.Rotator().Yaw, T, nullptr)) return false; H.T = T; return true; }
/** 停车位没有被别的东西占着 */
bool USASpots::Room(const FHeld& H) const
{
	const FVector2D D = Half(H.S.Id); const FTransform& T = H.T; const FVector C = T.TransformPosition(FVector(0, 0, 88)), F = T.GetUnitAxis(EAxis::X) * (D.X - 10), R = T.GetUnitAxis(EAxis::Y);
	if (GetWorld()->OverlapBlockingTestByChannel(C, T.GetRotation(), ECC_Camera, FCollisionShape::MakeBox(FVector(D.X + 12, D.Y + 12, 60)))) return false;
	for (TActorIterator<ASATraffic> X(GetWorld()); X; ++X) if (X->bActive && FMath::Abs(X->GetActorLocation().Z - C.Z) < 300 && Gap(T, D, X->GetActorTransform(), Half(X->Chassis->CarId)) < 30) return false;
	for (const FHeld& X : Held) if (X.Id != H.Id && FMath::Abs(X.T.GetLocation().Z - C.Z) < 300 && Gap(T, D, X.T, Half(X.S.Id)) < 30) return false; if (const ASACar* M = Me(); M && FMath::Abs(M->GetActorLocation().Z - C.Z) < 300 && Gap(T, D, M->GetActorTransform(), Half(M->Chassis->CarId)) < 60) return false;
	if (City.IsValid()) for (float Y : { -55.f, 0.f, 55.f }) if (City->Clear(C - F + R * Y, C + F + R * Y, 40) < 1) return false; return true;
}
/** 停车点放一辆全新原厂车 */
void USASpots::Fresh(int32 I) { FHeld H; H.S.Id = Spots[I].Car; H.S.Kit.SetNumZeroed(Slot_Num); H.T = FTransform(FRotator(0, Spots[I].Yaw, 0), Spots[I].P); H.Spot = I; H.Id = NextId++; Held.Add(MoveTemp(H)); Spots[I].bPresent = true; }
void USASpots::Kill(int32 I) { FHeld& H = Held[I]; if (H.Rig.IsValid()) H.Rig->Sleep(); if (H.A.IsValid()) H.A->Destroy(); if (H.H) H.H->ReleaseHandle(); if (H.Spot >= 0) Spots[H.Spot].bPresent = false; Held.RemoveAt(I); }

// ---------------------------------------------------------------- 显示、碰撞、回收

/** 按距离载入与释放：70 m 内的零件网格异步载入，就绪后才替换远景网格 */
void USASpots::Look(FHeld& H, const FVector& P)
{
	const float D = FVector::Dist(H.T.GetLocation(), P); const bool bDmg = H.S.Dents.Num() || H.S.Lost.Num(); if (!H.A.IsValid()) { if (D > FarOn || !H.bSet) return; FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; H.A = GetWorld()->SpawnActor<ASASpotCar>(ASASpotCar::StaticClass(), H.T, Sp); H.A->Init(H.S); }
	else if (D > FarOff && !H.Rig.IsValid()) { H.A->Destroy(); H.A = nullptr; if (H.H) H.H->ReleaseHandle(); H.H.Reset(); return; }
	const float In = bDmg ? HurtOn : NearOn, Out = bDmg ? HurtOff : NearOff; if (!H.A->bNear && D < In + 2500 && !H.H) H.H = UAssetManager::GetStreamableManager().RequestAsyncLoad(Meshes(H.S), FStreamableDelegate(), FStreamableManager::AsyncLoadHighPriority);
	if (!H.A->bNear && D < In && H.H && H.H->HasLoadCompleted()) H.A->Build(H.S); else if (D > Out + 2500 && (H.A->bNear || H.H)) { if (H.A->bNear) H.A->Drop(); if (H.H) H.H->ReleaseHandle(); H.H.Reset(); }
}
void USASpots::Wake(FHeld& H)
{
	ASATraffic* R = nullptr; for (auto& X : Pool) if (X && !X->bActive) { R = X; break; } if (!R) { FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; R = GetWorld()->SpawnActor<ASATraffic>(ASATraffic::StaticClass(), FTransform(FVector(0, 0, -50000)), Sp); Pool.Add(R); }
	R->Wake(H.S.Id, H.A.IsValid() ? H.A->Far->GetStaticMesh().Get() : nullptr, H.T, 0, { 1, 1, 1, 0 }, true); R->Mesh->SetVisibility(false); R->Chassis->Damage(H.S.Dents, H.S.Energy, H.S.Lost, H.S.Absorbed, H.S.Hp); R->Chassis->Teleport(H.T); H.Rig = R; H.Rest = 0;   // 画面仍由 ASASpotCar 负责，刚体只管碰撞
}
/** 刚体停稳后换回静止：没碰到就回原位，碰过就停在当前位置并记下损伤 */
void USASpots::Rest(FHeld& H)
{
	ASATraffic* R = H.Rig.Get(); if (!R) return; if (R->bHit) { const auto& C = *R->Chassis; H.T = R->GetActorTransform(); H.S.Dents = C.Dents; H.S.Energy = C.Energy; H.S.Absorbed = C.Absorbed; H.S.Hp = C.HpF(); for (int32 I = 0; I < 4; ++I) { H.S.Comp[I] = C.Sim.w[I].comp; H.S.Spin[I] = C.Sim.w[I].angle; } H.bHurt = true; } R->Sleep(); H.Rig = nullptr; if (H.A.IsValid()) { H.A->SetActorTransform(H.T); H.A->Pose(H.S.Comp, H.S.Spin, H.S.Steer); H.A->Dent(H.S.Dents); }
}
/** 只有 0.3 秒内会碰到时才换成零件凸包刚体，与车流同一规则 */
void USASpots::Contact(float Dt)
{
	const ASACar* M = Me(); if (!M) return; struct FSrc { FTransform T; FVector V; FVector2D D; }; TArray<FSrc, TInlineAllocator<16>> Src; Src.Add({ M->GetActorTransform(), M->GetVelocity(), Half(M->Chassis->CarId) }); for (TActorIterator<ASATraffic> X(GetWorld()); X; ++X) if (X->bActive && (X->bHit || X->GetVelocity().SizeSquared() > 100 * 100)) Src.Add({ X->GetActorTransform(), X->GetVelocity(), Half(X->Chassis->CarId) }); for (TActorIterator<ASACar> X(GetWorld()); X; ++X) if (X->bNpc) Src.Add({ X->GetActorTransform(), X->GetVelocity(), Half(X->Chassis->CarId) });
	for (FHeld& H : Held) if (H.bSet)
	{
		const FVector2D D = Half(H.S.Id); float Mn = 1e9f; if (H.Rig.IsValid() || H.A.IsValid()) for (const FSrc& S : Src) { if (H.Rig.IsValid() && S.T.Equals(H.Rig->GetActorTransform(), .01)) continue; const FVector R = S.T.GetLocation() - H.T.GetLocation(); if (R.SizeSquared() > FMath::Square(3500.f) || FMath::Abs(R.Z) > 400) continue; for (float T : { 0.f, .1f, .2f, .3f }) { FTransform X = S.T; X.AddToTranslation(S.V * T); Mn = FMath::Min(Mn, Gap(H.T, D, X, S.D)); } }
		if (!H.Rig.IsValid()) { if (Mn < 12) Wake(H); continue; }
		ASATraffic* R = H.Rig.Get(); H.S.Dents = R->Chassis->Dents; if (R->bHit) { H.T = R->GetActorTransform(); H.bHurt = true; if (H.A.IsValid()) { float C[4], Sp[4]; for (int32 I = 0; I < 4; ++I) { C[I] = R->Chassis->Sim.w[I].comp; Sp[I] = R->Chassis->Sim.w[I].angle; } H.A->SetActorTransform(H.T); H.A->Pose(C, Sp, 0); H.A->Dent(H.S.Dents); } }
		H.Rest = Mn > 60 && R->GetVelocity().SizeSquared() < 25 ? H.Rest + Dt : 0; if (H.Rest > 1) Rest(H);
	}
}
/** 旧车回收与停车点补车：离玩家 150 m 以上、不在画面内。旧车超过 3 辆时，先回收最远且看不见的 */
void USASpots::Keep(float Dt)
{
	const ASACar* M = Me(); if (!M || Fade >= 0) return; const FVector P = M->GetActorLocation(); int32 Left = 0; uint32 Pick = 0; float Bd = 2500;
	for (int32 I = Held.Num() - 1; I >= 0; --I)
	{
		FHeld& H = Held[I]; const FVector Q = H.T.GetLocation(); const float D = FVector::Dist(Q, P); const bool bS = Seen(Q) || (H.Spot >= 0 && H.bHurt && Seen(Spots[H.Spot].P)); H.Gone = bS ? 0 : H.Gone + Dt; const bool bDead = Q.Z < -3000; if (H.Gone < .5f && !bDead) { Left += H.Spot < 0; continue; }
		if (bDead || (D > Away && H.Spot < 0)) { Kill(I); continue; } if (H.Spot >= 0) { if (H.bHurt && D > Away && FVector::Dist(Spots[H.Spot].P, P) > Away) Kill(I); continue; } ++Left; if (D > Bd) { Bd = D; Pick = H.Id; }
	}
	if (Left > MaxLeft && Pick) Kill(Held.IndexOfByPredicate([&](const FHeld& X) { return X.Id == Pick; }));
	for (int32 I = 0; I < Spots.Num(); ++I) if (!Spots[I].bPresent && FVector::Dist(Spots[I].P, P) > Away && !Seen(Spots[I].P)) { FHeld H; H.S.Id = Spots[I].Car; H.T = FTransform(FRotator(0, Spots[I].Yaw, 0), Spots[I].P); if (!Settle(H) || !Room(H)) continue; Fresh(I); FHeld& N = Held.Last(); N.T = H.T; N.bSet = true; if (!Marked[I]) Mark(I); const APlayerController* PC = GetWorld()->GetFirstPlayerController(); Look(N, PC && PC->PlayerCameraManager ? PC->PlayerCameraManager->GetCameraLocation() : P); }   // 被占着就下次再试。趁看不见当场生成模型：留到下一拍，镜头转过来就会看到车凭空出现
}
void USASpots::Tick(float Dt)
{
	Super::Tick(Dt); if (!Spots.Num() || !Me()) return; if (!City.IsValid()) { if (TActorIterator<ASACity> X(GetWorld()); X) City = *X; else return; } const APlayerController* PC = GetWorld()->GetFirstPlayerController(); const FVector P = PC && PC->PlayerCameraManager ? PC->PlayerCameraManager->GetCameraLocation() : Me()->GetActorLocation();
	static FVector Eye(ForceInit); const bool bJump = FVector::DistSquared(Eye, P) > FMath::Square(5000.f); Eye = P;   // 重置等镜头瞬移：当帧就把附近的车生成好
	Clock += Dt; const bool bSlow = bJump || Clock > .25f; if (bSlow) { Clock = 0; for (FHeld& H : Held) if (!H.bSet && (H.bSet = Settle(H)) && H.Spot >= 0 && !Marked[H.Spot]) Mark(H.Spot); for (FHeld& H : Held) Look(H, P); Keep(.25f); }
	Contact(Dt); Choose(Dt); if (Test(Dt)) return; Shots(Dt);
}

// ---------------------------------------------------------------- 换乘

/** 停稳并靠近时选中最近的一辆 */
void USASpots::Choose(float Dt)
{
	ASACar* M = Me(); const USARace* Rc = USARace::Of(this); const bool bOk = Fade < 0 && !M->bWreck && !(Rc && Rc->bRacing) && !M->bViewLock && !M->bGarage && !M->bFrozen && !FSASettings::Get().bMenuOpen && M->GetVelocity().Size() < 3 / .036f && M->WheelsOnGround() >= 3 && M->GetActorUpVector().Z > .8f; Still = bOk ? Still + Dt : 0; uint32 Best = 0;
	if (Still > .15f) { float Bd = Reach; for (const FHeld& H : Held) { if (!H.bSet || !H.A.IsValid() || FMath::Abs(H.T.GetLocation().Z - M->GetActorLocation().Z) > 150 || H.T.GetUnitAxis(EAxis::Z).Z < .8f || (H.Rig.IsValid() && H.Rig->GetVelocity().Size() > 30)) continue; if (const float G = Gap(H.T, Half(H.S.Id), M->GetActorTransform(), Half(M->Chassis->CarId)); G < Bd) { Bd = G; Best = H.Id; } } }
	if (Fade < 0) { Aim = Best; return; }
	// 画面压黑 0.18 秒，黑屏时换，再亮起
	M->bSwapping = true; const float Was = Fade; Fade += Dt; if (Was < .2f && Fade >= .2f) { Swap(); if (APlayerController* PC = GetWorld()->GetFirstPlayerController(); PC && PC->PlayerCameraManager) PC->PlayerCameraManager->StartCameraFade(1, 0, .35f, FLinearColor::Black, false, false); } if (Fade > .35f) { Fade = -1; Aim = 0; Still = 0; M->bSwapping = false; }
}
void USASpots::Press()
{
	ASACar* M = Me(); if (!M || !Aim || Fade >= 0) return; if (const USARace* R = USARace::Of(this); R && R->bRacing) return; Fade = 0; M->bSwapping = true; if (APlayerController* PC = GetWorld()->GetFirstPlayerController(); PC && PC->PlayerCameraManager) PC->PlayerCameraManager->StartCameraFade(0, 1, .18f, FLinearColor::Black, false, true);
}
void USASpots::Swap()
{
	ASACar* M = Me(); const int32 I = Held.IndexOfByPredicate([&](const FHeld& X) { return X.Id == Aim; }); if (I < 0) return; Rest(Held[I]); FHeld New = Held[I]; FHeld Old; Old.S = M->State(); Old.T = M->GetActorTransform(); Old.bSet = true; Old.Id = NextId++; FTransform T;
	if (ASACar::SettleOf(GetWorld(), M->Sim(), Old.T.GetLocation(), Old.T.Rotator().Yaw, T, M) && FVector::Dist(T.GetLocation(), Old.T.GetLocation()) < 4 && T.GetRotation().AngularDistance(Old.T.GetRotation()) < .05) { Old.T = T; for (float& X : Old.S.Comp) X = 0; }
	T = New.T; { sa::Vehicle V; V.init(USAChassis::SpecOf(New.S.Id)); FTransform X; if (ASACar::SettleOf(GetWorld(), V, T.GetLocation(), T.Rotator().Yaw, X, M) && FVector::Dist(X.GetLocation(), T.GetLocation()) < 8) T = X; }
	M->Adopt(New.S, T); Kill(I); const float Hold = M->GetActorLocation().Z; Old.H = UAssetManager::GetStreamableManager().RequestAsyncLoad(Meshes(Old.S), FStreamableDelegate(), FStreamableManager::AsyncLoadHighPriority);
	FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; Old.A = GetWorld()->SpawnActor<ASASpotCar>(ASASpotCar::StaticClass(), Old.T, Sp); Old.A->Init(Old.S); Old.A->Build(Old.S); Held.Add(MoveTemp(Old)); if (ASAGameMode* G = Game()) G->bLapDirty = true; ++Swaps; UE_LOG(LogTemp, Display, TEXT("SA_SPOT 换乘 %d → %s 高度 %.1f 旧车 %s"), Swaps, *New.S.Id, Hold, *Held.Last().S.Id);
}

/** 第 I 个停车点此刻能不能放下它的车；能就给出完好的车与落点。那里原来停的车（受损也算）由新车代替 */
bool USASpots::Bay(int32 I, FHeld& H)
{
	H = FHeld(); H.S.Id = Spots[I].Car; H.S.Kit.SetNumZeroed(Slot_Num); if (const ASACar* M = Me()) if (const auto* K = M->Kits.Find(H.S.Id); K && K->Num() == Slot_Num) H.S.Kit = *K;   // 这款车玩家改装过就保留改装
	H.T = FTransform(FRotator(0, Spots[I].Yaw, 0), Spots[I].P); if (!Settle(H)) return false; if (const FHeld* X = Held.FindByPredicate([&](const FHeld& Y) { return Y.Spot == I; })) { if (X->Rig.IsValid()) return false; H.Id = X->Id; } return Room(H);
}
bool USASpots::Pick(const FVector& P)
{
	Dest = -1; TArray<int32> O; for (int32 I = 0; I < Spots.Num(); ++I) O.Add(I); O.Sort([&](int32 A, int32 B) { return FVector::DistSquared(Spots[A].P, P) < FVector::DistSquared(Spots[B].P, P); });
	FHeld H; for (int32 I : O) if (Bay(I, H)) { Dest = I; DestH = UAssetManager::GetStreamableManager().RequestAsyncLoad(Meshes(H.S), FStreamableDelegate(), FStreamableManager::AsyncLoadHighPriority); return true; } return false;
}
bool USASpots::Go(FString& Name)
{
	ASACar* M = Me(); FHeld H; if (!M || Dest < 0) return false; if (!Bay(Dest, H) && !(Pick(M->GetActorLocation()) && Bay(Dest, H))) { Dest = -1; return false; }   // 等待的一秒多里被车占了就另选
	if (const int32 K = Held.IndexOfByPredicate([&](const FHeld& X) { return X.Spot == Dest; }); K >= 0) Kill(K); M->Adopt(H.S, H.T); Name = FString::Printf(TEXT("%s   换乘 %s"), *Spots[Dest].Name, *Short(M->Vis->Spec().Name)); Aim = 0; Still = 0; Dest = -1; if (DestH) DestH->ReleaseHandle(); DestH.Reset(); return true;
}

// ---------------------------------------------------------------- 车位小牌

/** 车位右侧立一块 P 牌；白线框画在路面贴图里（stage3/scripts/road_marks.py） */
void USASpots::Mark(int32 I)
{
	Marked[I] = 1; const FTransform T(FRotator(0, Spots[I].Yaw, 0), Spots[I].P); UWorld* W = GetWorld(); FCollisionQueryParams Pm(NAME_None, false, Me()); auto Z = [&](const FVector& P, float Up, float Dn, float& Out) { FHitResult H; if (!W->LineTraceSingleByChannel(H, P + FVector(0, 0, Up), P - FVector(0, 0, Dn), ECC_Visibility, Pm)) return false; Out = H.ImpactPoint.Z; return H.ImpactNormal.Z > .8f; };
	struct FGeo { TArray<FVector> V, N; TArray<int32> F; TArray<FVector2D> U; TArray<FColor> C; void Quad(const FVector& A, const FVector& B, const FVector& C0, const FVector& D, const FVector& Nm, FColor Cl) { const int32 K = V.Num(); for (const FVector& X : { A, B, C0, D }) { V.Add(X); N.Add(Nm); U.Add(FVector2D::ZeroVector); C.Add(Cl); } const bool b = (FVector::CrossProduct(B - A, C0 - A) | Nm) < 0; for (int32 X : { 0, 1, 2, 0, 2, 3 }) F.Add(K + X); if (!b) for (int32 X = F.Num() - 6; X < F.Num(); X += 3) ::Swap(F[X + 1], F[X + 2]); } } Pn, Gl;
	// 牌子：立在护栏外侧（碰不到车），没有护栏就立在车位后角外
	float Zg = Spots[I].P.Z; const FVector Ft = T.TransformPosition(FVector(-150, 205, 0)); if (!Z(Ft, 500, 400, Zg)) Zg = Spots[I].P.Z - 60; const float Top = FMath::Max(Zg, Spots[I].P.Z) + 250; const FTransform Bd(FRotator(0, Spots[I].Yaw, 0), FVector(Ft.X, Ft.Y, Top)); auto At = [&](float X, float Y, float H) { return Bd.TransformPosition(FVector(X, Y, H)); }; const FVector Out = -T.GetUnitAxis(EAxis::Y), Fw = T.GetUnitAxis(EAxis::X); const FColor Steel(120, 124, 128, 110), Blue(10, 46, 150, 90);
	for (int32 K = 0; K < 8; ++K) { const float A = K * PI / 4, E = A + PI / 4; const FVector Na = Fw * FMath::Cos((A + E) / 2) + Out * FMath::Sin((A + E) / 2), Pa = (Fw * FMath::Cos(A) + Out * FMath::Sin(A)) * 3, Pe = (Fw * FMath::Cos(E) + Out * FMath::Sin(E)) * 3, O = At(0, 5, 0), Dn(0, 0, Zg - Top - 20); Pn.Quad(O + Pa, O + Pe, O + Pe + Dn, O + Pa + Dn, Na, Steel); }
	const float Hw = 27, Hh = 27; for (float Sg : { 1.f, -1.f }) { const float Y = Sg > 0 ? -1.5f : 1.5f; Pn.Quad(At(-Hw, Y, Hh), At(Hw, Y, Hh), At(Hw, Y, -Hh), At(-Hw, Y, -Hh), Out * Sg, Blue); } Pn.Quad(At(-Hw, -1.5f, Hh), At(Hw, -1.5f, Hh), At(Hw, 1.5f, Hh), At(-Hw, 1.5f, Hh), FVector::UpVector, Blue); Pn.Quad(At(-Hw, -1.5f, -Hh), At(Hw, -1.5f, -Hh), At(Hw, 1.5f, -Hh), At(-Hw, 1.5f, -Hh), -FVector::UpVector, Blue); for (float X : { -Hw, Hw }) Pn.Quad(At(X, -1.5f, Hh), At(X, 1.5f, Hh), At(X, 1.5f, -Hh), At(X, -1.5f, -Hh), Fw * FMath::Sign(X), Blue);
	// 从路上看（朝 Out 方向）左手边是车头方向 +X：字从 +X 往 -X 排
	const FColor Lit(235, 238, 240, 120); const float Y = -2.2f; Gl.Quad(At(11, Y, 18), At(5, Y, 18), At(5, Y, -18), At(11, Y, -18), Out, Lit); const float Cz = 7.5f, Ro = 10.5f, Ri = 4.8f, Cx = 0; Gl.Quad(At(5, Y, Cz + Ro), At(Cx, Y, Cz + Ro), At(Cx, Y, Cz + Ri), At(5, Y, Cz + Ri), Out, Lit); Gl.Quad(At(5, Y, Cz - Ri), At(Cx, Y, Cz - Ri), At(Cx, Y, Cz - Ro), At(5, Y, Cz - Ro), Out, Lit);
	for (int32 K = 0; K < 10; ++K) { const float A = PI / 2 - K * PI / 10, E = A - PI / 10; Gl.Quad(At(Cx - Ro * FMath::Cos(A), Y, Cz + Ro * FMath::Sin(A)), At(Cx - Ro * FMath::Cos(E), Y, Cz + Ro * FMath::Sin(E)), At(Cx - Ri * FMath::Cos(E), Y, Cz + Ri * FMath::Sin(E)), At(Cx - Ri * FMath::Cos(A), Y, Cz + Ri * FMath::Sin(A)), Out, Lit); }
	AActor* A = City.Get(); auto* C = NewObject<UProceduralMeshComponent>(A); C->SetupAttachment(A->GetRootComponent()); C->SetUsingAbsoluteLocation(true); C->SetUsingAbsoluteRotation(true); C->SetMobility(EComponentMobility::Movable); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetCastShadow(true); C->SetCullDistance(22000); C->RegisterComponent(); C->SetWorldTransform(FTransform::Identity);
	int32 K = 0; for (const TPair<const FGeo*, const TCHAR*>& G : { TPair<const FGeo*, const TCHAR*>(&Pn, TEXT("Paint")), TPair<const FGeo*, const TCHAR*>(&Gl, TEXT("Glow")) }) { C->CreateMeshSection(K, G.Key->V, G.Key->F, G.Key->N, G.Key->U, G.Key->C, TArray<FProcMeshTangent>(), false); C->SetMaterial(K++, LoadObject<UMaterialInterface>(nullptr, *FString::Printf(TEXT("/Game/City/Materials/M_%s.M_%s"), G.Value, G.Value))); }
}
