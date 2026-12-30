#include "SAGhost.h"
#include "SACar.h"
#include "SAChassis.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAMap.h"
#include "SASettings.h"
#include "SANav.h"
#include "SARace.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/AudioComponent.h"
#include "Components/CapsuleComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/AssetManager.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Algo/MinElement.h"
#include "Sound/SoundAttenuation.h"
#include "AudioMixerBlueprintLibrary.h"
#include "AudioDevice.h"
#include "Sound/SoundBase.h"
#include "EngineUtils.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "UnrealClient.h"

namespace
{
	// 以下都是玩法取值，不是物理量，可按手感改
	constexpr float NearCm = 2500;                             // 离她 25 m 内显形（恢复正常反光）
	constexpr float FarMin = 15000, FarA = 28000, FarB = 46000; // 在前方 280~460 m 的路上选点；离玩家不到 150 m 就不再出现，不当面冒出
	constexpr float OffK = 1.6f, Fall = .8f;                     // 远到显形距离的 1.6 倍（40 m）又变回黑影，用 0.8 秒；留出差距免得在边界上闪
	constexpr float Walk = 30, Turn = 10;                       // 飘动 0.3 m/s（常人步行约 1.4 m/s 的五分之一），转身每秒 10°（掉头要 18 秒）
	constexpr float QuietCm = 25000, ThinCm = 10000; constexpr int32 ThinN = 2; // 周围 250 m 内持续清走看不见的车；出现那一刻 100 m 内最多 2 辆
	constexpr float WaitA = 10, WaitB = 30, Retry = 6, Rise = .06f;     // 两次之间隔 10~30 秒，没出成 6 秒后再找；显形用 0.06 秒
	constexpr float SeeCm = 6000;                               // 她在画面里、中间没有遮挡、离镜头 60 m 内算“看见”（约为近光灯照到的距离，再远只剩几个像素的黑影）
	constexpr float LeaveCm = 30000;                            // 玩家离她 300 m 以上、并且看不见她 3 秒才消失；比受影响的 250 m 远，灯恢复时玩家不在里面
	constexpr float RedCm = 25000, HearIn = 1200, HearOut = 11000;   // 周围的灯闪烁、熄灭、变红的范围 250 m，更远的灯照常；歌声 12 m 内全音量，到 120 m 听不见
	const TCHAR* TunePath = TEXT("/Game/Ghost/Ghost_Song.Ghost_Song");
	const TCHAR* MeshPath = TEXT("/Game/Ghost/SM_Ghost.SM_Ghost");
	constexpr float Tall = 175, HalfH = Tall / 2, Rad = 26;    // 身高 1.75 m（用户定）；模型原高 1.62 m，整体等比放大；碰撞体同高
	constexpr float SlowKmh = 20, Gap = 80;                     // 低于 20 km/h 碰到她不扣血、不损车，她照样在、照样走；她走到离车身 0.8 m（身子到车约半米）就停
	constexpr float FaceYaw = 90;                               // 模型的脸朝哪边：摆放时转到朝向来车
}

// ---------------------------------------------------------------- 她

ASAGhost::ASAGhost()
{
	Body = CreateDefaultSubobject<UCapsuleComponent>(TEXT("Body")); RootComponent = Body; Body->SetMobility(EComponentMobility::Movable); Body->InitCapsuleSize(Rad, HalfH); Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); Body->SetCollisionObjectType(ECC_WorldStatic); Body->SetCollisionResponseToAllChannels(ECR_Ignore); Body->SetCollisionResponseToChannel(ECC_Vehicle, ECR_Block); Body->SetCanEverAffectNavigation(false);
	Mesh = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Mesh")); Mesh->SetupAttachment(Body); Mesh->SetRelativeLocation(FVector(0, 0, -HalfH)); Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision); Mesh->SetCustomPrimitiveDataFloat(0, 0);
}
void ASAGhost::Dress(UStaticMesh* M) { Mesh->SetStaticMesh(M); const FBox B = M->GetBoundingBox(); const float Sc = Tall / float(B.Max.Z - B.Min.Z); Mesh->SetRelativeScale3D(FVector(Sc)); Mesh->SetRelativeLocationAndRotation(FVector(0, 0, -HalfH - B.Min.Z * Sc), FRotator(0, -FaceYaw, 0)); }
void ASAGhost::Show(float X) { K = X; Mesh->SetCustomPrimitiveDataFloat(0, X); }
static constexpr float SingAt = 15.f;   // 歌的前 15 s 是器乐前奏，她在场只有几十秒，靠近就从人声（15.25 s）起；之后整首循环
void ASAGhost::Sing(USoundBase* S)
{
	if (!S || Song) return; Song = NewObject<UAudioComponent>(this); Song->SetupAttachment(Body); Song->SetRelativeLocation(FVector(0, 0, 70)); Song->bAutoActivate = false; Song->bAutoDestroy = false; Song->bAllowSpatialization = true; Song->SetSound(S);
	FSoundAttenuationSettings A; A.bAttenuate = A.bSpatialize = true; A.DistanceAlgorithm = EAttenuationDistanceModel::NaturalSound; A.dBAttenuationAtMax = -40; A.AttenuationShapeExtents = FVector(HearIn); A.FalloffDistance = HearOut - HearIn + 1200; A.NonSpatializedRadiusStart = 600; A.NonSpatializedRadiusEnd = 300; Song->bOverrideAttenuation = true; Song->AttenuationOverrides = A;
	Song->SetVolumeMultiplier(FSASettings::Get().VolSfx * FSASettings::Get().VolMaster); Song->RegisterComponent(); Song->FadeIn(.2f, 1, SingAt);
}
void ASAGhost::Hush(float Fade) { if (Song) Song->FadeOut(Fade, 0); }
bool ASAGhost::Slow(const FVector& V0) { return V0.Size() * .036f < SlowKmh; }
void ASAGhost::Struck(USAChassis& Ch, bool bMe, const FVector& V0, const FVector& J, const FHitResult& H)
{
	if (bSpent || Slow(V0)) return; bSpent = true; const double Now = GetWorld()->GetTimeSeconds();
	FVector Nm = J.GetSafeNormal(); if (Nm.IsNearlyZero()) Nm = H.ImpactNormal; if (V0.Dot(Nm) > 0) Nm = -Nm; const float Vn = float(-V0.Dot(Nm)), Dv = FMath::Clamp(float(J.Size()) / float(Ch.Sim.s.mass), Vn, Vn * 1.1f);   // 固定刚体：法向至少停住；冲量多出来的是回弹，封顶 10%
	const FVector V = V0 + Nm * Dv; const float Vb = float(V0.Size()) * .036f, Va = float(V.Size()) * .036f; if (bMe) { bStruck = true; Before = Vb; Slide = float((V0 + Nm * Vn).Size()) * .036f; After = Va; } Ch.SetPhysicsLinearVelocity(V); Ch.Hp = Ch.HpMax() * Left; Ch.DeadAt = -1; Ch.HurtAt = Now; Ch.Shield = FMath::Max(Ch.Shield, Now + .5);   // 同一次撞击的余波半秒内不再扣血，免得从 1% 直接归零
	if (!bMe) { ++NpcHits; NpcHp = Ch.HpF(); }
	UE_LOG(LogTemp, Display, TEXT("SA_GHOST 撞上 %s %s 撞前 %.0f km/h 撞后 %.0f km/h（冲量折合 %.0f km/h）血量 %.1f%%"), bMe ? TEXT("玩家") : TEXT("别的车"), *Ch.CarId, Vb, Va, J.Size() / Ch.Sim.s.mass * .036f, Ch.HpF() * 100);
}

// ---------------------------------------------------------------- 出现与消失

bool USAGhosts::ShouldCreateSubsystem(UObject* Outer) const { return !IsRunningCommandlet() && (USARace::Wanted() || FCString::Stristr(FCommandLine::Get(), TEXT("-SAGhostTest")) || FCString::Stristr(FCommandLine::Get(), TEXT("-SAGhostFreq"))) && Super::ShouldCreateSubsystem(Outer); }
ASAGameMode* USAGhosts::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }
void USAGhosts::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); if (!Game()) return; TArray<FString> T, Q; FFileHelper::LoadFileToStringArray(T, *(FPaths::ProjectContentDir() / TEXT("Data/ghost.txt")));
	for (const FString& X : T) { Q.Reset(); X.ParseIntoArrayWS(Q); if (Q.Num() < 6 || Q[0].StartsWith(TEXT("#"))) continue; auto F = [&](int32 I) { return FCString::Atof(*Q[I]); }; L.Add({ Q[0], FVector(F(1), F(2), F(3)), F(4), F(5) }); }
	if (!L.Num()) UE_LOG(LogTemp, Error, TEXT("SA_GHOST ghost.txt 读取失败")); Cool = FMath::FRandRange(WaitA, WaitB) * .5f; if (TActorIterator<ASACity> I(&W); I) City = *I;
}
/** 只在夜晚的自由驾驶里 */
bool USAGhosts::Allowed() const
{
	const ASAGameMode* X = Game(); if (!X || !X->Car || !X->bPlaced || X->TimeMode != 2 || X->bAttract) return false; const ASACar& C = *X->Car; if (C.bGarage || C.bFrozen || C.bViewLock) return false; const USARace* R = USARace::Of(this); return !(R && R->bRacing);
}
/** 沿玩家所在车道往前走 Len 厘米；岔口取最直的一条 */
bool USAGhosts::Ahead(const FVector& P, const FVector& F, float Len, TArray<FStep>& O) const
{
	const USAMap* M = GetWorld()->GetSubsystem<USAMap>(); const FSANet* N = M ? M->Net() : nullptr; O.Reset(); if (!N) return false; TArray<FSANet::FNear> B; N->Near(P, 350, 400, B); int32 I = -1; float Bd = .5f; const FVector2f F2(FVector2D(F).GetSafeNormal());
	for (const auto& X : B) if (const float D = N->Dir(X.I) | F2; D > Bd) { Bd = D; I = X.I; } if (I < 0) return false; float S = 0; O.Add({ FVector(N->P[I]), 0 });
	for (int32 K = 0; K < 3000 && S < Len; ++K)
	{
		int32 J = N->Next(I); if (J >= 0 && !(N->Fl[J] & 1)) J = -1;
		if (J < 0 && N->Out.IsValidIndex(I + 1)) { float Bt = .2f; for (int32 E = N->Out[I]; E < N->Out[I + 1]; ++E) if (const float D = N->Dir(N->Links[E].B) | N->Dir(I); D > Bt) { Bt = D; J = N->Links[E].B; } }
		if (J < 0) break; S += FVector3f::Dist(N->P[I], N->P[J]); I = J; O.Add({ FVector(N->P[I]), S });
	}
	return O.Num() > 1;
}
int32 USAGhosts::Cars(const FVector& P, float R) const { TArray<TPair<FVector, FVector>> Q; if (City.IsValid()) City->NearCars(P, R, Q); return Q.Num(); }
/** 落到路面上，并确认站的地方是空的 */
bool USAGhosts::Stand(const FSpot& S, FVector& Out) const
{
	FHitResult H; FCollisionQueryParams Q(NAME_None, false); if (!GetWorld()->LineTraceSingleByChannel(H, S.P + FVector(0, 0, 200), S.P - FVector(0, 0, 200), ECC_Visibility, Q) || H.ImpactNormal.Z < .9f) return false; Out = H.ImpactPoint;
	return !GetWorld()->OverlapBlockingTestByChannel(Out + FVector(0, 0, 100), FQuat::Identity, ECC_Vehicle, FCollisionShape::MakeCapsule(40, 75), Q) && !(City.IsValid() && City->Clear(Out + FVector(0, 0, 90), Out + FVector(0, 0, 90.5f), 40) < 1);
}
bool USAGhosts::Pick()
{
	const ASACar& C = *Game()->Car; TArray<FStep> W; if (!Ahead(C.GetActorLocation(), C.GetActorForwardVector(), FarB, W)) return false; TArray<TPair<int32, FVector>> Ok;
	for (int32 I = 0; I < L.Num(); ++I)
	{
		if (I == LastAt || FVector::DistSquared(L[I].P, C.GetActorLocation()) > FarB * FarB) continue; int32 B = -1; double Bd = FMath::Square(L[I].W / 2 + 200);
		for (int32 J = 1; J < W.Num(); ++J) if (FMath::Abs(W[J].P.Z - L[I].P.Z) < 300) if (const double D = FVector::DistSquared2D(W[J].P, L[I].P); D < Bd) { Bd = D; B = J; }
		if (B > 0 && W[B].S > FarA) { const FVector D = (W[B].P - W[FMath::Max(B - 3, 0)].P).GetSafeNormal2D(); if (!D.IsNearlyZero()) Ok.Emplace(I, D); }
	}
	if (!Ok.Num()) return false; const FVector Me = C.GetActorLocation(); auto Busy = [&](const TPair<int32, FVector>& X) { const FVector& Y = L[X.Key].P; return FMath::Max(Cars(Y, ThinCm), Cars((Me + Y) / 2, float(FVector::Dist(Me, Y)) / 2)); };
	TArray<TPair<int32, FVector>> Few; for (const auto& X : Ok) if (Busy(X) <= ThinN) Few.Add(X); if (Few.Num()) Ok = MoveTemp(Few); else if (Ok.Num() > 1) Ok = { *Algo::MinElementBy(Ok, Busy) };   // 先挑此刻车少的地方
	const auto& X = Ok[FMath::RandHelper(Ok.Num())]; FVector P; if (!Stand(L[X.Key], P)) { UE_LOG(LogTemp, Display, TEXT("SA_GHOST 点 %d %s 站不住，换一处"), X.Key, *L[X.Key].Road); LastAt = X.Key; return false; } At = X.Key; Pos = P; From = -X.Value; return true;
}
void USAGhosts::Drop(const TCHAR* Why, float Next) { if (At >= 0) UE_LOG(LogTemp, Display, TEXT("SA_GHOST 消失：%s"), Why); if (G) G->Destroy(); G = nullptr; if (At >= 0) LastAt = At; At = -1; Cool = Next; Gone = Life = 0; MinD = 1e9f; bMet = false; if (City.IsValid()) City->QuietR = City->RedGoal = 0, City->bGhost = City->bGhostStill = false; }

/** 玩家此刻看得见她吗：在画面里、离镜头 SeeCm 内、中间没有东西挡住 */
bool USAGhosts::Sight() const
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC || !PC->PlayerCameraManager) return false; const FVector E = PC->PlayerCameraManager->GetCameraLocation(), T = Pos + FVector(0, 0, 130), Q = PC->PlayerCameraManager->GetCameraRotation().UnrotateVector(T - E); const float Th = FMath::Tan(FMath::DegreesToRadians(PC->PlayerCameraManager->GetFOVAngle() * .5f));
	if (Q.X <= 0 || Q.SizeSquared() > SeeCm * SeeCm || FMath::Abs(Q.Y) > Q.X * Th || FMath::Abs(Q.Z) > Q.X * Th * .5625f) return false; FHitResult H; FCollisionQueryParams Pm(NAME_None, false, Game()->Car); Pm.AddIgnoredActor(G); return !GetWorld()->LineTraceSingleByChannel(H, E, T, ECC_Visibility, Pm);
}

/** 被撞过就定住。否则极慢地转向玩家并飘过去。贴着路面走；前面是墙、护栏、台阶或没有路面就停在原地，只转身 */
void USAGhosts::Creep(float Dt)
{
	City->QuietP = City->GhostP = Pos; City->bGhost = true; City->bGhostStill = G->bSpent; if (G->bSpent) return; const ASACar* C = Game()->Car; const FVector To = C->GetActorLocation() - Pos; const float Want = float(To.Rotation().Yaw); Yaw = FMath::FixedTurn(Yaw, Want, Turn * Dt); FVector Nx = Pos;
	FVector Near; const float Away = C->Chassis->GetDistanceToCollision(Pos + FVector(0, 0, 60), Near); if (Away < 0 ? To.Size2D() > 400 : Away > Gap)   // 量到车身碰撞体的距离，走到车前就停；车开走了再接着跟
	{
		const FVector Q = Pos + To.GetSafeNormal2D() * Walk * Dt, F = To.GetSafeNormal2D(); FCollisionQueryParams Pm(NAME_None, false, C); Pm.AddIgnoredActor(G); FHitResult H, B; if (GetWorld()->LineTraceSingleByChannel(H, Q + FVector(0, 0, 60), Q - FVector(0, 0, 60), ECC_Visibility, Pm) && H.ImpactNormal.Z > .9f && FMath::Abs(H.ImpactPoint.Z - Pos.Z) < 12
			&& !GetWorld()->SweepSingleByChannel(B, Pos + FVector(0, 0, 100), Pos + FVector(0, 0, 100) + F * 40, FQuat::Identity, ECC_Vehicle, FCollisionShape::MakeCapsule(Rad, 76), Pm)) Nx = H.ImpactPoint;
	}
	Pos = Nx; G->SetActorLocationAndRotation(Pos + FVector(0, 0, HalfH + 1), FRotator(0, Yaw, 0));
}
void USAGhosts::Tick(float Dt)
{
	Super::Tick(Dt); if (!L.Num() || Dt <= 0 || !Game() || !Game()->Car || !Game()->bPlaced || GetWorld()->IsPaused()) return; if (!City.IsValid()) if (TActorIterator<ASACity> I(GetWorld()); I) City = *I;
	Test(Dt); if (FCString::Stristr(FCommandLine::Get(), TEXT("-SAGhostShots")) && G) return; if (!Allowed()) { if (At >= 0) Drop(TEXT("不是夜晚自由驾驶"), FMath::FRandRange(WaitA, WaitB) * .5f); return; }
	if (!Model && !Load.IsValid()) Load = UAssetManager::GetStreamableManager().RequestAsyncLoad(FSoftObjectPath(MeshPath)); if (!Model && Load->HasLoadCompleted()) { Model = Cast<UStaticMesh>(Load->GetLoadedAsset()); if (!Model) { UE_LOG(LogTemp, Error, TEXT("SA_GHOST 模型读取失败")); L.Reset(); return; } }
	if (!Tune && !bNoTune) { if (!LoadT.IsValid()) LoadT = UAssetManager::GetStreamableManager().RequestAsyncLoad(FSoftObjectPath(TunePath)); if (!LoadT.IsValid() || LoadT->HasLoadCompleted()) { Tune = LoadT.IsValid() ? Cast<USoundBase>(LoadT->GetLoadedAsset()) : nullptr; bNoTune = !Tune; if (bNoTune) UE_LOG(LogTemp, Error, TEXT("SA_GHOST 歌读取失败")); } }
	const ASACar& C = *Game()->Car; const FVector P = C.GetActorLocation(); const float V = float(C.GetVelocity().Size());
	if (At < 0) { if ((Cool -= Dt) > 0 || (Scan += Dt) < 1) return; Scan = 0; if (V > 500 && Pick()) { City->QuietP = Pos; City->QuietR = QuietCm; UE_LOG(LogTemp, Display, TEXT("SA_GHOST 选点 %d %s 距 %.0f m"), At, *L[At].Road, FVector::Dist(P, Pos) / 100); } return; }
	const float D = float(FVector::Dist(P, Pos)); if ((Scan += Dt) > .25f) { Scan = 0; City->Hush(); }
	if (!G)
	{
		if (D < FarMin || D > FarB * 1.3f) { Drop(D < FarMin ? TEXT("周围车太多，这次不出现") : TEXT("玩家没往这边来"), Retry); return; } if (!Model || Cars(Pos, ThinCm) > ThinN || Cars((P + Pos) / 2, D / 2) > ThinN) return;   // 玩家到她之间的车会跟着一起到，也算进去
		FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; G = GetWorld()->SpawnActor<ASAGhost>(Pos + FVector(0, 0, HalfH + 1), From.Rotation(), Sp); if (!G) return; G->Dress(Model); G->Show(0); Yaw = float(From.Rotation().Yaw); MinD = D; City->Haunt(Pos, RedCm);
		UE_LOG(LogTemp, Display, TEXT("SA_GHOST 出现 %d %s 距 %.0f m，100 m 内有车 %d 辆"), At, *L[At].Road, D / 100, Cars(Pos, ThinCm)); return;
	}
	if (Tune && !G->Song && D < HearOut + 1000) { G->Sing(Tune); UE_LOG(LogTemp, Display, TEXT("SA_GHOST 开口唱 距 %.0f m"), D / 100); } if (G->Song) G->Song->SetVolumeMultiplier(FSASettings::Get().VolSfx * FSASettings::Get().VolMaster);
	Life += Dt; Creep(Dt); const float On = NearCm; if (!G->bLit && D < On && FMath::Abs(P.Z - Pos.Z) < 500) { G->bLit = true; G->Came = V; UE_LOG(LogTemp, Display, TEXT("SA_GHOST 显形 距 %.1f m 车速 %.0f km/h，100 m 内有车 %d 辆"), D / 100, V * .036f, Cars(Pos, ThinCm)); }
	else if (G->bLit && D > On * OffK) { G->bLit = false; UE_LOG(LogTemp, Display, TEXT("SA_GHOST 变回黑影 距 %.1f m"), D / 100); }
	if (G->bLit ? G->K < 1 : G->K > 0) G->Show(FMath::Clamp(G->K + (G->bLit ? Dt / Rise : -Dt / Fall), 0.f, 1.f)); MinD = FMath::Min(MinD, D);
	if (!G->bSeen && Sight()) { G->bSeen = true; UE_LOG(LogTemp, Display, TEXT("SA_GHOST 看见 距 %.1f m 车速 %.0f km/h，灯熄灭"), D / 100, V * .036f); } bMet |= G->bSeen || G->bSpent; City->RedMode = G->bSpent ? ASACity::Crimson : G->bSeen ? ASACity::Dark : ASACity::Flick;
	Gone = City->Seen(Pos + FVector(0, 0, 80), 150) ? 0 : Gone + Dt; if (D > FarB * 1.3f || (Gone > 3 && D > FMath::Max(LeaveCm, MinD + 15000))) { if (bMet) Drop(TEXT("开远了"), FMath::FRandRange(WaitA, WaitB)); else Drop(TEXT("玩家没往这边来"), Retry); }   // 只看距离：玩家不离远她就一直在
}

// ---------------------------------------------------------------- 走查：-SAAuto=0 -SANight -SAGhostTest

/** 每条偏僻路取一点：把车放到前面约 380 m 处，沿车道开过去，快到时对准她撞，再穿过去开远。最后查白天与比赛中不出现 */
void USAGhosts::Test(float Dt)
{
	static const bool bOn = FCString::Stristr(FCommandLine::Get(), TEXT("-SAGhostTest")) != nullptr; if (!bOn) return; ASAGameMode* X = Game(); ASACar* C = X->Car; static TArray<int32> Q; static int32 I = -1, Bad = 0, Ph = 0, Mc = 0, Tk = 0; static float T = 0, V0 = 0, Hm = 100, Dl = 0, Vp = 0; static FVector P0; static bool bOff = false; static int32 Lf = 0, Mb = 0, Ml = 0; static int32 Rl = 0, Ol = 0; static float Sl = 0, Stop = 1e9f, Vb = 0; static float Mv = 0; static bool bSeen = false, bDark = false, bHit = false; static TArray<FStep> W; static FVector Hp;
	auto Ck = [&](const FString& S, bool b) { Bad += !b; UE_LOG(LogTemp, Display, TEXT("SA_GHOST_T %s %s"), b ? TEXT("通过") : TEXT("失败"), *S); };
	auto Shot = [&](const TCHAR* N) { if (FApp::CanEverRender()) FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/ghost_%d_%s.png"), Q[I], N), false, false); };
	T += Dt; if (I < 0) { if (T < 4) return; int32 One = -1; FParse::Value(FCommandLine::Get(), TEXT("SAGhostAt="), One); for (int32 J = 0; J < L.Num(); ++J) if (One < 0 || J == One) Q.Add(J); {   // 每个点在游戏里到底轮不轮得到：路网上逐点往前走一遍
			const USAMap* M = GetWorld()->GetSubsystem<USAMap>(); const FSANet* N = M ? M->Net() : nullptr; TSet<int32> R; TMap<FString, FIntPoint> Rd; TArray<FStep> A;
			if (N) for (int32 J = 0; J < N->Num(); J += 5) { if (!(N->Fl[J] & 1)) continue; const FVector Pj(N->P[J]); bool bNear = false; for (const FSpot& Y : L) bNear |= FVector::DistSquared(Y.P, Pj) < FarB * FarB; if (!bNear || !Ahead(Pj, FVector(FVector2D(N->Dir(J)), 0), FarB, A)) continue; for (int32 K = 0; K < L.Num(); ++K) if (!R.Contains(K)) for (const FStep& Y : A) if (Y.S > FarA && FMath::Abs(Y.P.Z - L[K].P.Z) < 300 && FVector::DistSquared2D(Y.P, L[K].P) < FMath::Square(L[K].W / 2 + 200)) { R.Add(K); break; } }
			for (int32 K = 0; K < L.Num(); ++K) { FIntPoint& Z = Rd.FindOrAdd(L[K].Road); ++Z.Y; Z.X += R.Contains(K); } FString O; for (int32 K = 0; K < L.Num(); ++K) if (!R.Contains(K)) O += FString::Printf(TEXT(" [轮不到 %d %s %s]"), K, *L[K].Road, *L[K].P.ToCompactString()); for (const auto& Z : Rd) O += FString::Printf(TEXT(" %s %d/%d"), *Z.Key, Z.Value.X, Z.Value.Y); for (int32& K : Q) if (!R.Contains(K)) for (int32 J = 0; J < L.Num(); ++J) if (R.Contains(J) && L[J].Road == L[K].Road) { K = J; break; }   // 抽到轮不到的点就换同一条路上能到的
			UE_LOG(LogTemp, Display, TEXT("SA_GHOST_T 轮得到的点 %d/%d：%s"), R.Num(), L.Num(), *O);
		}
		C->bAutoKeys = true; I = 0; Ph = 0; T = 0; }
	static const bool bPic = FCString::Stristr(FCommandLine::Get(), TEXT("-SAGhostShots")) != nullptr;   // 近景：正面全身、脸、侧面、背面，各拍黑影与显形
	if (bPic && I == 0)
	{
		static ACameraActor* Cm = nullptr; static int32 K = 0; const FSpot& S = L[Q[0]]; if (!Model) { T = 0; return; } if (!G) { Drop(TEXT("拍照"), 1e6f); FTransform Tr; C->Settle(S.P - FRotator(0, S.Yaw, 0).Vector() * 1500, S.Yaw, Tr); C->ResetTo(Tr); At = Q[0]; Stand(S, Pos); FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; G = GetWorld()->SpawnActor<ASAGhost>(Pos + FVector(0, 0, HalfH + 1), FRotator(0, S.Yaw + 180, 0), Sp); G->Dress(Model); G->bStruck = true; Yaw = S.Yaw + 180; Cm = GetWorld()->SpawnActor<ACameraActor>(); Cm->GetCameraComponent()->bConstrainAspectRatio = false; Cm->GetCameraComponent()->SetFieldOfView(40); auto* PC = GetWorld()->GetFirstPlayerController(); PC->SetViewTarget(Cm); if (PC->GetHUD()) PC->GetHUD()->bShowHUD = false; T = -12; }
		static const TCHAR* Nm[] = { TEXT("front"), TEXT("face"), TEXT("side"), TEXT("back") }; const int32 A = K / 2; if (A >= 4)   // 帧时间：她占满画面时与藏起来时各 120 帧，来回两遍
		{
			static double T0 = 0, Sum[2] = {}; static int32 Fr = 0; const int32 Ph9 = Fr / 150; const double Nw = FPlatformTime::Seconds(); G->SetActorHiddenInGame(Ph9 & 1); if (Fr % 150 >= 30) Sum[Ph9 & 1] += Nw - T0; T0 = Nw; if (++Fr >= 900) { UE_LOG(LogTemp, Display, TEXT("SA_GHOST_T 帧时间 有她 %.2f ms 没她 %.2f ms"), Sum[0] / 360 * 1000, Sum[1] / 360 * 1000); FPlatformMisc::RequestExit(false); } return;
		} const FVector F = G->GetActorForwardVector(), R = G->GetActorRightVector(); const float Hh = A == 1 ? 154 : 92; const FVector Dr = A == 2 ? R : A == 3 ? -F : F, Eye = Pos + Dr * (A == 1 ? 90 : 290) + FVector(0, 0, Hh); Cm->SetActorLocationAndRotation(Eye, (Pos + FVector(0, 0, Hh) - Eye).Rotation()); G->Show(K % 2);
		static bool bT = false; if (T > 1.5f && !bT) { bT = true; FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/ghostp_%s_%d.png"), Nm[A], K % 2), false, false); } if (T > 2) { T = 0; bT = false; ++K; } return;
	}
	if (I >= Q.Num())
	{
		if (Ph == 0) { const FSpot& S = L[Q[0]]; At = Q[0]; Pos = S.P; FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; G = GetWorld()->SpawnActor<ASAGhost>(Pos + FVector(0, 0, HalfH + 1), FRotator::ZeroRotator, Sp); X->TimeMode = 0; Ph = 1; T = 0; return; }
		if (Ph == 1 && T > .2f) { Ck(TEXT("天一亮就消失"), !G && At < 0); Cool = 0; Ph = 2; T = 0; return; }
		if (Ph == 2) { C->KeyThrottle = 1; Cool = 0; if (T < 5) return; Ck(TEXT("白天不出现"), !G && At < 0); Ck(FString::Printf(TEXT("她走后周围的灯恢复，半径 %.0f 亮度 %.0f"), City->RedR, City->RedZ), City->RedR <= 0 && City->RedZ == 1); UE_LOG(LogTemp, Display, TEXT("SA_GHOST_T 完成 失败 %d"), Bad); Ph = 3; FPlatformMisc::RequestExit(false); } return;
	}
	const FSpot& S = L[Q[I]]; const FVector P = C->GetActorLocation();
	// 录整机输出查歌：-UseFixedTimeStep -DeterministicAudio -SAGhostRec-RenderOffscreen（离线渲染，不出声；-benchmark 会关掉声音设备；-nullrhi 不画画面，听者停在原点，录不到）。开口起录 20 s，写到 Saved/BouncedWavFiles/Ghost_Rec名字.wav
	static const bool bRec = FCString::Stristr(FCommandLine::Get(), TEXT("-SAGhostRec")) != nullptr; static float RecT = -1; if (bRec) { if (RecT < 0 && G && G->Song) { RecT = 0; UAudioMixerBlueprintLibrary::StartRecordingOutput(this, 20); } else if (RecT >= 0 && RecT < 20) { const float Was = RecT; RecT += Dt; if (int(Was) != int(RecT) && G && G->Song) { const FVector Lp = GetWorld()->GetFirstPlayerController()->PlayerCameraManager->GetCameraLocation(); UE_LOG(LogTemp, Display, TEXT("SA_GHOST_R %d s 镜头离她 %.0f m 状态 %d 音量 %.2f 实时倍率 %.2f"), int(RecT), FVector::Dist(Lp, Pos) / 100, int(G->Song->GetPlayState()), G->Song->VolumeMultiplier, GetWorld()->GetAudioDeviceRaw() ? GetWorld()->GetAudioDeviceRaw()->GetTransientPrimaryVolume() : -1.f); } if (RecT >= 20) { FString Nm; FParse::Value(FCommandLine::Get(), TEXT("SARecName="), Nm); UAudioMixerBlueprintLibrary::StopRecordingOutput(this, EAudioRecordingExportType::WavFile, TEXT("Ghost_Rec") + Nm, TEXT("")); UE_LOG(LogTemp, Display, TEXT("SA_GHOST_R 录完")); } } else if (RecT >= 20 && (RecT += Dt) > 25) FPlatformMisc::RequestExit(false); }
	// 慢速走查 -SAGhostSlow：以 12 km/h 顶上去，再倒开 5 m 停住，等她走过来
	static const bool bSlow = FCString::Stristr(FCommandLine::Get(), TEXT("-SAGhostSlow")) != nullptr; if (bSlow)
	{
		static float Lo = 1e9f, Vt = 0, Tq = 0; static FVector A0; FVector Nr; const float Aw = C->Chassis->GetDistanceToCollision(Pos + FVector(0, 0, 60), Nr), V = float(C->GetVelocity().Size()) * .036f; if (!Model) { T = 0; return; }
		if (Ph == 0) { Drop(TEXT("慢速走查"), 1e6f); FTransform Tr; if (!C->Settle(S.P - FRotator(0, S.Yaw, 0).Vector() * 1200, S.Yaw, Tr) || !Stand(S, Pos)) { ++I; return; } C->ResetTo(Tr); At = Q[I]; From = -FRotator(0, S.Yaw, 0).Vector(); FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; G = GetWorld()->SpawnActor<ASAGhost>(Pos + FVector(0, 0, HalfH + 1), From.Rotation(), Sp); G->Dress(Model); Yaw = float(From.Rotation().Yaw); City->QuietP = Pos; City->QuietR = QuietCm; UE_LOG(LogTemp, Display, TEXT("SA_GHOST_S 身高 %.1f cm"), G->Mesh->Bounds.BoxExtent.Z * 2); Ph = 1; T = 0; return; }
		if (!G) { Ck(TEXT("慢速：她中途不见了"), false); FPlatformMisc::RequestExit(false); Ph = 9; return; } if (Ph == 9) return;
		if (Ph == 1) { if (T < 2) return; C->bParked = false; C->KeyThrottle = V < 12 ? .5f : 0; if (Aw >= 0) Lo = FMath::Min(Lo, Aw); if (Aw >= 0 && Aw < Rad + 6) { Vt = V; Ph = 2; T = 0; } else if (T > 25) { Ck(FString::Printf(TEXT("慢速：没碰到她，最近 %.0f cm"), Lo), false); Ph = 9; FPlatformMisc::RequestExit(false); } return; }
		if (Ph == 2) { C->KeyThrottle = .5f; if (T < 3) return; Ck(FString::Printf(TEXT("慢速顶住她 3 秒：碰到时 %.0f km/h，现在 %.0f km/h，血量 %.1f%%，她没被算成撞上 %d，离车身 %.0f cm"), Vt, V, C->Chassis->HpF() * 100, !G->bStruck, Aw), C->Chassis->HpF() > .999f && !G->bStruck && V < 3 && Aw < Rad + 15 && Aw > 5); C->KeyThrottle = 0; FTransform Tr; if (!C->Settle(P - C->GetActorForwardVector() * 500, C->GetActorRotation().Yaw, Tr)) { Ck(TEXT("慢速：车退不开"), false); Ph = 9; FPlatformMisc::RequestExit(false); return; } C->Chassis->Teleport(Tr); C->bParked = true; Ph = 3; T = 0; A0 = Pos; Lo = 1e9f; return; }
		Lo = FMath::Min(Lo, Aw); if (Ph == 3 && T > 26) { Tq = float(FVector::Dist2D(A0, Pos)); Ck(FString::Printf(TEXT("车停着，她自己走了 %.1f m，停在离车身 %.0f cm，最近 %.0f cm，血量 %.1f%%"), Tq / 100, Aw, Lo, C->Chassis->HpF() * 100), Tq > 200 && FMath::Abs(Aw - Gap) < 6 && Lo > Gap - 6 && C->Chassis->HpF() > .999f); Ph = 4; T = 0; } if (Ph == 3) return;
		// 别的车：先用一辆刚体车以 11 km/h 顶她，再把她放到真车流前面让它们撞
		static TWeakObjectPtr<ASATraffic> Npc; static int32 Try = 0, Got = 0, Bh = 0; static float Hb = 0; static bool bGo = false; static float Hx = 1e9f; static int32 Thru = 0; static bool Again = false; C->bParked = true; City->QuietR = 0; bMet = false; MinD = 1e9f; Gone = 0; auto End = [&] { UE_LOG(LogTemp, Display, TEXT("SA_GHOST_T 完成 失败 %d"), Bad); Ph = 9; FPlatformMisc::RequestExit(false); };
		if (Ph == 4)
		{
			if (!Npc.IsValid()) { FVector Y; if (!Stand(S, Y)) { Ck(TEXT("别的车：站不住"), false); End(); return; } Pos = Y; const FVector F = FRotator(0, S.Yaw, 0).Vector(); FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; Npc = GetWorld()->SpawnActor<ASATraffic>(ASATraffic::StaticClass(), FTransform(FVector(0, 0, -50000)), Sp); FHitResult Hf, Hb9; const FVector C9 = Pos + F * 900; GetWorld()->LineTraceSingleByChannel(Hf, C9 - F * 130 + FVector(0, 0, 250), C9 - F * 130 - FVector(0, 0, 250), ECC_Visibility); GetWorld()->LineTraceSingleByChannel(Hb9, C9 + F * 130 + FVector(0, 0, 250), C9 + F * 130 - FVector(0, 0, 250), ECC_Visibility); Npc->Wake(TEXT("santana"), nullptr, FTransform((Hf.ImpactPoint - Hb9.ImpactPoint).Rotation(), (Hf.ImpactPoint + Hb9.ImpactPoint) / 2 + FVector(0, 0, 3)), 300, {}, false); T = 0; } Npc->Follow(Pos - FRotator(0, S.Yaw, 0).Vector() * 3000, 300); FVector Q2; const float An = Npc->Chassis->GetDistanceToCollision(Pos + FVector(0, 0, 60), Q2); if (An >= 0) Hx = FMath::Min(Hx, An); static float Lg = 0; if ((Lg += Dt) > 1) { Lg = 0; UE_LOG(LogTemp, Display, TEXT("SA_GHOST_S 慢车离她 %.0f cm 车速 %.1f km/h 碰到 %d 高 %.0f"), An, Npc->Chassis->Sim.vx * 3.6, Npc->bHit, Npc->GetActorLocation().Z - Pos.Z); } if (T < 8) return; Ck(FString::Printf(TEXT("别的车慢速碰到她：碰到 %d，血量 %.1f%%，最近离车身 %.0f cm，算撞上 %d 次"), Npc->bHit, Npc->Chassis->HpF() * 100, Hx, G->NpcHits), Npc->bHit && Npc->Chassis->HpF() > .999f && G->NpcHits == 0 && Hx < Rad + 10); Npc->Destroy(); Ph = 5; T = 0; return;
		}
		if (Ph == 5)
		{
			if (bGo && Got >= 3) { TArray<FVector> Nn; City->NearCars(Pos, 60, Nn); if (Nn.Num()) ++Thru; if (T > 5) { bGo = false; T = 0; } if (G->NpcHits > Bh) Again = true; return; } if (bGo) { if (G->NpcHits > Bh) { ++Got; Hb = FMath::Max(Hb, FMath::Abs(G->NpcHp - .01f)); bGo = false; T = 0; } else if (T > 5) { bGo = false; T = 0; } return; } if (T < .5f) return;
			if (Try >= 20 || (Got >= 3 && G->Touch > 0)) { Ck(FString::Printf(TEXT("撞过之后没有杀伤力但还是刚体：又碰到她 %d 次，再次算撞上 %d，有车穿过去 %d 帧"), G->Touch, Again, Thru), G->Touch > 0 && !Again && !Thru && G->Body->GetCollisionEnabled() == ECollisionEnabled::QueryAndPhysics); Ck(FString::Printf(TEXT("真车流撞她：放了 %d 次，撞上 %d 次，每次血量都到 1%%（最大偏差 %.2f%%），玩家血量 %.1f%%"), Try, Got, Hb * 100, C->Chassis->HpF() * 100), Got >= 2 && Hb < .002f && C->Chassis->HpF() > .999f); End(); return; }
			TArray<TPair<FVector, FVector>> Nc; City->NearCars(P, 50000, Nc); Nc.RemoveAll([](const TPair<FVector, FVector>& Y) { return Y.Value.Size() < 800; }); if (!Nc.Num()) { if (T > 20) { Ck(TEXT("真车流撞她：附近没有够快的车"), false); End(); } return; }
			const auto& Y = Nc[(Try * 7) % Nc.Num()]; FHitResult Hg; const FVector Qg = Y.Key + Y.Value.GetSafeNormal2D() * 1400; ++Try; if (!GetWorld()->LineTraceSingleByChannel(Hg, Qg + FVector(0, 0, 200), Qg - FVector(0, 0, 300), ECC_Visibility)) return; Pos = Hg.ImpactPoint; G->SetActorLocation(Pos + FVector(0, 0, HalfH + 1)); G->bSpent = Got >= 3; G->Touch = 0; Bh = G->NpcHits; bGo = true; T = 0;
		}
		return;
	}
	if (Ph == 0)
	{
		// 从她那里反着走一段找起点：两个方向都试，取能顺着车道开回来的
		Drop(TEXT("换下一处"), 1e6f); C->KeyThrottle = C->KeySteer = C->KeyBrake = 0; const USAMap* M = GetWorld()->GetSubsystem<USAMap>(); const FSANet* N = M ? M->Net() : nullptr; bool bOk = false; int32 Nc = 0, Ns = 0;
		if (N) for (int32 J = 0; J < N->Num() && !bOk; ++J)
		{
			if (!(N->Fl[J] & 1)) continue; const double D = FVector::Dist(FVector(N->P[J]), S.P); if (D < 6000 || D > 46000) continue;  const FVector F(FVector2D(N->Dir(J)), 0); if (!Ahead(FVector(N->P[J]), F, 60000, W)) continue;
			for (const FStep& Y : W) if (Y.S > 28500 && Y.S < 45500 && FVector::Dist2D(Y.P, S.P) < S.W / 2 + 200 && FMath::Abs(Y.P.Z - S.P.Z) < 250) { FTransform Tr; ++Nc; if (C->Settle(FVector(N->P[J]), F.Rotation().Yaw, Tr) || (++Ns, false)) { C->Chassis->Repair(); C->Chassis->Heal(); C->ResetTo(Tr); bOk = true; } break; }
		}
		if (!bOk) { Ck(FString::Printf(TEXT("%s 点 %d 找不到开过来的路（起点候选 %d 停不稳 %d）"), *S.Road, Q[I], Nc, Ns), false); ++I; T = 0; return; } Ph = 1; T = 0; bSeen = bDark = bHit = false; Mc = Tk = 0; Hm = 100; Dl = 0; return;
	}
	if (Ph == 1) { C->Chassis->Heal(); if (T < (FApp::CanEverRender() ? 8 : 3)) return; Ph = 2; T = 0; const FVector F = C->GetActorForwardVector(); { TArray<FStep> W2; if (Ahead(P, F, 90000, W2)) W = W2; } if (W.Num() < 2) { Ck(S.Road + TEXT(" 起点被撞开，没有路线"), false); ++I; Ph = 0; T = 0; return; } C->Chassis->Teleport(C->GetActorTransform(), 1200); C->bParked = false; Pick(); At = Q[I]; if (!Stand(S, Pos)) { Ck(S.Road + TEXT(" 站不住"), false); ++I; Ph = 0; T = 0; return; } { const FStep* B = &W[0]; int32 Bj = 1; for (int32 J = 1; J < W.Num(); ++J) if (FVector::DistSquared(W[J].P, Pos) < FVector::DistSquared(B->P, Pos)) { B = &W[J]; Bj = J; } From = -(W[Bj].P - W[Bj - 1].P).GetSafeNormal2D(); } City->QuietP = Pos; City->QuietR = QuietCm; return; }
	// 驾驶：沿车道瞄前方，离她 30 m 内直接瞄她
	const float D = float(FVector::Dist2D(P, Pos)), V = float(C->GetVelocity().Size()); FVector Aim = W.Last().P; double Bd = 1e18; int32 B = 0; for (int32 J = 0; J < W.Num(); ++J) if (const double E = FVector::DistSquared(W[J].P, P); E < Bd) { Bd = E; B = J; } float Bend = 0; for (int32 J = B; J + 6 < W.Num() && W[J].S < W[B].S + 3500; ++J) Bend = FMath::Max(Bend, float(FMath::Acos(FMath::Clamp((W[J + 3].P - W[J].P).GetSafeNormal2D() | (W[J + 6].P - W[J + 3].P).GetSafeNormal2D(), -1., 1.))) / FMath::Max(W[J + 3].S - W[J].S, 1.f)); const bool bTight = Bend > 1 / 2500.f;   // 半径不到 25 m 的弯看得近一点，免得切弯
	for (int32 J = B; J < W.Num(); ++J) if (W[J].S > W[B].S + (bTight ? 450 : 900) + V * (bTight ? .4f : .6f)) { Aim = W[J].P; break; } if (D < 3000 && (!bHit || T < 3) && (D < 700 || ((Pos - P).GetSafeNormal2D() | C->GetActorForwardVector()) > .8f)) Aim = Pos;
	const FVector Lc = C->GetActorTransform().InverseTransformPosition(Aim); C->KeySteer = FMath::Clamp(float(FMath::Atan2(Lc.Y, Lc.X)) * 3.f, -1.f, 1.f); const float Vw = FMath::Min(1700.f, FMath::Sqrt(400.f / FMath::Max(Bend, 1e-5f)));   // 弯里按横向 0.4 g 减速
	 bool bCar = false; { TArray<TPair<FVector, FVector>> Nr; City->NearCars(P, 4500, Nr); for (const auto& Y : Nr) { const FVector A = C->GetActorTransform().InverseTransformPosition(Y.Key); bCar |= A.X > 0 && A.X < 900 + V * 1.2f && FMath::Abs(A.Y) < 230 && (Y.Value | C->GetActorForwardVector()) < V - 50; } }   // 前车慢就减速跟着
	C->KeyThrottle = (V < Vw && !bCar) || (bHit && T < 3) ? 1 : 0; C->KeyBrake = (bCar || V > Vw * 1.15f) && (C->GetVelocity() | C->GetActorForwardVector()) > 200;   // 快停住就松开，按着会变成倒车
	if (bHit && T < 3) C->KeyBrake = 0;
	static float LogT = 0; if ((LogT += Dt) > 5) { LogT = 0; UE_LOG(LogTemp, Display, TEXT("SA_GHOST_D %s 离她 %.0f m 车速 %.0f 前车 %d 路线 %d/%d 偏离 %.1f m 位 %s"), *S.Road, D / 100, V * .036f, bCar, B, W.Num(), FMath::Sqrt(Bd) / 100, *P.ToCompactString()); }
	// 依次核对：灯闪烁 → 看见她灯灭、车速不变 → 撞上灯变红、她定住 → 顶 3 秒穿不过去、不再掉血 → 放到她后面开走，300 m 内她一直在
	static int32 Fk = 0; static float Se = 0, Fa = 0, Gap0 = 0, Mh = 0; static bool bOver = false;
	if (G)
	{
		if (!bSeen) { bSeen = true; Dl = D; P0 = Pos; Mv = Mh = 0; bOff = bOver = false; Lf = Mb = Rl = Ol = Fk = 0; Stop = 1e9f; Vb = Se = Fa = 0; Gap0 = 1e9f; } Fa = D; Mv = FMath::Max(Mv, float(FVector::Dist2D(P0, Pos)));
		if (!G->bSeen && !G->bSpent) Fk = City->FlickN; else if (Se <= 0) Se = D; if (!G->bSpent) Ol = FMath::Max(Ol, City->OutLit); else if (bHit) Rl = FMath::Max(Rl, City->RedLit);
		if (!G->bLit) bDark |= G->K == 0; else if (!bHit) { if (!Lf) { Vb = V; Ml = Cars(Pos, ThinCm); } if (++Lf <= 30) Stop = FMath::Min(Stop, V); } if (!Lf) Mc = FMath::Max(Mc, Cars(Pos, ThinCm)); else Mb = FMath::Max(Mb, Cars(Pos, ThinCm));
		if (Tk == 0 && D < 11000 && !G->bSeen && City->bFlickOn && City->RedZ == 1) { Tk = 1; Shot(TEXT("0on")); } else if (Tk == 1 && !G->bSeen && City->RedZ < .1f) { Tk = 2; Shot(TEXT("0off")); } else if (Tk < 3 && G->bSeen && D < 4000 && City->RedZ == 0) { Tk = 3; Shot(TEXT("1dark")); } else if (Tk == 3 && G->K == 1 && D < 1500 && !bHit) { Tk = 4; Shot(TEXT("2lit")); }
		if (G->bStruck && !bHit) { bHit = true; T = 0; Vp = G->Before / .036f; Sl = G->Slide / .036f; V0 = G->After / .036f; Hm = C->Chassis->HpF() * 100; Hp = Pos; } if (bHit) { Mh = FMath::Max(Mh, float(FVector::Dist(Hp, Pos))); bOff |= !G->bLit && G->K == 0; if (Tk < 5 && T > 1) { Tk = 5; Shot(TEXT("3red")); } }
		if (bHit && !bOver) { FVector Nr; if (const float A = C->Chassis->GetDistanceToCollision(Pos + FVector(0, 0, 60), Nr); A >= 0) Gap0 = FMath::Min(Gap0, A); if (T >= 3) { int32 K = 0; for (int32 J = 0; J < W.Num(); ++J) if (FVector::DistSquared(W[J].P, Pos) < FVector::DistSquared(W[K].P, Pos)) K = J; for (int32 J = K; J + 1 < W.Num(); ++J) if (W[J].S > W[K].S + 1500) { FTransform Tr; if (C->Settle(W[J].P, float((W[J + 1].P - W[J].P).Rotation().Yaw), Tr)) { C->Chassis->Teleport(Tr); bOver = true; break; } } if (!bOver && T > 6) bOver = true; } }
	}
	const bool bEnd = bHit && bOver && bOff && B >= W.Num() - 3;   // 路开到头还没到 300 m：她按规则还在
	if ((!G && bSeen && At < 0) || T > 90 || bEnd) { Ck(FString::Printf(TEXT("%s 出现时距 %.0f m，看见前闪 %d 次，看见时距 %.0f m，熄灭的路灯最多 %d；显形时车速 %.0f km/h，之后最低 %.0f；撞前 %.0f 撞后 %.0f km/h（其中斜擦滑走 %.0f），血量 %.1f%%，最后 %.1f%%；变红的路灯最多 %d，撞后她挪了 %.0f cm，顶 3 秒离车身最近 %.0f cm；消失时玩家离她 %.0f m（%s）；撞前她挪了 %.1f m，100 m 内的车：显形前最多 %d、显形时 %d、之后最多 %d，歌 %d"), *S.Road, Dl / 100, Fk, Se / 100, Ol, Vb * .036f, Stop * .036f, Vp * .036f, V0 * .036f, Sl * .036f, Hm, C->Chassis->HpF() * 100, Rl, Mh, Gap0, Fa / 100, G ? TEXT("路到头，她还在") : TEXT("已消失"), Mv / 100, Mc, Ml, Mb, Tune != nullptr), Fk > 0 && Se > NearCm && Ol > 0 && Rl > 0 && Vb > 300 && Stop > Vb * .8f && Dl >= FarMin && bDark && bHit && V0 < FMath::Sqrt(Sl * Sl + FMath::Square(Vp * .11f)) + 30 && FMath::IsNearlyEqual(Hm, 1.f, .05f) && Mh < 1 && Gap0 > 10 && Ml <= ThinN + 1 && Mv > 100 && bOff && (G ? bEnd : Fa >= LeaveCm - 500)); ++I; Ph = 0; T = 0; }
	else if (!G && !bSeen && At < 0) { UE_LOG(LogTemp, Display, TEXT("SA_GHOST_T 略过 %s 周围车多，按设计不出现"), *S.Road); ++I; Ph = 0; T = 0; }
}
