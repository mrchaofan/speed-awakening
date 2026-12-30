#include "SACar.h"
#include "SAGhost.h"
#include "HAL/FileManager.h"
#include "Misc/PackageName.h"
#include "SAGarage.h"
#include "SAStream.h"
#include "InputCoreTypes.h"
#include "Misc/Parse.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Components/PointLightComponent.h"
#include "Camera/CameraComponent.h"
#include "SACity.h"
#include "SAProps.h"
#include "SASettings.h"
#include "SASpots.h"
#include "EngineUtils.h"
#include "Engine/World.h"
#include "Engine/OverlapResult.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "InputActionValue.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "Misc/CommandLine.h"
#include "Components/SpotLightComponent.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#include "Async/Async.h"

#if !UE_BUILD_SHIPPING
/** 量延迟（只在 -SALag 时）：从读按键到这一帧显卡画完的毫秒数，不含显示器刷新等待。-SALag=AB 时每 3 秒轮换画面排队方式，同一段路上对照，每段前 0.6 秒不计 */
static void LagProbe()
{
	static const bool b = FCString::Stristr(FCommandLine::Get(), TEXT("-SALag")) != nullptr, bAB = FCString::Stristr(FCommandLine::Get(), TEXT("-SALag=AB")) != nullptr; if (!b) return;
	static TArray<float> A[3], Ft[3]; static FCriticalSection Lk; static double T0 = FPlatformTime::Seconds(), Lp = 0, Pt = 0; static int32 Sg = -1; static double RtS = 0; static int32 RtM = -1; const double T = FPlatformTime::Seconds(); if (T - T0 < 20) { Lp = Pt = T; return; }
	const double E = T - T0 - 20; const int32 S = int32(E / 3), M = bAB ? S % 3 : 0; const bool bUse = E - S * 3 > .6; if (bAB && S != Sg) { Sg = S; IConsoleManager::Get().FindConsoleVariable(TEXT("r.OneFrameThreadLag"))->Set(M == 1 ? 0 : 1); IConsoleManager::Get().FindConsoleVariable(TEXT("r.GTSyncType"))->Set(M == 2 ? 1 : 0); }
	if (bUse) { FScopeLock L(&Lk); Ft[M].Add(float(T - Pt) * 1000); } Pt = T; ENQUEUE_RENDER_COMMAND(SALagMark)([T, K = bUse ? M : -1](FRHICommandListImmediate&) { RtS = T; RtM = K; });
	if (T - Lp > 9) { Lp = T; static const TCHAR* Nm[] = { TEXT("默认"), TEXT("完全同步"), TEXT("与RHI同步") }; FScopeLock L(&Lk); for (int32 K = 0; K < 3; ++K) if (A[K].Num() > 20 && Ft[K].Num() > 20) { TArray<float> X = A[K], Y = Ft[K]; X.Sort(); Y.Sort(); double Sm = 0; for (float Q : Y) Sm += Q; UE_LOG(LogTemp, Display, TEXT("SA_LAG %s 按键到显卡画完 中位 %.1f ms p90 %.1f ms 帧时间 平均 %.1f p95 %.1f ms（%d 帧）"), Nm[K], X[X.Num() / 2], X[X.Num() * 9 / 10], Sm / Y.Num(), Y[Y.Num() * 95 / 100], X.Num()); } }
	static bool bOn = false; if (bOn) return; bOn = true; FCoreDelegates::OnEndFrameRT.AddLambda([] { const double S0 = RtS; const int32 K = RtM; RtS = 0; if (S0 <= 0 || K < 0) return; FGPUFenceRHIRef F = RHICreateGPUFence(TEXT("SALag")); FRHICommandListExecutor::GetImmediateCommandList().WriteGPUFence(F); Async(EAsyncExecution::ThreadPool, [F, S0, K] { while (!F->Poll() && FPlatformTime::Seconds() - S0 < 1) FPlatformProcess::Sleep(.0005f); FScopeLock L(&Lk); A[K].Add(float((FPlatformTime::Seconds() - S0) * 1000)); }); });
}
#endif

ASACar::ASACar()
{
	PrimaryActorTick.bCanEverTick = PrimaryActorTick.bTickEvenWhenPaused = true; bAsyncPhysicsTickEnabled = true; Chassis = CreateDefaultSubobject<USAChassis>(TEXT("Chassis")); RootComponent = Chassis; Vis = CreateDefaultSubobject<USACarBody>(TEXT("Vis")); Vis->SetupAttachment(Chassis);
	for (int32 I = 0; I < 2; ++I)
	{
		USpotLightComponent* L = CreateDefaultSubobject<USpotLightComponent>(*FString::Printf(TEXT("Lamp%d"), I)); L->SetupAttachment(Vis); L->SetRelativeLocationAndRotation(FVector(235, I ? 75 : -75, 65), FRotator(-1.5f, I ? 2 : -2, 0));
		L->bUseInverseSquaredFalloff = false; L->LightFalloffExponent = 3.f; L->SetIntensity(2.6f); L->SetAttenuationRadius(14000.f); L->SetOuterConeAngle(34.f); L->SetInnerConeAngle(12.f); L->SetCastShadows(false); L->SetVisibility(false); Lamps.Add(L);
		UPointLightComponent* T = CreateDefaultSubobject<UPointLightComponent>(*FString::Printf(TEXT("Tail%d"), I)); T->SetupAttachment(Vis); T->bUseInverseSquaredFalloff = false; T->LightFalloffExponent = 3.f; T->SetLightColor(FLinearColor(1, .03f, .015f)); T->SetAttenuationRadius(420.f); T->SetCastShadows(false); T->SetVisibility(false); Tails.Add(T);
		USpotLightComponent* Q = CreateDefaultSubobject<USpotLightComponent>(*FString::Printf(TEXT("Studio%d"), I)); Q->SetupAttachment(Vis); Q->SetRelativeLocationAndRotation(FVector(I ? 330 : -330, I ? 380 : -380, 420), FRotator(-42, I ? 229 : 49, 0)); Q->bUseInverseSquaredFalloff = false; Q->LightFalloffExponent = 2.f; Q->SetIntensity(1.4f); Q->SetAttenuationRadius(1300.f); Q->SetOuterConeAngle(48.f); Q->SetInnerConeAngle(15.f); Q->SetSourceRadius(60.f); Q->SetSpecularScale(.02f); Q->SetVisibility(false); Studio.Add(Q);
	}

	Cam = CreateDefaultSubobject<UCameraComponent>(TEXT("Cam")); Cam->SetupAttachment(Chassis); Cam->SetUsingAbsoluteLocation(true); Cam->SetUsingAbsoluteRotation(true);
	AutoPossessPlayer = EAutoReceiveInput::Disabled;
}

void ASACar::EndPlay(const EEndPlayReason::Type Why) { if (!bNpc) SALookIn::Unhook(); Super::EndPlay(Why); }
void ASACar::BeginPlay()
{
	Super::BeginPlay(); if (!bNpc) SALookIn::Hook(); Chassis->OnComponentHit.AddDynamic(this, &ASACar::OnHit); Chassis->OnPart = [this](const FString& P, float E, const FVector& X, const FVector& N) { PartHurt(P, E, X, N); }; CamRot = CamBase = GetActorRotation();
	Chassis->HpScale = bNpc ? 1 : USAChassis::PlayerHp; Chassis->Heal();
	if (bNpc) { Warm = -1; bAutoKeys = true; auto& M = Sim(); M.tcs = M.abs = true; M.grip = 1.12; M.mode = sa::Mode::Sport; Kits.Add(NpcId, NpcKit); SetModel(FMath::Max(FSACarSpec::Find(NpcId), 0), false); return; }   // 与玩家默认配置相同：性能街胎，牵引力控制与防抱死开
	const bool bAuto = FSASettings::Auto(); Apply();
	FString Dm; if (FParse::Value(FCommandLine::Get(), TEXT("SADrive="), Dm)) bCmdMode = true, Sim().mode = Dm == TEXT("stable") ? sa::Mode::Stable : Dm == TEXT("off") ? sa::Mode::Off : sa::Mode::Sport;
	FString Id = TEXT("e46gtr"), Kit; const bool bCmd = FParse::Value(FCommandLine::Get(), TEXT("SACar="), Id); if (!bCmd && !bAuto && !FCString::Strstr(FCommandLine::Get(), TEXT("SAAuto="))) USACarBody::Load(Id, Kits);
	if (FParse::Value(FCommandLine::Get(), TEXT("SAKit="), Kit, false)) { TArray<FString> W; Kit.ParseIntoArray(W, TEXT(",")); TArray<int32>& V = Kits.FindOrAdd(Id); V.Reset(); for (const FString& X : W) V.Add(FCString::Atoi(*X)); }
	SetModel(FMath::Max(FSACarSpec::Find(Id), 0));
}

int32 ASACar::GetModel() const { return Vis->Car; }
void ASACar::SetModel(int32 I, bool bSettle)
{
	const auto& A = FSACarSpec::All(); if (!A.Num()) return; if (Vis->Kit.Num()) Kits.FindOrAdd(Vis->Spec().Id) = Vis->Kit; I = (I % A.Num() + A.Num()) % A.Num(); const FSACarSpec& S = A[I]; const TArray<int32>* K = Kits.Find(S.Id); Vis->SetCar(I, K ? *K : TArray<int32>()); if (bGarage) FSAStream::Get().Garage(I);
	for (int32 J = 0; J < 2; ++J) { const float Sd = J ? 1.f : -1.f; Lamps[J]->SetRelativeLocation(FVector(S.Head.X * 100 + 12, Sd * S.Head.Y * 100, S.Head.Z * 100)); Tails[J]->SetRelativeLocation(FVector(S.Tail.X * 100 - 22, Sd * S.Tail.Y * 100, S.Tail.Z * 100)); }
	const sa::Mode Md = Chassis->Sim.mode; const bool bA = Chassis->Sim.abs, bT = Chassis->Sim.tcs, bG = Chassis->Sim.autoGear; Wear = Vis->Worn(); Chassis->Setup(S.Id, Wear); Chassis->Sim.mode = Md; Chassis->Sim.abs = bA; Chassis->Sim.tcs = bT; Chassis->Sim.autoGear = bG; DentSig = 0;
	if (FTransform T; bSettle && !bFrozen && HasActorBegunPlay() && Settle(GetActorLocation(), GetActorRotation().Yaw, T)) { Chassis->Teleport(T); bParked = true; bAutoHold = false; }   // 轮径、轴距变了，重新贴地
}
FSACarState ASACar::State() const
{
	FSACarState S; S.Id = Vis->Spec().Id; S.Kit = Vis->Kit; S.Dents = Chassis->Dents; S.Energy = Chassis->Energy; S.Lost = Chassis->Gone(); S.Loose = Vis->LooseParts(); S.Absorbed = Chassis->Absorbed; S.Hp = Chassis->HpF(); S.Steer = Chassis->Drv.steer; for (int32 I = 0; I < 4; ++I) { S.Comp[I] = Sim().w[I].comp; S.Spin[I] = Sim().w[I].angle; } return S;
}
void ASACar::Adopt(const FSACarState& S, const FTransform& T)
{
	Freeze(false); Kits.FindOrAdd(Vis->Spec().Id) = Vis->Kit; Vis->Kit.Reset(); Kits.FindOrAdd(S.Id) = S.Kit; SetModel(FMath::Max(FSACarSpec::Find(S.Id), 0), false); Vis->Wound(S.Lost, S.Loose); Chassis->Damage(S.Dents, S.Energy, S.Lost, S.Absorbed, FMath::Max(S.Hp, .2f)); bWreck = false; for (const FString& P : S.Lost) Wear.Remove(P);
	Chassis->Cmd = USAChassis::FCmd(); Chassis->Cmd.bHand = true; Chassis->Teleport(T); Chassis->Drv.steer = S.Steer; DentSig = -1; KeySteer = KeyThrottle = KeyBrake = 0; bKeyHand = false; bParked = bHold = true; bAutoHold = false; CamRot = T.Rotator(); bCamCut = true; if (!FSASettings::Auto()) USACarBody::Save(S.Id, Kits);
}
/** 换件后按新零件重建碰撞 */
void ASACar::Refit() { const TSet<FString> W = Vis->Worn(); if (W.Num() == Wear.Num() && W.Includes(Wear)) return; const auto Md = Chassis->Sim.mode; Wear = W; Chassis->Setup(Vis->Spec().Id, Wear); Chassis->Sim.mode = Md; }
void ASACar::SaveKit() { Kits.FindOrAdd(Vis->Spec().Id) = Vis->Kit; USACarBody::Save(Vis->Spec().Id, Kits); }
void ASACar::SetGarage(bool bOn)
{
	bGarage = bOn; FSAStream::Get().Garage(bOn ? Vis->Car : -1); Vis->bExplode = Vis->bOpen = false; if (!bOn) { SaveKit(); Refit(); }  bCamCut = true;
	for (USpotLightComponent* L : Studio) { L->SetVisibility(bOn); L->SetIntensity(bLampOn ? 1.1f : 3.f); }
}

void ASACar::CycleMode() { Sim().mode = sa::Mode((int32(Sim().mode) + 1) % 3); }
FString ASACar::ModeName() const { return Sim().mode == sa::Mode::Stable ? TEXT("稳定") : Sim().mode == sa::Mode::Sport ? TEXT("运动") : TEXT("关闭"); }

/** 车身视觉：悬挂压缩、转角、轮速直接来自动力学模型。 */
void ASACar::PoseBody(float Dt)
{
	if (!Vis->Kit.Num()) return; float Su[4] = {}, St[4] = {}, Sp[4] = {}, Rise = 0; const auto& W = Sim().w;
	for (int32 I = 0; I < 4; ++I) { Su[I] = FMath::Clamp(float(W[I].comp * 100), -11.f, 14.f); St[I] = FMath::RadiansToDegrees(W[I].steer); Sp[I] = -FMath::RadiansToDegrees(W[I].angle); Rise = FMath::Max(Rise, Su[I] + Vis->Drop() - Vis->Spec().BumpM[I / 2] * 100.f); }   // 仅对可见车身做缓冲限位，等量反向补偿轮心
	for (float& X : Su) X -= Rise; const bool bBk = Chassis->Drv.brake > .08 || (bGarage && bLampOn);
	Vis->SetRelativeLocation(FVector(0, 0, Rise - Vis->Drop())); Vis->SetLights(bLampOn, bBk); Vis->SpeedCm = GetVelocity().Size(); Vis->Pose(Dt, Su, St, Sp); for (UPointLightComponent* L : Tails) { L->SetVisibility(bLampOn); L->SetIntensity(bBk ? 1.5f : .35f); }
	if (Warm >= 0 && FApp::CanEverRender())   // 开场 2.5 秒用几乎为零的凹陷跑一遍受损材质，避免第一次碰撞时现编译管线而卡顿
	{
		if (Warm == 0) { FSADent D; D.P = FVector(200, 0, 50); D.D = FVector(-.01f, 0, 0); D.R = 30; Vis->SetDents({ D }); int32 K = 0; for (const FSACarSpec& X : FSACarSpec::All()) for (const TCHAR* Sfx : { TEXT(""), TEXT("_up") }) if (FPackageName::DoesPackageExist(FString::Printf(TEXT("/Game/Cars/Meshes/T_car_%s%s"), *X.Id, Sfx))) if (UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("/Game/Cars/Meshes/T_car_%s%s.T_car_%s%s"), *X.Id, Sfx, *X.Id, Sfx), nullptr, LOAD_NoWarn | LOAD_Quiet)) { auto* C = NewObject<UInstancedStaticMeshComponent>(this); C->SetMobility(EComponentMobility::Movable); C->SetupAttachment(Cam); C->SetStaticMesh(M); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetCastShadow(false); C->NumCustomDataFloats = 4; C->RegisterComponent(); C->SetRelativeLocation(FVector(120, (K % 12 - 6) * 7, -48 + K / 12 * 3)); C->AddInstance(FTransform(FQuat::Identity, FVector::ZeroVector, FVector(.0004))); C->SetCustomData(0, { 1.f, 1.f, 1.f, 0.f }, true); for (int32 I = 0; I < C->GetNumMaterials(); ++I) if (UMaterialInterface* Mt = C->GetMaterial(I)) { auto* D2 = UMaterialInstanceDynamic::Create(Mt, this); USAChassis::PushDents(D2, { D }); C->SetMaterial(I, D2); } WarmC.Add(C); ++K; } }
		Warm += Dt + 1e-4f; if (Warm > 2.5f || Chassis->Dents.Num()) { Warm = -1; for (auto& C : WarmC) if (C) C->DestroyComponent(); WarmC.Reset(); if (!Chassis->Dents.Num()) Vis->SetDents({}); DentSig = 0; }
	}
	int32 H = Chassis->Dents.Num() * 1000; for (const FSADent& D : Chassis->Dents) H += FMath::RoundToInt(D.D.Size() * 10 + D.R); if (Warm < 0 && H != DentSig) { DentSig = H; Vis->SetDents(Chassis->Dents); }
}

void ASACar::OnHit(UPrimitiveComponent*, AActor*, UPrimitiveComponent* C, FVector N, const FHitResult& H)
{
	const double T = GetWorld()->GetTimeSeconds(); const USAChassis* Q = Cast<USAChassis>(C); if (Q || FMath::Abs(H.ImpactNormal.Z) < .5f) { if (T - LastHit > .5) { ++(Q ? CarHits : WallHits); const UStaticMeshComponent* HS = Cast<UStaticMeshComponent>(H.GetComponent()); UE_LOG(LogTemp, Display, TEXT("SA_HIT %s/%s/%s 点 %s 法线 %s 冲量 %.0f"), *GetNameSafe(H.GetActor()), *GetNameSafe(H.GetComponent()), HS ? *GetNameSafe(HS->GetStaticMesh()) : TEXT("-"), *H.ImpactPoint.ToCompactString(), *H.ImpactNormal.ToCompactString(), N.Size()); } LastHit = T; } if (bGarage) return;
	ASAGhost* Gh = Cast<ASAGhost>(H.GetActor()); if (Gh && (Gh->bSpent || ASAGhost::Slow(Chassis->PreV))) { Gh->Touch += Gh->bSpent; return; } const FVector V0 = Chassis->PreV;
	Chassis->Hit(N, H, Q ? Q->PreV : FVector::ZeroVector, !Q, Q ? Q->Sim.s.mass : 1e9f); if (Gh) Gh->Struck(*Chassis, !bNpc, V0, N, H);
}

/** 零件受损：先松动再脱落。阈值为连接件在碰撞中能吸收的能量（焦耳，估算）。 */
void ASACar::PartHurt(const FString& Part, float E, const FVector& P, const FVector& N)
{ FSASlow Sl(TEXT("车受损"));
	struct FTol { const TCHAR* K; float Loose, Off; }; static const FTol Tol[] = { { TEXT("Mirror"), 250, 900 }, { TEXT("Lip"), 600, 1800 }, { TEXT("Spoiler"), 6000, 14000 }, { TEXT("Bumper"), 9000, 42000 }, { TEXT("Hood"), 22000, 95000 }, { TEXT("Trunk"), 22000, 90000 }, { TEXT("Door"), 26000, 110000 }, { TEXT("Fender"), 30000, 120000 }, { TEXT("Skirt"), 5000, 16000 } };
	for (const FTol& X : Tol) if (Part.StartsWith(X.K))
	{
		if (E > X.Loose) Vis->Loosen(Part); if (E < X.Off) return; TArray<UStaticMeshComponent*> M; if (!Vis->Detach(Part, M)) return; Chassis->DropPart(Part); Wear.Remove(Part);
		TArray<UStaticMeshComponent*> K; if (Part.StartsWith(TEXT("Door"))) { const FString Mr = TEXT("Mirror") + Part.Right(1); if (Vis->Detach(Mr, K)) { Chassis->DropPart(Mr); M.Append(K); } }
		FActorSpawnParameters Sp; Sp.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; if (auto* D = GetWorld()->SpawnActor<ASADebris>(ASADebris::StaticClass(), FTransform::Identity, Sp)) D->Launch(Vis->Spec().Id, Part, M, Chassis->GetComponentTransform(), GetVelocity() * .8f + GetActorRightVector() * (Part.EndsWith(TEXT("L")) ? -260.f : 260.f) + FVector(0, 0, 210), FVector(FMath::FRandRange(-4.f, 4.f), FMath::FRandRange(-4.f, 4.f), FMath::FRandRange(-3.f, 3.f)));
		UE_LOG(LogTemp, Display, TEXT("SA_PART %s 脱落，累计吸能 %.1f kJ"), *Part, E / 1000); return;
	}
}

void ASACar::ResetTo(const FTransform& T)
{
	Freeze(false); bWreck = false; Vis->Restore(); Chassis->Repair(); DentSig = 0; Wear = Vis->Worn(); Chassis->Cmd = USAChassis::FCmd(); Chassis->Cmd.bHand = true; Chassis->Teleport(T); KeySteer = KeyThrottle = KeyBrake = 0; bKeyHand = false; bParked = true; bAutoHold = false; CamRot = CamBase = T.Rotator(); Look.Reset(); bCamCut = true;
}
void ASACar::Freeze(bool b)
{
	if (b == bFrozen) return; bFrozen = b; Chassis->BodyInstance.bSimulatePhysics = !b; Chassis->RecreatePhysicsState(); SetActorHiddenInGame(b);   // 重建刚体以重新写入质量与惯量
}

/** 静载时车型的悬挂压缩量按定义为 0（见 Vehicle::init 的 Fs），坡上再加重力分量造成的前后、左右转移。
 *  对四轮用与 Vehicle::step 相同的五条射线取接地高度，解出高度、俯仰、侧倾，使前后轴平均压缩与侧倾力矩都等于静态值。 */
bool ASACar::SettleOf(const UWorld* W, const sa::Vehicle& M, const FVector& P, float Yaw, FTransform& Out, const AActor* Skip)
{
	const sa::Spec& S = M.s; if (S.gears.empty()) return false; const float Wb = S.wb() * 100; FCollisionQueryParams Pm(NAME_None, false, Skip); FHitResult H;
	const FRotator Y(0, Yaw, 0); float Z[4]; for (int32 I = 0; I < 4; ++I)
	{
		const FVector Q = P + Y.RotateVector(FVector(I < 2 ? Wb / 2 : -Wb / 2, (I % 2 ? 1 : -1) * S.ax[I / 2].y * 100, 0)); if (!W->LineTraceSingleByChannel(H, Q + FVector(0, 0, 150), Q - FVector(0, 0, 400), ECC_Visibility, Pm) || H.bStartPenetrating || H.ImpactNormal.Z < .6f) return false; Z[I] = H.ImpactPoint.Z;
	}
	const float Zf = (Z[0] + Z[1]) / 2, Zr = (Z[2] + Z[3]) / 2; FRotator R(FMath::RadiansToDegrees(FMath::Atan((Zf - Zr) / Wb)), Yaw, FMath::RadiansToDegrees(FMath::Atan(((Z[0] - Z[1]) / S.ax[0].y + (Z[2] - Z[3]) / S.ax[1].y) / 400.f))); FVector O(P.X, P.Y, (Zf + Zr) / 2); double C[4] = {};
	for (int32 N = 0; N < 9; ++N)
	{
		const FQuat Q = R.Quaternion(); const FVector F = Q.GetAxisX(), Rt = Q.GetAxisY(), U = Q.GetAxisZ();
		for (int32 I = 0; I < 4; ++I)
		{
			const auto& A = S.ax[I / 2]; const FVector Hub = O + F * (I < 2 ? Wb / 2 : -Wb / 2) + Rt * ((I % 2 ? 1 : -1) * A.y * 100) + U * (A.r * 100); C[I] = -1e3;
			for (double K : { 0., .42, -.42, .80, -.80 }) { const double Rr = A.r * FMath::Sqrt(1 - K * K) * 100, Up = A.r * 55; const FVector From = Hub + F * (K * A.r * 100) + U * Up; if (W->LineTraceSingleByChannel(H, From, From - U * (Up + Rr + 60), ECC_Visibility, Pm) && !H.bStartPenetrating) C[I] = FMath::Max(C[I], Rr - (H.Distance - Up)); }
			if (C[I] < -100) return false;
		}
		if (N == 8) break; const double Mg = S.mass * sa::G, Sl = F.Z * Mg * S.h / S.wb() / 2, Cv = 1 - U.Z; auto T = [&](int32 A) { return ((A ? Sl : -Sl) - Cv * M.Fs[A]) / M.kSpring[A] * 100; };
		const double Ef = (C[0] + C[1]) / 2 - T(0), Er = (C[2] + C[3]) / 2 - T(1); double Mr = 0, Kr = 0; for (int32 A = 0; A < 2; ++A) { const double Y1 = S.ax[A].y * 100, Kw = Y1 * (M.kSpring[A] + M.arb[A]) / 100; Mr += Kw * (C[A * 2 + 1] - C[A * 2]); Kr += Kw * 2 * Y1; } Mr += Mg * Rt.Z * S.h * 100;   // 右侧更高时重心力矩压向左侧
		O.Z += (Ef + Er) / 2; R.Pitch += FMath::RadiansToDegrees((Ef - Er) / Wb); R.Roll -= FMath::RadiansToDegrees(Mr / Kr);
	}
	Out = FTransform(R, O); for (double X : C) if (FMath::Abs(X) > 9) return false; return FMath::Abs(R.Pitch) < 25 && FMath::Abs(R.Roll) < 20;
}
void ASACar::SetLamps(bool bOn, float K) { bLampOn = bOn; for (USpotLightComponent* L : Lamps) { L->SetVisibility(bOn); L->SetIntensity(2.6f * K); } }
void ASACar::NextCamera() { CamMode = (CamMode + 1) % (EyeOf(Chassis->CarId) ? 4 : 3); }
void ASACar::AsyncPhysicsTickActor(float Dt, float T) { Super::AsyncPhysicsTickActor(Dt, T); Chassis->Step(Dt); }

ASACar* ASACar::SpawnNpc(UWorld* W, const FString& Id, const TArray<int32>& Kit, const FTransform& T)
{
	ASACar* C = W->SpawnActorDeferred<ASACar>(ASACar::StaticClass(), T, nullptr, nullptr, ESpawnActorCollisionHandlingMethod::AlwaysSpawn); if (!C) return nullptr; C->bNpc = true; C->NpcId = Id; C->NpcKit = Kit; C->FinishSpawning(T); C->ResetTo(T); return C;
}
/** 驾驶舱眼点（cockpit.txt，由 stage3/scripts/cockpit.py 从内饰模型量出） */
const FVector* ASACar::EyeOf(const FString& Id)
{
	static TMap<FString, FVector> M; static bool b = false; if (!b) { b = true; TArray<FString> L, W; FFileHelper::LoadFileToStringArray(L, *(FPaths::ProjectContentDir() / TEXT("Data/cockpit.txt"))); for (const FString& X : L) { W.Reset(); X.ParseIntoArrayWS(W); if (W.Num() == 4 && !W[0].StartsWith(TEXT("#"))) M.Add(W[0], FVector(FCString::Atof(*W[1]), FCString::Atof(*W[2]), FCString::Atof(*W[3]))); } } return M.Find(Id);
}

/** 设置变化时应用 */
void ASACar::Apply()
{
	static const sa::DriverInput D0; const FSASettings& S = FSASettings::Get(); SeenRev = FSASettings::Get().Rev; auto& D = Chassis->Drv; auto& M = Sim();
	D.speedScale = D0.speedScale * S.SteerSpeed; D.padDead = S.PadDead; D.padCurve = S.PadCurve; M.tcs = S.bTcs; M.abs = S.bAbs; M.grip = S.bTyre ? 1.12 : 1; M.autoGear = S.bAuto; if (!bCmdMode) M.mode = sa::Mode(FMath::Clamp(S.Assist, 0, 2)); Remap();
}
bool ASACar::Dn(ESAKey K, const FKey& Alt) const { const APlayerController* PC = Cast<APlayerController>(GetController()); return PC && (PC->IsInputKeyDown(FSASettings::Get().K(K)) || PC->IsInputKeyDown(Alt)); }

void ASACar::Tick(float Dt)
{ FSASlow Sl(TEXT("车每帧"));
#if !UE_BUILD_SHIPPING
	if (!bNpc) LagProbe();
#endif
	Super::Tick(Dt); const FSASettings& S = FSASettings::Get(); if (S.Rev != SeenRev && !bNpc) Apply(); auto& C = Chassis->Cmd; C.KeySteer = C.KeyThrottle = C.KeyBrake = C.PadSteer = C.PadThrottle = C.PadBrake = 0; C.bHand = false;
	if (bGarage) C.bHand = true;
	else if (bAutoKeys && !bViewLock) { C.KeySteer = KeySteer; C.KeyThrottle = KeyThrottle; C.KeyBrake = KeyBrake; C.bHand = bKeyHand; }
	else if (S.bMenuOpen || bViewLock) { auto& D = Chassis->Drv; C.Shift = 0; D.throttle = D.brake = D.throttleK = D.brakeK = 0; bLookBack = false; }   // 菜单打开：驾驶输入全部无效，踏板量立即归零；方向按松手处理
	else
	{
		C.KeySteer = float(Dn(ESAKey::Right)) - float(Dn(ESAKey::Left)); C.KeyThrottle = Dn(ESAKey::Throttle); C.KeyBrake = Dn(ESAKey::Brake); C.bHand = Dn(ESAKey::Hand, EKeys::Gamepad_FaceButton_Bottom); C.PadSteer = PadSteer; C.PadThrottle = PadThrottle; C.PadBrake = PadBrake;
	}
	if (bWreck) { C.KeySteer = C.KeyThrottle = C.KeyBrake = C.PadSteer = C.PadThrottle = C.PadBrake = 0; C.bHand = false; C.Shift = 0; }
	if (bSwapping || (bHold && (bHold = C.KeySteer != 0 || C.KeyThrottle > 0 || C.KeyBrake > 0 || FMath::Abs(C.PadSteer) > .15f || C.PadThrottle > .05f || C.PadBrake > .05f))) { C.KeySteer = C.KeyThrottle = C.KeyBrake = C.PadSteer = C.PadThrottle = C.PadBrake = 0; C.Shift = 0; bParked = true; }   // 换乘前后按着的键不带进新车
	// 刚放下的车拉着手刹，玩家第一次踩油门或刹车时松开；不替玩家踩任何踏板
	if (bParked && (C.KeyThrottle > 0 || C.KeyBrake > 0 || C.PadThrottle > .05f || C.PadBrake > .05f || GetVelocity().SizeSquared() > 150 * 150)) bParked = false; C.bHand |= bParked;
	// 自动驻车：松着油门和刹车停稳后自动拉住手刹，斜坡上不溜车；踩油门或再踩刹车松开（不替玩家踩踏板，只在玩家自己的输入通道生效）
	{
		const bool bGas = C.KeyThrottle > 0 || C.PadThrottle > .05f, bBrk = C.KeyBrake > 0 || C.PadBrake > .05f;
		const bool bManual = !bNpc && !bGarage && !bAutoKeys && !bSwapping && !bHold && !bFrozen;
		if (!bManual || bParked) bAutoHold = false;
		else if (bAutoHold) { if (bGas || bBrk) bAutoHold = false; }   // 菜单、视角锁期间输入为零，不会误松
		else if (!S.bMenuOpen && !bViewLock && !bGas && !bBrk && WheelsOnGround() >= 2 && GetVelocity().SizeSquared() < 30 * 30) bAutoHold = true;
		C.bHand |= bAutoHold;
	}
	if (GetWorld()->IsPaused()) return;
	PoseBody(Dt);
}

// ---------------------------------------------------------------- 相机

/** 视角输入 → Look。每帧定位相机前调用一次，只读按键与移动量，不碰底盘与踏板。
 *  回看键优先：按下即清掉偏移、看正后方，按住期间忽略视角输入，松开回到正前方。车库里相机归车库管。 */
void ASACar::UpdateLook(float Dt)
{
	const FSASettings& S = FSASettings::Get(); const bool bOn = !S.bMenuOpen && !bGarage && !bViewLock && !bLookBack && !GetWorld()->IsPaused(); const FVector2f Sc = SALookIn::Take(bOn && S.bMouseView);
	if (S.bMenuOpen || GetWorld()->IsPaused()) { LookSkip = 3; return; } if (!bOn) { Look.Reset(); return; }
	FVector2f H = FVector2f::ZeroVector, PadLook = H, Mv = H; if (const APlayerController* PC = Cast<APlayerController>(GetController())) { auto K = [PC](const FKey& X) { return float(PC->IsInputKeyDown(X)); }; H = FVector2f(K(EKeys::Right) - K(EKeys::Left), K(EKeys::Up) - K(EKeys::Down)); if (const UPlayerInput* In = PC->PlayerInput) { PadLook = FVector2f(In->GetRawKeyValue(EKeys::Gamepad_RightX), In->GetRawKeyValue(EKeys::Gamepad_RightY)); Mv = FVector2f(In->GetRawKeyValue(EKeys::MouseX), In->GetRawKeyValue(EKeys::MouseY)); } }   // 读原始值：动作通道会乘引擎自带的鼠标灵敏度 0.07 和摇杆死区
	if (const float Q = PadLook.Size(); Q > .18f) H += PadLook / Q * FMath::Pow(FMath::Min((Q - .18f) / .78f, 1.f), 1.5f); H = FVector2f(FMath::Clamp(H.X, -1.f, 1.f), FMath::Clamp(H.Y, -1.f, 1.f));
	FVector2f M = S.bMouseView ? Mv * FSALook::MouseDeg + Sc * FSALook::ScrollDeg : FVector2f::ZeroVector; if (S.bViewInvY) { H.Y = -H.Y; M.Y = -M.Y; }
	if (LookSkip > 0) { --LookSkip; M = FVector2f::ZeroVector; }   // 菜单刚关、鼠标重新捕获时会漏进一点移动量，会被当成“刚动过鼠标”而多等 2 秒才回正
	const bool bSeat = CamMode == 3, bHood = CamMode >= 2; /* 车头视角转得越偏，越不许往下看，否则会隔着风挡看进座舱 */ Look.Update(Dt, H, M, S.ViewSens, bSeat ? SeatYaw : bHood ? HoodYaw : 180.f, bSeat ? -35.f : bHood ? FMath::Lerp(-18.f, -5.f, FMath::Min(FMath::Abs(Look.Yaw) / HoodYaw, 1.f)) : -50.f, bHood ? 30.f : 35.f);
}

/** 本帧附近可动的刚体：被接管的车流与停放车、街具刚体、掉落零件 */
void ASACar::GatherNear()
{ FSASlow Sl(TEXT("相机找车"));
	NearB.Reset(); const FVector P = GetActorLocation(); auto Add = [&](UPrimitiveComponent* C) { if (C && FVector::DistSquared(C->Bounds.Origin, P) < FMath::Square(1600 + C->Bounds.SphereRadius)) NearB.Add(C); };
	for (TActorIterator<ASATraffic> I(GetWorld()); I; ++I) if (I->bActive) Add(I->Chassis);
	for (TActorIterator<ASAProp> I(GetWorld()); I; ++I) if (I->bLive) Add(I->Body);
	for (TActorIterator<ASACar> I(GetWorld()); I; ++I) if (*I != this) Add(I->Chassis);
	for (TActorIterator<ASADebris> I(GetWorld()); I; ++I) Add(Cast<UPrimitiveComponent>(I->GetRootComponent()));
	if (!City.IsValid()) if (TActorIterator<ASACity> I(GetWorld()); I) City = *I;
}
float ASACar::Free(const FVector& A, const FVector& B, float R) const
{
	const float D = FVector::Dist(A, B); if (D < .1f) return Inside(A, R) ? 0.f : 1.f; float F = 1; FHitResult H; const FCollisionShape Sh = FCollisionShape::MakeSphere(R);
	if (GetWorld()->SweepSingleByChannel(H, A, B, FQuat::Identity, ECC_Camera, Sh, FCollisionQueryParams(NAME_None, false, this))) F = H.bStartPenetrating ? 0 : H.Time;
	for (UPrimitiveComponent* C : NearB) if (C && FMath::PointDistToSegment(C->Bounds.Origin, A, B) < C->Bounds.SphereRadius + R && C->SweepComponent(H, A, B, FQuat::Identity, Sh)) F = FMath::Min(F, H.bStartPenetrating ? 0.f : H.Time);
	if (F > 0 && City.IsValid()) F = FMath::Min(F, City->Clear(A, B, R)); return F < 1 ? FMath::Max(F - 3.f / D, 0.f) : 1.f;
}
bool ASACar::Inside(const FVector& P, float R) const
{
	const FCollisionShape Sh = FCollisionShape::MakeSphere(R); if (GetWorld()->OverlapBlockingTestByChannel(P, FQuat::Identity, ECC_Camera, Sh, FCollisionQueryParams(NAME_None, false, this))) return true;
	for (UPrimitiveComponent* C : NearB) if (C && FVector::DistSquared(C->Bounds.Origin, P) < FMath::Square(C->Bounds.SphereRadius + R) && C->OverlapComponent(P, FQuat::Identity, Sh)) return true;
	return City.IsValid() && City->Clear(P + FVector(0, 0, .5f), P, R) < 1;
}
bool ASACar::InOwn(const FVector& P, float R) const { return Chassis->OverlapComponent(P, FQuat::Identity, FCollisionShape::MakeSphere(R)); }

void ASACar::CalcCamera(float Dt, FMinimalViewInfo& Out)
{
	if (CamFrame != GFrameCounter) { CamFrame = GFrameCounter; PlaceCam(Dt); if (bCamCheck) CheckCam(); } Cam->GetCameraView(Dt, Out);
}

/** 追车相机。机位始终取自“车身中心 → 车顶锚点 → 目标机位”两段球扫掠内的点，所以每帧都在空处：
 *  缩短立即生效，伸长先等 0.25 s 再约 0.5 s 平滑放回；后方被挡得太近时沿弧线抬高并俯看车。 */
void ASACar::PlaceCam(float Dt)
{
	const FSASettings& S = FSASettings::Get(); const float V = Kmh(), CR = 22.f; const FVector Up = FVector::UpVector; const FTransform X = Chassis->GetComponentTransform(); const FVector Ve = GetVelocity(); GatherNear(); const bool bCut = bCamCut; bCamCut = false;
	// 跟随行驶方向多于车头方向，侧滑时能看到弯心；不跟侧倾
	FRotator R = X.Rotator(); R.Roll = 0; R.Pitch *= .8f; if (Ve.Size2D() > 400 && V > 0) R.Yaw += FMath::FindDeltaAngleDegrees(R.Yaw, Ve.Rotation().Yaw) * (CamMode == 3 ? 0.f : CamMode == 2 ? .15f : .62f) * FMath::Clamp((Ve.Size2D() - 400) / 600, 0.f, 1.f); if (bLookBack) R.Yaw += 180.f; R.Yaw += ShotYaw;
	CamBase = bCut || bLookBack || ShotYaw != 0 ? R : FMath::RInterpTo(CamBase, R, Dt, CamMode >= 2 ? 30.f : 12.f);
	// 视角偏移加在平滑之后，手感不拖。车外视角往下看是绕到高处俯视，往上看只抬头、机位几乎不降，免得钻进路面
	UpdateLook(Dt); const float LkP = CamMode >= 2 && !bLookBack ? Look.Pitch : FMath::Min(Look.Pitch, 4.f), Tilt = Look.Pitch - LkP; CamRot = CamBase; CamRot.Pitch = CamBase.Pitch * FMath::Cos(FMath::DegreesToRadians(Look.Yaw)) + LkP; CamRot.Yaw += Look.Yaw;

	// 锚点：车身中心正上方、车顶之外。上方太低时从侧面找出口
	const FBox B = Chassis->CalcBounds(FTransform::Identity).GetBox(); const FVector E = B.GetExtent(), C = X.TransformPosition(B.GetCenter()), Ax = X.GetUnitAxis(EAxis::X), Ay = X.GetUnitAxis(EAxis::Y), Az = X.GetUnitAxis(EAxis::Z); const float Hz = FMath::Abs(Ax.Z) * E.X + FMath::Abs(Ay.Z) * E.Y + FMath::Abs(Az.Z) * E.Z;
	auto InBox = [&](const FVector& Q) { const FVector Lp = X.InverseTransformPosition(Q) - B.GetCenter(); return FMath::Abs(Lp.X) < E.X + 2 && FMath::Abs(Lp.Y) < E.Y + 2 && FMath::Abs(Lp.Z) < E.Z + 2; };   // 座舱空腔不在任何凸包里，只能按包围盒算车内
	bool bLow = false; FVector A = C + Up * (Hz + CR + 12); const float F0 = Free(C, A, CR); if (F0 < 1) A = FMath::Lerp(C, A, F0); auto BadA = [&] { return InOwn(A, 16) || InBox(A) || Inside(A, CR - 5); };
	if (F0 >= 1 && Inside(A, CR - 5)) for (float H : { 15.f, 30.f, 50.f, 75.f }) if (!Inside(A + Up * H, CR - 5) && Free(A, A + Up * H, 4) >= 1) { A += Up * H; break; }   // 压在灌木或行人上：车身中心已在它里面，扫掠不报，再抬高一点
	if (F0 < 1 || BadA())
	{
		if (F0 <= 0 || BadA())
		{
			// 由近到远、由低到高绕车找空位，且从车身能直着看到它；由严到宽：0/1 严格（1 错开 15° 再找），2/3 只要求不隔墙（车与别的车叠在一起时），4 允许在车身包围盒的凹处。
			// 网格固定在车的方向上，视角偏移只决定先试哪一边，转视角不会让锚点漏掉空位
			const FVector Fw = FRotator(0, CamBase.Yaw, 0).Vector(), Sd = FVector::CrossProduct(Up, Fw); const int32 K0 = FMath::RoundToInt(Look.Yaw / 30); bool bOk = false; const float Ot = float(FMath::Sqrt(E.X * E.X + E.Y * E.Y)) + CR + 10;
			FHitResult Hs; for (int32 Pass = 0; Pass < 5 && !bOk; ++Pass) for (float Ds : { FMath::Min(float(E.Y) + CR + 25.f, Ot), Ot, Ot * 1.5f }) for (float H : { 40.f, 110.f, 0.f, 190.f }) for (int32 K = 0; K < 12 && !bOk; ++K) { const float An = ((K % 2 ? 1 : -1) * ((K + 1) / 2) - K0 + (Pass % 2) * .5f) * PI / 6; const FVector Q = C + (-Fw * FMath::Cos(An) + Sd * FMath::Sin(An)) * Ds + Up * H; if (!InOwn(Q, 16) && (Pass == 4 || !InBox(Q)) && !Inside(Q, CR) && (Pass == 2 || Pass == 3 ? !GetWorld()->LineTraceSingleByChannel(Hs, C, Q, ECC_Camera, FCollisionQueryParams(NAME_None, false, this)) : Free(C + Up * 20, Q, 4) >= 1)) { A = Q; bOk = true; } }
			if (!bOk && !bCut && !InOwn(CamAtP, 16) && !InBox(CamAtP) && !Inside(CamAtP, CR) && FVector::Dist(CamAtP, C) < 900) A = CamAtP;   // 侧翻又被夹住时找不到空位：留在上一帧的机位
			bLow = true;
		}
	}

	// 扫掠看不见三角网格的背面，沿途再做重叠检查：碰到就停在前一格
	auto Reach = [&](const FVector& S0, const FVector& To, float Rr) { const float D = FVector::Dist(S0, To), F = Free(S0, To, Rr) * D; if (Inside(S0, Rr - 5) && !Inside(To, Rr - 5) && F >= D) return D; const FVector N = (To - S0).GetSafeNormal(); for (float X = 30; ; X += 30) { const float Y = FMath::Min(X, F); if (Inside(S0 + N * Y, Rr - 5)) { float Lo = FMath::Max(Y - 30, 0.f), Hi = Y; for (int32 K = 0; K < 4; ++K) { const float Md = (Lo + Hi) / 2; (Inside(S0 + N * Md, Rr - 5) ? Hi : Lo) = Md; } return Lo; } if (Y >= F) return F; } };
	FVector T, P; FRotator Rot; float Full = 1; const bool bSeat = CamMode == 3 && !bLookBack && EyeOf(Chassis->CarId), bHood = (CamMode == 2 && !bLookBack) || bSeat;   // 车头视角回看时改用车后机位，否则对着自己的座舱
	auto Run = [&](const FVector& To) { const float D = FVector::Dist(A, To), F = Reach(A, To, CR); if (bCut || F < CamLen) { if (F < CamLen - 5 && !bCut) CamHold = .25f; CamLen = F; } else if (F - CamLen < 3) CamLen = F; else if (CamHold > 0) CamHold -= Dt; else CamLen += (F - CamLen) * (1 - FMath::Exp(-Dt / .17f)); return A + (To - A) * (CamLen / FMath::Max(D, 1.f)); };
	if (bGarage)
	{
		Rot = FRotator(GarPitch, X.Rotator().Yaw + 180.f + GarYaw, 0); T = X.TransformPosition(FVector(0, 0, 65)) + Rot.RotateVector(FVector(-GarDist, bGarHud ? -GarDist * .17f : 0.f, 0)); P = bFreeCam ? T : Run(T); Cam->SetFieldOfView(FMath::FInterpTo(Cam->FieldOfView, 55.f, Dt, 6.f)); Lift = 0;
	}
	else if (bSeat)
	{
		// 驾驶舱：眼睛固定在座位上，跟着车身俯仰和侧倾（侧倾减半，免得晕）；头部另受加速度影响轻微移动
		const FTransform Xv = Vis->GetComponentTransform(); const auto& M = Sim(); const FVector To(FMath::Clamp(float(-M.axG) * 2.2f, -3.f, 3.f), FMath::Clamp(float(-M.ayG) * 2.0f, -2.5f, 2.5f), 0); Head = bCut ? To : FMath::VInterpTo(Head, To, Dt, 5.f);
		FRotator Bd = X.Rotator(); Bd.Roll *= .5f; P = T = Xv.TransformPosition(*EyeOf(Chassis->CarId) + Head); Rot = (FQuat(Bd) * FQuat(FRotator(Look.Pitch - 3.f, Look.Yaw, 0))).Rotator(); Lift = 0; CamLen = 60;
	}
	else if (bHood)
	{
		if (HoodOf != Chassis->CarId) { HoodOf = Chassis->CarId; FHitResult H; const FVector Q0 = X.TransformPosition(FVector(95, 0, 260)), Q1 = X.TransformPosition(FVector(95, 0, 20)); HoodZ = Chassis->SweepComponent(H, Q0, Q1, FQuat::Identity, FCollisionShape::MakeSphere(6)) ? 260 - H.Time * 240 + 22 : 112; }
		Rot = FRotator(CamRot.Pitch, CamRot.Yaw, 0); T = X.TransformPosition(FVector(95, 0, HoodZ)); P = T; for (int32 I = 0; I < 8 && (InOwn(P, 14) || Inside(P, CR - 5)); ++I) P += Up * 12; if (InOwn(P, 14) || Inside(P, CR - 5)) P = A; Lift = 0; CamLen = 60;   // 车头上方的固定点，不从车顶拉线，免得退进座舱
	}
	else
	{
		const float L = (CamMode ? 460.f : 640.f) * S.CamDist, H = (CamMode ? 62.f : 95.f) * FMath::Sqrt(S.CamDist); const FVector O = X.TransformPosition(FVector(0, 0, 90)); Full = L;
		auto At = [&](float Lf) { const float K = 1 - .35f * Lf / 75.f; return O + FRotator(FMath::Max(CamRot.Pitch - 6.f - Lf, -86.f), CamRot.Yaw, 0).RotateVector(FVector(-L * K, 0, H * K)); };
		// 后方太近：由低到高找第一个够远的仰角
		float Want = 0; if (Free(A, At(0), CR) * FVector::Dist(A, At(0)) < .45f * L) { float Best = -1; for (float Lf : { 0.f, 18.f, 36.f, 54.f, 72.f }) { const FVector Q = At(Lf); const float F = Free(A, Q, CR) * FVector::Dist(A, Q); if (F > Best + 25) { Best = F; Want = Lf; } if (F >= .45f * L) break; } }
		if (bCut) Lift = Want; else if (Want > Lift + .5f) { Lift += (Want - Lift) * (1 - FMath::Exp(-Dt / .10f)); LiftHold = .35f; } else if (LiftHold > 0) LiftHold -= Dt; else Lift += (Want - Lift) * (1 - FMath::Exp(-Dt / .40f));
		T = At(Lift); P = Run(T); Rot = FRotator(CamRot.Pitch - 6.f + Tilt, CamRot.Yaw, 0);
	}
	if (P.Z < 35 && X.GetLocation().Z < 100 && !bFreeCam) P.Z = 35;   // 落水时留在水面以上
	if (!bFreeCam && !bHood) if (const FVector Lp = X.InverseTransformPosition(P) - B.GetCenter(); FMath::Abs(Lp.X) < E.X && FMath::Abs(Lp.Y) < E.Y && FMath::Abs(Lp.Z) < E.Z) P = A;   // 凸包之间的座舱空隙也算车内
	if (!bFreeCam && !bSeat && InOwn(P, 14)) { FVector Q = P; for (int32 I = 0; I < 16 && InOwn(Q, 14); ++I) Q += Up * 10; P = InOwn(Q, 14) || Inside(Q, CR - 5) || Free(P, Q, 4) < 1 ? A : Q; }   // 车身翻立时上方仍是车身，退到锚点
	if (!bGarage && !bHood)   // 抬高或贴近后转为看向车身
	{
		const FVector Fc = X.GetLocation() + FRotator(0, CamRot.Yaw, 0).Vector() * 120 + Up * 60, Fw = FRotator(0, CamRot.Yaw, 0).Vector(); const float Hd = FMath::Max((Fc - P) | Fw, 90.f), Pl = FMath::Clamp(-FMath::RadiansToDegrees(FMath::Atan2(float(P.Z - Fc.Z), Hd)), -62.f, 20.f), W = FMath::Clamp(FMath::Max(1.15f - FVector::Dist(P, X.GetLocation()) / Full * 1.3f, Lift / 30.f), 0.f, 1.f);
		LookW = bCut ? W : FMath::FInterpTo(LookW, W, Dt, 9.f); Rot.Pitch = FMath::Lerp(Rot.Pitch, double(Pl + Tilt), double(LookW));
	}
	if (!bGarage) { const float Fv = FMath::GetMappedRangeValueClamped(FVector2f(0, 200), FVector2f(S.Fov, S.Fov + (S.bSpeedCam ? (bSeat ? 8 : 15) : 0)), FMath::Abs(V)); Cam->SetFieldOfView(bCut ? Fv : FMath::FInterpTo(Cam->FieldOfView, Fv, Dt, 4.f)); }
	Cam->SetWorldLocationAndRotation(P, Rot); CamAtP = P;
#if !UE_BUILD_SHIPPING
	static const FString Jf = [] { FString F; FParse::Value(FCommandLine::Get(), TEXT("SAJit="), F); return F; }();   // 走查用：逐帧记录车身、车壳与镜头，查抖动来自哪里
	static const bool bJab = FParse::Param(FCommandLine::Get(), TEXT("SAJitAB")); static IConsoleVariable* Jm = IConsoleManager::Get().FindConsoleVariable(TEXT("p.AsyncPhysicsBlockMode")); if (bJab && Jm) { static const bool bSw = FParse::Param(FCommandLine::Get(), TEXT("SAJitBA")); const int32 Md = (int32(GetWorld()->GetTimeSeconds() / 3) + bSw) % 2; if (Jm->GetInt() != Md) Jm->Set(Md, ECVF_SetByConsole); }   // 同一次运行里每 3 秒轮换，比帧时间
	if (!Jf.IsEmpty() && !bNpc) { static TUniquePtr<FArchive> Ar(IFileManager::Get().CreateFileWriter(*Jf)); const FVector Lc = X.GetLocation(); const FRotator Rc = X.Rotator(); const auto& M = Sim(); const FTCHARToUTF8 U(*FString::Printf(TEXT("%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.3f,%.4f,%.3f,%d,%.6f\n"), GetWorld()->GetTimeSeconds(), Dt, Lc.X, Lc.Y, Lc.Z, Rc.Yaw, Rc.Pitch, Rc.Roll, Ve.X, Ve.Y, Ve.Z, Vis->GetRelativeLocation().Z, M.w[0].comp * 100, M.w[1].comp * 100, M.w[2].comp * 100, M.w[3].comp * 100, P.X, P.Y, P.Z, Rot.Yaw, Rot.Pitch, CamBase.Yaw, CamLen, Lift, LookW, Cam->FieldOfView, KeySteer, M.w[0].steer * 57.2958, Full, Jm ? Jm->GetInt() : -1, FPlatformTime::Seconds())); if (Ar) { Ar->Serialize((void*)U.Get(), U.Length()); static int32 Nf = 0; if (++Nf % 300 == 0) Ar->Flush(); } }
#endif
}

/** 复核用的查询与定位算法相互独立：场景级重叠（不经 NearB 名单）加城市实例，半径取近裁剪面四角 */
void ASACar::CheckCam()
{
	++CamFrames; const FVector P = CamAtP; const float R = 14; const FCollisionShape Sh = FCollisionShape::MakeSphere(R); const FCollisionQueryParams Pm(NAME_None, false, this); FString W; CamMin = FMath::Min(CamMin, float(FVector::Dist(P, GetActorLocation()))); TArray<FOverlapResult> O;
	if (GetWorld()->OverlapBlockingTestByChannel(P, FQuat::Identity, ECC_Camera, Sh, Pm)) W += TEXT(" 静物"); FCollisionObjectQueryParams Ob; Ob.AddObjectTypesToQuery(ECC_Vehicle); Ob.AddObjectTypesToQuery(ECC_PhysicsBody); if (GetWorld()->OverlapMultiByObjectType(O, P, FQuat::Identity, Ob, Sh, Pm)) W += TEXT(" 刚体 ") + GetNameSafe(O[0].GetActor());
	if (const float Dc = FVector::Dist(P, GetActorLocation()); Dc < 125) UE_LOG(LogTemp, Display, TEXT("SA_CAMNEAR 帧 %d 机位 %d 回看 %d 距 %.0f 相对 %s 车俯 %.0f 倾 %.0f"), CamFrames, CamMode, bLookBack, Dc, *GetActorTransform().InverseTransformPosition(P).ToCompactString(), GetActorRotation().Pitch, GetActorRotation().Roll);
	if (City.IsValid() && City->Clear(P + FVector(0, 0, .5f), P, R) < 1) W += TEXT(" 城市实例"); const FBox Bx = Chassis->CalcBounds(FTransform::Identity).GetBox(); const FVector Lp = GetActorTransform().InverseTransformPosition(P); if (CamMode != 3 && (InOwn(P, 12) || (Bx.IsInside(Lp) && (CamMode != 2 || Lp.X < 60)))) W += TEXT(" 自己车身"); if (!W.IsEmpty()) { ++CamBad; CamWhy = W; if (CamBad < 40) UE_LOG(LogTemp, Display, TEXT("SA_CAMBAD 帧 %d 机位 %d 回看 %d 臂 %.0f 抬 %.0f 相对 %s 原因%s"), CamFrames, CamMode, bLookBack, CamLen, Lift, *GetActorTransform().InverseTransformPosition(P).ToCompactString(), *W); }
}

void ASACar::SetupPlayerInputComponent(UInputComponent* IC)
{
	Super::SetupPlayerInputComponent(IC);
	UEnhancedInputComponent* E = Cast<UEnhancedInputComponent>(IC); if (!E) return; Map = NewObject<UInputMappingContext>(this); Act.Reset();
	auto Mk = [&](FName N, EInputActionValueType T) { UInputAction* A = NewObject<UInputAction>(this, *(TEXT("IA_") + N.ToString())); A->ValueType = T; Act.Add(N, A); return A; };
	UInputAction *P = Mk("PadSteer", EInputActionValueType::Axis1D), *T = Mk("PadThrottle", EInputActionValueType::Axis1D), *B = Mk("PadBrake", EInputActionValueType::Axis1D);
	for (ETriggerEvent Ev : { ETriggerEvent::Triggered, ETriggerEvent::Completed })
	{
		E->BindActionValueLambda(P, Ev, [this](const FInputActionValue& V) { PadSteer = V.Get<float>(); });
		E->BindActionValueLambda(T, Ev, [this](const FInputActionValue& V) { PadThrottle = V.Get<float>(); });
		E->BindActionValueLambda(B, Ev, [this](const FInputActionValue& V) { PadBrake = V.Get<float>(); });
	}
	auto On = [&](FName N, TFunction<void()> F, bool bGar = false) { E->BindActionValueLambda(Mk(N, EInputActionValueType::Boolean), ETriggerEvent::Started, [this, F, bGar](const FInputActionValue&) { if (!FSASettings::Get().bMenuOpen && !bViewLock && (bGar || !bGarage)) F(); }); };
	auto Put = [this](TFunctionRef<void(FSASettings&)> F) { FSASettings& S = FSASettings::Get(); F(S); ++S.Rev; S.Save(); Apply(); };   // 游戏内切换写回设置，菜单里看到的是同一份
	On("Cam", [this] { NextCamera(); }); On("Reset", [this] { if (OnResetPressed) OnResetPressed(); }); On("Night", [this] { if (OnNightPressed) OnNightPressed(); }, true); On("ShiftUp", [this] { Chassis->Cmd.Shift = 1; }); On("ShiftDown", [this] { Chassis->Cmd.Shift = -1; });
	On("Mode", [this, Put] { bCmdMode = false; Put([](FSASettings& S) { S.Assist = (S.Assist + 1) % 3; }); }); On("Tcs", [Put] { Put([](FSASettings& S) { S.bTcs = !S.bTcs; }); }); On("Abs", [Put] { Put([](FSASettings& S) { S.bAbs = !S.bAbs; }); }); On("Auto", [Put] { Put([](FSASettings& S) { S.bAuto = !S.bAuto; }); });
	On("Swap", [this] { if (bViewLock) return; if (auto* Q = GetWorld()->GetSubsystem<USASpots>()) Q->Press(); });
	UInputAction* Lb = Mk("LookBack", EInputActionValueType::Boolean); E->BindActionValueLambda(Lb, ETriggerEvent::Started, [this](const FInputActionValue&) { if (!FSASettings::Get().bMenuOpen && !bViewLock) { bLookBack = true; bCamCut = true; } }); E->BindActionValueLambda(Lb, ETriggerEvent::Completed, [this](const FInputActionValue&) { if (bLookBack) { bLookBack = false; bCamCut = true; } });
	Remap(); PawnClientRestart();
}
/** 按设置重建动作键；手柄键固定 */
void ASACar::Remap()
{
	if (!Map) return; Map->UnmapAll(); const FSASettings& S = FSASettings::Get(); auto M = [&](FName N, std::initializer_list<FKey> K) { if (const auto* A = Act.Find(N)) for (const FKey& X : K) if (X.IsValid()) Map->MapKey(*A, X); };
	M("PadSteer", { EKeys::Gamepad_LeftX }); M("PadThrottle", { EKeys::Gamepad_RightTriggerAxis }); M("PadBrake", { EKeys::Gamepad_LeftTriggerAxis });
	M("Cam", { S.K(ESAKey::Camera), EKeys::Gamepad_FaceButton_Top }); M("Reset", { S.K(ESAKey::Reset), EKeys::Gamepad_DPad_Down }); M("Night", { S.K(ESAKey::Night), EKeys::Gamepad_LeftThumbstick }); M("ShiftUp", { S.K(ESAKey::ShiftUp), EKeys::Gamepad_FaceButton_Right }); M("ShiftDown", { S.K(ESAKey::ShiftDown), EKeys::Gamepad_FaceButton_Left });
	M("Mode", { S.K(ESAKey::Mode), EKeys::Gamepad_DPad_Up }); M("Tcs", { S.K(ESAKey::Tcs), EKeys::Gamepad_DPad_Left }); M("Abs", { S.K(ESAKey::Abs), EKeys::Gamepad_DPad_Right }); M("Auto", { S.K(ESAKey::Gearbox), EKeys::Gamepad_RightShoulder }); M("LookBack", { S.K(ESAKey::LookBack), EKeys::Gamepad_RightThumbstick }); M("Swap", { S.K(ESAKey::Swap), EKeys::Gamepad_LeftShoulder });
	if (const APlayerController* PC = Cast<APlayerController>(GetController())) if (auto* Sub = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer())) Sub->RequestRebuildControlMappings();
}
void ASACar::PawnClientRestart()
{
	Super::PawnClientRestart();
	if (const APlayerController* PC = Cast<APlayerController>(GetController()))
		if (auto* Sub = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()); Sub && Map) { Sub->RemoveMappingContext(Map); Sub->AddMappingContext(Map, 0); }
}
