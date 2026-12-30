#include "SAGameMode.h"
#include "SACar.h"
#include "SAGarage.h"
#include "SARace.h"
#include "SAStreet.h"
#include "SAZones.h"
#include "SASettings.h"
#include "SAShell.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/SlateApplication.h"
#include "SASpots.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Kismet/GameplayStatics.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "Styling/CoreStyle.h"
#include "UnrealClient.h"
#include "SACity.h"
#include "SATireFx.h"
#include "SAAudio.h"
#include "Engine/StaticMeshActor.h"
#include "Components/StaticMeshComponent.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "ContentStreaming.h"
#include "DynamicResolutionState.h"
#include "GameFramework/HUD.h"
#include "HAL/IConsoleManager.h"
#include "HAL/FileManager.h"
#if WITH_EDITOR
#include "ShaderCompiler.h"
#endif
#include "Components/DirectionalLightComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/GameViewportClient.h"
#include "SADriftDriver.h"

/** 着色器还有没有在编译（只有未烘焙的编辑器版会）：没编完时画面是棋盘格占位材质，这时量到的闪烁和帧时间都不能用 */
static int32 FtSkip = 0;
static bool SAShadersBusy()
{
#if WITH_EDITOR
	return GShaderCompilingManager && GShaderCompilingManager->GetNumRemainingJobs() > 0;
#else
	return false;
#endif
}

ASAGameMode::ASAGameMode() { PrimaryActorTick.bCanEverTick = true; DefaultPawnClass = nullptr; HUDClass = ASAHUD::StaticClass(); }

/** 该路线点能不能放车：四轮有路面，车位没有别的车、街具或墙。朝向路线方向 */
bool ASAGameMode::Spot(int32 I, FTransform& T) const
{
	return Car->Settle(Route.Pos[I], Route.Dir(I).Rotation().Yaw, T) && Vacant(T, 750);
}
/** 车位 T 没有别的车、街具或墙；Gap 为与行驶车辆的最小中心距（厘米） */
bool ASAGameMode::Vacant(const FTransform& T, float Gap) const
{
	const FSACarSpec& S = Car->Vis->Spec(); const FVector C = T.TransformPosition(FVector(0, 0, 85)), F = T.GetUnitAxis(EAxis::X) * (S.L * 50 + 40);
	if (GetWorld()->OverlapBlockingTestByChannel(C, T.GetRotation(), ECC_Camera, FCollisionShape::MakeBox(FVector(S.L * 50 + 20, S.W * 50 + 15, 45)), FCollisionQueryParams(NAME_None, false, Car))) return false;
	for (TActorIterator<ASATraffic> X(GetWorld()); X; ++X) if (X->bActive && FVector::Dist(X->GetActorLocation(), C) < Gap) return false; for (TActorIterator<ASACar> X(GetWorld()); X; ++X) if (*X != Car && FVector::Dist(X->GetActorLocation(), C) < 520) return false;
	if (const USASpots* Sp = GetWorld()->GetSubsystem<USASpots>()) { bool b = false; Sp->Bodies(C, 600, [&](const FTransform&, const FVector2D&) { b = true; }); if (b) return false; }   // 停车点的车与玩家旧车
	if (TActorIterator<ASACity> X(GetWorld()); X) { TArray<FVector> Q; X->NearCars(C, Gap + 200, Q); if (Q.Num()) return false; for (float Y : { -60.f, 0.f, 60.f }) if (X->Clear(C - F + T.GetUnitAxis(EAxis::Y) * Y, C + F + T.GetUnitAxis(EAxis::Y) * Y, 45) < 1) return false; } return true;
}
/** 从 I 起向路线后方找空位放车；都被占就退回到第一个有路面的点。场景碰撞未就绪时返回 false */
bool ASAGameMode::Place(int32 I)
{
	const int32 N = Route.Num(); FTransform T; bool bOk = false; int32 J = I; for (int32 K = 0; K < 40 && !bOk; ++K) { J = (I - K + N) % N; bOk = Spot(J, T); }
	if (!bOk) for (int32 K = 0; K < 40 && !bOk; ++K) { J = (I - K + N) % N; bOk = Car->Settle(Route.Pos[J], Route.Dir(J).Rotation().Yaw, T); } if (!bOk) return false;
	Car->ResetTo(T); Idx = Safe = J; Stuck = WaterT = VoidT = ZoneT = 0; bPlaced = true; return true;
}
/** P 处是不是江面：地形在水面以下且在江面范围内。P 只用平面位置 */
bool ASAGameMode::Water(const FVector& P) const
{
	if (!Ground.IsValid() || !Sea.IsValid()) if (TActorIterator<ASACity> C(GetWorld()); C) for (UActorComponent* X : C->GetComponents()) if (auto* M = Cast<UStaticMeshComponent>(X); M && M->GetStaticMesh()) { const FString N = M->GetStaticMesh()->GetName(); if (N == TEXT("C_W_terrain") || (N == TEXT("W_terrain") && !Ground.IsValid())) Ground = M; else if (N == TEXT("W_water")) Sea = M; }
	if (!Ground.IsValid() || !Sea.IsValid()) return false; FHitResult H; if (Ground->LineTraceComponent(H, FVector(P.X, P.Y, 1e5), FVector(P.X, P.Y, -1e5), FCollisionQueryParams(NAME_None, true))) return H.ImpactPoint.Z < -30; const FBox B = Sea->Bounds.GetBox(); return P.X > B.Min.X && P.X < B.Max.X && P.Y > B.Min.Y && P.Y < B.Max.Y;
}
/** 记录最后安全位置；落水与掉出世界自动重置。翻车只提示，不代玩家决定 */
void ASAGameMode::Hazard(float Dt)
{
	const FVector P = Car->GetActorLocation(); const float Up = Car->GetActorUpVector().Z; static const bool bFxTest = FParse::Param(FCommandLine::Get(), TEXT("SAFxTest")); if (Car->bGarage || bFxTest) return;   // 胎烟验收在高空平台上做，不能被自动重置
	if (Car->WheelsOnGround() >= 3 && Up > .8f && FMath::Abs(P.Z - Route.Pos[Idx].Z) < 200 && FMath::Abs(Route.Lateral(Idx, P)) < Route.Width[Idx] / 2 - 80) Safe = Idx;
	WaterT = P.Z < -35 && Water(P) ? WaterT + Dt : 0;   // 轮底没入 35 cm
	FHitResult H; const bool bVoid = P.Z < -3000 || (!Water(P) && Car->WheelsOnGround() == 0 && Car->GetVelocity().Z < -500 && P.Z < Route.Pos[Idx].Z - 300 && !GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, 60), P - FVector(0, 0, 30000), ECC_Visibility, FCollisionQueryParams(NAME_None, false, Car))); VoidT = bVoid ? VoidT + Dt : 0;
	if (WaterT > .7f || VoidT > .7f) { Note = WaterT > .7f ? TEXT("车辆落水，已重置") : TEXT("车辆掉出地图，已重置"); NoteT = GetWorld()->GetTimeSeconds(); UE_LOG(LogTemp, Display, TEXT("SA_HAZARD %s z %.0f"), *Note, P.Z); ResetCar(true); return; }
	// 重置区：在不该在的地方持续 0.6 s。正往江里掉或已贴近水面的归上面的落水逻辑；停在跨江轨道、地图外的仍归这里。短时间内又触发就把安全点往后退，避免循环
	const FSAZones& Zn = FSAZones::Get(); const TCHAR* Why = Zn.Why(P); if (Why && !Zn.Out(P) && (P.Z < 150 || Car->GetVelocity().Z < -300) && Water(P)) Why = nullptr; ZoneT = Why ? ZoneT + Dt : 0;
	if (ZoneT > .6f) { const double Tn = GetWorld()->GetTimeSeconds(); if (Tn - ZoneAt < 4) Safe = (Safe - FMath::Min(25, Route.Num() / 4) + Route.Num()) % Route.Num(); ZoneAt = Tn; Note = Why; NoteT = Tn; UE_LOG(LogTemp, Display, TEXT("SA_HAZARD %s %.1f %.1f %.1f"), Why, P.X / 100, P.Y / 100, P.Z / 100); ResetCar(true); }
}

void ASAGameMode::BeginPlay()
{
	Super::BeginPlay(); if (sashell::Broken()) return;   // 数据不全：只留错误页，什么都不载入
	const int32 RouteNo = USARace::BootRoute();
	if (!Route.Load(FString::Printf(TEXT("route%d.bin"), RouteNo))) { UE_LOG(LogTemp, Error, TEXT("SA: 路线文件读取失败")); return; }
	if (!TActorIterator<ASAWorldBuilder>(GetWorld()) && !TActorIterator<ASACity>(GetWorld())) GetWorld()->SpawnActor<ASAWorldBuilder>();
	FParse::Value(FCommandLine::Get(), TEXT("SAAuto="), AutoLaps); FParse::Value(FCommandLine::Get(), TEXT("SAPace="), Pace); bShots = FParse::Param(FCommandLine::Get(), TEXT("SAShots"));
	Idx = Route.Ahead(0, 6000.f);                       // 起点线前 60m 处的后方发车
	Idx = (Route.Num() - 14) % Route.Num();
	FActorSpawnParameters P; P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	Car = GetWorld()->SpawnActor<ASACar>(ASACar::StaticClass(), FTransform(Route.Dir(Idx).Rotation(), Route.Pos[Idx]), P); Car->Freeze(true); Safe = Idx;   // 先固定并隐藏，有地面后再放下
	GetWorld()->SpawnActor<ASATireFx>();   // 胎烟与胎印
	GetWorld()->SpawnActor<ASAAudio>();    // 引擎声与音效
	for (const TCHAR* K : { TEXT("SARest"), TEXT("SAWater"), TEXT("SACamTest"), TEXT("SAIdle"), TEXT("SAMemTest"), TEXT("SAAutoHold"), TEXT("SAStill") }) bOldReset |= FParse::Param(FCommandLine::Get(), K) || FString(FCommandLine::Get()).Contains(FString::Printf(TEXT("-%s="), K)); for (const TCHAR* K : { TEXT("SAResetShot="), TEXT("SACloseTest="), TEXT("SAZoneTest=") }) if (FString X; FParse::Value(FCommandLine::Get(), K, X)) bOldReset = true;
	Car->OnResetPressed = [this] { ResetCar(); };
	Car->OnNightPressed = [this] { if (TActorIterator<ASACity> C(GetWorld()); C) { TimeMode = (TimeMode + 1) % 3; C->SetTime(ESATime(TimeMode)); Car->SetLamps(TimeMode > 0); bNight = TimeMode > 0; for (TActorIterator<ASACar> N(GetWorld()); N; ++N) if (N->bNpc) N->SetLamps(bNight); } else SetNight(!bNight); };
	bRealKeys = FParse::Param(FCommandLine::Get(), TEXT("SAKeys"));
	Car->bAutoKeys = AutoLaps > 0 && !bRealKeys; if (FParse::Param(FCommandLine::Get(), TEXT("SANight"))) { SetNight(true); TimeMode = 2; } if (FParse::Param(FCommandLine::Get(), TEXT("SADusk"))) TimeMode = 1;
	if (TActorIterator<ASACity> C(GetWorld()); C) { C->SetTime(ESATime(TimeMode)); Car->SetLamps(TimeMode > 0); bNight = TimeMode > 0; }
	if (APlayerController* PC = GetWorld()->GetFirstPlayerController()) PC->Possess(Car);
	if (APlayerController* PC = GetWorld()->GetFirstPlayerController(); PC && AutoLaps == 0) { PC->SetInputMode(FInputModeGameOnly()); PC->SetShowMouseCursor(false); }
	Csv = TEXT("t,s,x,y,z,kmh,lat,steer,keysteer,thr,brk,wheels,hits,lap\n");
}

void ASAGameMode::ResetCar(bool bAuto) { if (!Car || !bPlaced) return; bAttract = false; if (USARace* R = USARace::Of(this); R && R->OnReset()) return; if (Car->bGarage) SetGarage(false); bLapDirty = true; ++Resets; auto& Hc = *Car->Chassis; const float Hp0 = Hc.Hp; const auto* St = USAStreet::Of(this); const bool bKeep = Hp0 > 0 && St && St->Chase != USAStreet::EChase::None; ON_SCOPE_EXIT { if (bKeep) Hc.Hp = Hp0; };   // 追逐中手动重置不回血
	FTransform T; if (AutoLaps > 0 || bOldReset || !Trail.Take(*this, T, bAuto)) { Place(Safe); return; }   // 自动跑圈与旧检查项仍用路线点
	Car->ResetTo(T); Idx = Route.Nearest(T.GetLocation()); Stuck = WaterT = VoidT = ZoneT = 0;
}
/** 玩家血量清零：警车撤走，1.6 秒后在最近的停车场重生，换成停在那里的车，满血，3 秒内不掉血。比赛中不换车，回到赛道继续 */
void ASAGameMode::Death(float Dt)
{
	auto& K = *Car->Chassis; if (Car->bGarage || AutoLaps > 0 || K.Hp > 0) { DeadT = 0; return; } auto* Sp = GetWorld()->GetSubsystem<USASpots>(); const auto* Rc = USARace::Of(this); const bool bRace = Rc && Rc->bRacing; auto Say = [&](const FString& X) { Note = X; NoteT = GetWorld()->GetTimeSeconds(); }; APlayerController* PC = GetWorld()->GetFirstPlayerController(); auto Black = [&](float A, float B, float T, bool bHold) { if (PC && PC->PlayerCameraManager) PC->PlayerCameraManager->StartCameraFade(A, B, T, FLinearColor::Black, false, bHold); };
	const FVector P = Car->GetActorLocation(); if (!Car->bWreck) { Car->bWreck = true; if (auto* St = USAStreet::Of(this)) St->EndChase(false); if (!bRace && Sp) Sp->Pick(P); Say(bRace ? TEXT("车辆损毁，正在回到赛道") : TEXT("车辆损毁，正在前往最近的停车场")); }
	const float Was = DeadT; DeadT += FMath::Min(Dt, .1f); if (!bRace && Was < 1.35f && DeadT >= 1.35f) Black(0, 1, .22f, true); if (DeadT < 1.6f) return; DeadT = 0; FString At;
	if (!bRace && Sp && Sp->Go(At))
	{
		const FVector Q = Car->GetActorLocation(); ++Resets; bLapDirty = true; Idx = Safe = Route.Nearest(Q); Stuck = WaterT = VoidT = ZoneT = 0; Trail.Clear(); Trail.Q.Add({ Q, float(Car->GetActorRotation().Yaw) }); Say(At);   // 之后手动重置不会回到损毁的地方
	}
	else ResetCar(true);
	if (!bRace) Black(1, 0, .5f, false); if (K.Hp > 0) { K.Shield = GetWorld()->GetTimeSeconds() + 3; UE_LOG(LogTemp, Display, TEXT("SA_HP 玩家重生 %s %s 距损毁处 %.0f m"), *At, *K.CarId, FVector::Dist(P, Car->GetActorLocation()) / 100); }
}
void ASAGameMode::SetGarage(bool bOn) { if (!Car || !bPlaced || Car->bGarage == bOn) return; if (USARace* R = USARace::Of(this); bOn && R && R->NoGarage()) return; bAttract = false; Car->SetGarage(bOn); bLapDirty = true; GarRow = 0; }

/** 灰盒昼夜：同一盏方向光在日光与月光间切换（大气与天光随之变暗），夜间点亮车灯与护栏/标线/网格描边。 */
void ASAGameMode::SetNight(bool bOn)
{
	bNight = bOn;
	for (TActorIterator<ADirectionalLight> I(GetWorld()); I; ++I) { I->GetLightComponent()->SetIntensity(bOn ? 0.8f : 6.f); I->GetLightComponent()->SetLightColor(bOn ? FLinearColor(.55f, .7f, 1.f) : FLinearColor::White); }
	for (TActorIterator<ASAWorldBuilder> I(GetWorld()); I; ++I) I->SetGlow(bOn ? 1.f : 0.f);
	Car->SetLamps(bOn);
}

void ASAGameMode::StartLap()
{
	if (LapStart >= 0)
	{
		LastLap = Now - LapStart; Sec.Add(LastLap);
		UE_LOG(LogTemp, Display, TEXT("SA_LAP %d time=%.2f dirty=%d s1=%.2f s2=%.2f"), Lap, LastLap, bLapDirty, Sec.IsValidIndex(0) ? Sec[0] : 0, Sec.IsValidIndex(1) ? Sec[1] : 0);
		if (!bLapDirty && (BestLap == 0 || LastLap < BestLap)) { BestLap = LastLap; BestSec = Sec; }
	}
	++Lap; LapStart = Now; Sec.Reset(); NextCP = 1; bLapDirty = false;
}

void ASAGameMode::Tick(float Dt)
{
	{ static double T0 = 0; const double T1 = FPlatformTime::Seconds(); if (T0 > 0 && GetWorld()->GetTimeSeconds() > 6.f && WarmAt < 0) { const float F = float((T1 - T0) * 1000); if (SAShadersBusy()) ++FtSkip; else Ft.Add(F); extern RENDERCORE_API uint32 GRenderThreadTime, GGameThreadTime; if (F > 55.f && Car) UE_LOG(LogTemp, Display, TEXT("SA_HITCH %.0f ms 帧 %d 时刻 %.1f 里程 %.0f 游戏线程 %.0f 渲染线程 %.0f"), F, Ft.Num(), GetWorld()->GetTimeSeconds(), Route.Num() ? Route.S[Idx] / 100 : 0.f, FPlatformTime::ToMilliseconds(GGameThreadTime), FPlatformTime::ToMilliseconds(GRenderThreadTime)); } T0 = T1; }   // 真实帧时间
	Super::Tick(Dt);
	{ static float Lim = -1; if (Lim < 0) { Lim = 0; FParse::Value(FCommandLine::Get(), TEXT("SALimit="), Lim); } const float T = GetWorld()->GetTimeSeconds(); if (Lim > 0 && T > Lim) { if (AutoLaps > 0) Finish(TEXT("limit")); else FPlatformMisc::RequestExit(false); return; } }
	if (!Car || Route.Num() == 0) return;
	if (!bPlaced) { if (!Place(Idx)) { if (static int32 W = 0; ++W == 600) UE_LOG(LogTemp, Error, TEXT("SA: 起点附近没有可落脚的路面")); return; } if (USARace* R = USARace::Of(this)) R->Resume(); UE_LOG(LogTemp, Display, TEXT("SA_PLACED 帧 %llu 时刻 %.2f"), GFrameCounter, GetWorld()->GetTimeSeconds()); }
#if !UE_BUILD_SHIPPING
	{ extern bool SABumpRun(UWorld*, const AActor*); static bool bOnce = false; if (!bOnce && GetWorld()->GetTimeSeconds() > 1.5f) { bOnce = true; if (SABumpRun(GetWorld(), Car)) { FPlatformMisc::RequestExit(false); return; } } }
#endif
	if (static float A = -1; A < 0 && GetWorld()->GetTimeSeconds() > 1 && FParse::Value(FCommandLine::Get(), TEXT("SASect="), A))   // 横断面：引擎里实际参与碰撞的面
	{
		int32 J = 0; while (J < Route.Num() - 1 && Route.S[J] < A * 100) ++J; const FVector D = Route.Dir(J), R = FVector::CrossProduct(FVector::UpVector, D).GetSafeNormal(); FHitResult H; FCollisionQueryParams Pm(NAME_None, true, Car);
		auto Say = [&](const TCHAR* K, float X, bool b) { UE_LOG(LogTemp, Display, TEXT("SA_SECT %s %.2f -> %s"), K, X, b ? *FString::Printf(TEXT("横%.2f 高%.2f 法 %.2f %.2f %.2f %s"), ((H.ImpactPoint - Route.Pos[J]) | R) / 100, (H.ImpactPoint.Z - Route.Pos[J].Z) / 100, H.ImpactNormal | D, H.ImpactNormal | R, H.ImpactNormal.Z, *GetNameSafe(Cast<UStaticMeshComponent>(H.GetComponent()) ? Cast<UStaticMeshComponent>(H.GetComponent())->GetStaticMesh() : nullptr)) : TEXT("无")); };
		for (float Z = 20; Z < 150; Z += 10) Say(TEXT("横射 高"), Z / 100, GetWorld()->LineTraceSingleByChannel(H, Route.Pos[J] + R * 400 + FVector(0, 0, Z), Route.Pos[J] + R * 800 + FVector(0, 0, Z), ECC_Visibility, Pm));
		for (float X = 500; X < 680; X += 10) Say(TEXT("下射 横"), X / 100, GetWorld()->LineTraceSingleByChannel(H, Route.Pos[J] + R * X + FVector(0, 0, 250), Route.Pos[J] + R * X - FVector(0, 0, 250), ECC_Visibility, Pm));
	}
	if (static float A = -1; A > -2 && (A >= 0 || FParse::Value(FCommandLine::Get(), TEXT("SAResetShot="), A)))   // 真实按键通道：重置 → 点一下左键 → 连同 HUD 截图
	{
		static float T = 0; static int32 Ph = 0; static float Z0 = 0; APlayerController* PC = GetWorld()->GetFirstPlayerController(); T += Dt; auto Key = [&](bool b) { PC->InputKey(FInputKeyEventArgs::CreateSimulated(FSASettings::Get().K(ESAKey::Left), b ? IE_Pressed : IE_Released, b ? 1.f : 0.f)); };
		if (Ph == 0 && T > 14) { Safe = FMath::Clamp(int32(A * Route.Num()), 0, Route.Num() - 1); ResetCar(); Z0 = Car->GetActorLocation().Z; Ph = 1; T = 0; } else if (Ph == 1 && T > 7) { Key(true); Ph = 2; T = 0; } else if (Ph == 2 && T > .12f) { Key(false); Ph = 3; T = 0; }
		else if (Ph == 3 && T > 2) { UE_LOG(LogTemp, Display, TEXT("SA_CHK shot 高度变化 %.2f cm 四轮 %d 转角 %.2f°"), Car->GetActorLocation().Z - Z0, Car->WheelsOnGround(), Car->Chassis->Drv.steer * 57.3); FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / TEXT("Shots/reset.png"), true, false); Ph = 4; T = 0; } else if (Ph == 4 && T > 1) { FPlatformMisc::RequestExit(false); return; }
	}
#if !UE_BUILD_SHIPPING
	{ extern bool SACrashRun(UWorld*, ASACar*, ASACity*, float); ASACity* Ct = nullptr; if (TActorIterator<ASACity> It(GetWorld()); It) Ct = *It; if (SACrashRun(GetWorld(), Car, Ct, Dt)) return; }
#endif
	if (FSATrailTest::Tick(this, Dt) || FSAZoneTest::Tick(this, Dt) || GuardTest(Dt) || Checks(Dt) || DriveTest(Dt)) return;
	if (static float A = -1; FParse::Value(FCommandLine::Get(), TEXT("SATrace="), A) && Route.Num() && FMath::Abs(Route.S[Idx] / 100 - A) < 40) { const auto& M = Car->Sim(); const FTransform X = Car->Chassis->GetComponentTransform(); const FVector D = Route.Dir(Idx), L = X.GetLocation() - Route.Pos[Idx]; UE_LOG(LogTemp, Display, TEXT("SA_TR %.2f s%.0f 横%.2f 高%.2f 倾%.1f 俯%.1f 偏航差%.1f β%.1f v%.0f 需%.2f 角%.1f 载%.0f %.0f %.0f %.0f 压缩%.2f %.2f %.2f %.2f 滑%.2f %.2f 撞%d"), Now, Route.S[Idx] / 100, (L | FVector::CrossProduct(FVector::UpVector, D).GetSafeNormal()) / 100, (L.Z - D.Z * (L | D)) / 100, X.Rotator().Roll, X.Rotator().Pitch, FRotator::NormalizeAxis(X.Rotator().Yaw - D.Rotation().Yaw), M.beta * 57.3, M.vx * 3.6, Car->Chassis->Drv.steer, M.w[0].steer * 57.3, M.w[0].fz, M.w[1].fz, M.w[2].fz, M.w[3].fz, M.w[0].comp, M.w[1].comp, M.w[2].comp, M.w[3].comp, M.w[0].alpha * 57.3, M.w[2].alpha * 57.3, Car->WallHits); }
	if (CarShots()) return;
	if (Cams()) return;
	if (WarmUp()) return;
	if (bAttract) return;
	Garage(); if (!Car->bGarage) Now += Dt; Death(Dt);
	const int32 N = Route.Num(); Idx = Route.Nearest(Car->GetActorLocation(), Idx); Hazard(Dt); Trail.Tick(*this, Dt);
	// 24 个检查点，按序通过才算圈；3 段分段
	const int32 CP = Idx * 24 / N; static const bool bLaps = !USARace::Wanted();   // 有比赛层时圈速由它管，这里只服务自动测试
	if (!bLaps) {}
	else if (LapStart < 0) { if (Idx < N / 4) StartLap(); }
	else if (CP == NextCP % 24)
	{
		if (NextCP == 24) StartLap();
		else { if (NextCP % 8 == 0) { Sec.Add(Now - LapStart); const int32 K = Sec.Num() - 1; SecDelta = BestSec.IsValidIndex(K) ? Sec[K] - BestSec[K] : 0; } ++NextCP; }
	}
	if (const APlayerController* PC = GetWorld()->GetFirstPlayerController(); PC && AutoLaps == 0 && !bInputSeen && PC->IsInputKeyDown(FSASettings::Get().K(ESAKey::Throttle))) { bInputSeen = true; UE_LOG(LogTemp, Display, TEXT("SA_INPUT 收到玩家油门键")); }
	const float V = Car->Kmh(); const int32 W = Car->WheelsOnGround();
	const bool bFell = Car->GetActorLocation().Z < Route.Pos[Idx].Z - 600.f && (AutoLaps > 0 || Car->WheelsOnGround() == 0); const bool bFlip = Car->GetActorUpVector().Z < 0.2f;
	Stuck = (bFell || bFlip || (AutoLaps > 0 && FMath::Abs(V) < 3.f && Now > 4)) ? Stuck + Dt : 0;
	if (AutoLaps > 0)
	{
		Drive(Dt);
		const float Lat = Route.Lateral(Idx, Car->GetActorLocation()) / 100.f;
		if (LapStart >= 0) { ++Frames; Air = W == 0 ? Air + Dt : 0; AirFrames += W == 0; MaxAir = FMath::Max(MaxAir, Air); MaxLat = FMath::Max(MaxLat, FMath::Abs(Lat)); MaxKmh = FMath::Max(MaxKmh, V); if (FMath::Abs(Lat) > Route.Width[Idx] / 200.f - 1.25f) ScrapeT += Dt; }
		AutoT += Dt;
		if (AutoT > 0.1) { AutoT = 0; const FVector L = Car->GetActorLocation(); Csv += FString::Printf(TEXT("%.2f,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f,%.3f,%.0f,%.2f,%.2f,%d,%d,%d\n"), Now, Route.S[Idx] / 100, L.X / 100, -L.Y / 100, L.Z / 100, V, Lat, Car->Chassis->Drv.steer, Car->KeySteer, Car->Chassis->Drv.throttle, Car->Chassis->Drv.brake, W, Car->WallHits, Lap); }
		if (Stuck > 3.f) { UE_LOG(LogTemp, Warning, TEXT("SA_STUCK s=%.0f fell=%d flip=%d"), Route.S[Idx] / 100, bFell, bFlip); ResetCar(); }
		if (Lap > AutoLaps) Finish(TEXT("done")); else if (Now > 400.0 * AutoLaps || Resets > 8) Finish(TEXT("timeout"));
		
		if (bShots) Shots();
	}
}

/** 把虚拟按键送出去：平时写 KeySteer 等，-SAKeys 时发真实按键事件（走引擎输入系统，验证玩家键盘路径） */
void ASAGameMode::Press(float K, bool Th, bool Br)
{
	if (K != 0 && K * PrevKey <= 0) ++KeyFlips; PrevKey = K; if (!bRealKeys) { Car->KeySteer = K; Car->KeyThrottle = Th; Car->KeyBrake = Br; return; }
	APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC) return; const FSASettings& S = FSASettings::Get(); const bool Hold[4] = { Th, Br, K < 0, K > 0 }; const FKey Key[4] = { S.K(ESAKey::Throttle), S.K(ESAKey::Brake), S.K(ESAKey::Left), S.K(ESAKey::Right) };
	for (int32 I = 0; I < 4; ++I) if (Hold[I] != bHeld[I]) { bHeld[I] = Hold[I]; PC->InputKey(FInputKeyEventArgs::CreateSimulated(Key[I], Hold[I] ? IE_Pressed : IE_Released, Hold[I] ? 1.f : 0.f)); }
}

/** 测试驾驶员：10 Hz 决策，先算想要的前轮角。平时按模拟量输入；-SATap 或 -SAKeys 时只用 0/1 按键，靠连续点按去凑，和键盘玩家一样 */
void ASAGameMode::Drive(float Dt)
{
	const auto& Sm = Car->Sim(); const auto& Dv = Car->Chassis->Drv; bool bS = false; static const bool bTapS = bRealKeys || FParse::Param(FCommandLine::Get(), TEXT("SATap")); static sa::TapSteer Tp;
	auto Tap = [&](bool& b, float& At, float Want, float Is) { At += Dt; const bool N = Want > .95f || (Want > .02f && Is < Want); if (N != b && (At > .05f || Want <= 0)) { b = N; At = 0; bS = true; } }; float K0 = PrevKey; if (bTapS) if (const float Kt = float(Tp.update(Dt, WantS, Dv, sa::telemetry(Sm))); Kt != PrevKey) { K0 = Kt; bS = true; } static float AvT = 0, AvB = 0; AvT += (float(Dv.throttle) - AvT) * FMath::Min(Dt / .15f, 1.f); AvB += (float(Dv.brake) - AvB) * FMath::Min(Dt / .15f, 1.f); Tap(bT, AccT, WantT, AvT); Tap(bB, AccB, WantB, AvB);   // 踏板松得比踩得快，按平均深度去凑
	 if (bS) Press(K0, bT, bB);   // 每次按下或松开至少 50 ms
	KeyClock += Dt; if (KeyClock < 0.1f) return; KeyClock = 0;
	const float V = FMath::Max(Car->GetVelocity().Size() / 100.f, 1.f);
	const FVector P = Car->GetActorLocation(); const float LookM = FMath::Clamp(4.5f + V * .71f, 7.f, 38.8f);   // 以下系数由离线路线模型（同一份动力学与输入层）搜索得到
	float Side = 0, Jam = 1e3f;   // 前方车流：从空的一侧绕过；绕不开就跟车
	if (TActorIterator<ASACity> C(GetWorld()); C)
	{
		TArray<FVector> Q; C->NearCars(P, 7000.f, Q); float Best = 1e9f; const int32 N = Route.Num();
		for (const FVector& X : Q)
		{
			const int32 J = Route.Nearest(X, Idx); const float D = float((J - Idx + N) % N) * Route.Length / N / 100.f, La = Route.Lateral(J, X) / 100.f, Hw = Route.Width[J] / 200.f; if (D > 60.f || D < 1.f || FMath::Abs(X.Z - Route.Pos[J].Z) > 400 || FMath::Abs(La) > Hw + 1 || D > Best) continue;
			Best = D; Side = FMath::Abs(La) > 2.7f ? 0.f : FMath::Clamp(La > 0 ? La - 2.7f : La + 2.7f, 1.3f - Hw, Hw - 1.3f); Jam = FMath::Abs(La - Side) < 2.1f ? FMath::Max(D - 8.f, 0.f) : 1e3f;
		}
	}
	const int32 Tj = Route.Ahead(Idx, LookM * 100); const FVector Sd = FVector::CrossProduct(FVector::UpVector, Route.Dir(Tj)).GetSafeNormal() * Side * 100.f;
	const FVector Aim = Route.Pos[Tj] + Sd - P - Car->GetVelocity() * .11f; const float Ya = FMath::DegreesToRadians(Car->GetActorRotation().Yaw) + float(Sm.yaw) * .11f, Cy = FMath::Cos(Ya), Sy = FMath::Sin(Ya); const FVector2D L((Aim.X * Cy + Aim.Y * Sy) / 100, (Aim.Y * Cy - Aim.X * Sy) / 100);   // 按当前横摆预测 0.11 s 后的位姿，抵掉方向盘转动的滞后
	const float Kappa = 2.f * L.Y / FMath::Max(L.X * L.X + L.Y * L.Y, 1.f);
	// 目标曲率 → 前轮侧偏需要量 → 前轮角 = 前轮实际行进方向 + 侧偏角；横摆率偏差补进需要量。低速只看几何
	const float Mu = Sm.s.mu[0], Q = FMath::Clamp(Kappa * V * V / (Mu * 9.81f) + .213f * (Kappa * V - float(Sm.yaw)) - .10f * float(Sm.dBeta), -.835f, .835f), Al = .105f * FMath::Tan(FMath::Asin(Q) / 1.38f) / FMath::Tan(PI / 2 / 1.38f), Geo = FMath::Atan(Sm.s.wb() * Kappa), Bw = FMath::Clamp((V - 4) / 4, 0.f, 1.f);
	WantS = FMath::Clamp(FMath::Lerp(Geo, float(Sm.frontDir) * 1.04f + float(Sm.dBeta) * .023f + Al, Bw), -float(Sm.s.maxLock), float(Sm.s.maxLock)); const float K = bTapS ? PrevKey : float(sa::steerStick(WantS, Dv, sa::telemetry(Sm)));
	float Tgt = 1e3f; static float Gk = -1; if (Gk < 0) { Gk = 1; FParse::Value(FCommandLine::Get(), TEXT("SAGrip="), Gk); } const float GripK = Gk * FMath::Sqrt(FMath::Min(Mu, 1.15f));
	// 限速规划：平面弯道按抓地 72%，凸坡按离地余量，制动距离计入纵坡（下坡更长）
	static TArray<float> Lim; static FString LimOf; if (Lim.Num() != Route.Num() || LimOf != Car->Chassis->CarId)
	{
		LimOf = Car->Chassis->CarId;
		Lim.SetNum(Route.Num()); for (int32 J = 0; J < Route.Num(); ++J)
		{
			float Vl = 95; for (float W : { 900.f, 1500.f }) { const FVector P0 = Route.Pos[Route.Ahead(J, Route.Length - W)], P1 = Route.Pos[J], P2 = Route.Pos[Route.Ahead(J, W)]; const FVector A = (P1 - P0) / 100, B = (P2 - P1) / 100; const float La = A.Size2D(), Lb = B.Size2D(); if (La < 1 || Lb < 1) continue;
				const float Kh = FMath::Abs(FMath::FindDeltaAngleRadians(FMath::Atan2(A.Y, A.X), FMath::Atan2(B.Y, B.X))) / ((La + Lb) / 2), Kv = (A.Z / La - B.Z / Lb) / ((La + Lb) / 2); Vl = FMath::Min(Vl, FMath::Sqrt(.72f * Mu * 9.81f / FMath::Max(Kh, 1e-4f))); Vl = FMath::Min(Vl, FMath::Sqrt(.6f * 9.81f / FMath::Max(Kv, 1e-4f))); }
			Lim[J] = Vl;
		}
		// 路线数据是平滑的，真实路面网格未必：每 0.5 m 探一次高度，1.5 m 基线的坡度突变按“竖向速度突变不超过 1.3 m/s”限速，并列出突变点
		TArray<float> H; TArray<int32> At; FCollisionQueryParams Pm(NAME_None, false, Car); for (int32 I = 0; I < Route.Num(); ++I) { const FVector A = Route.Pos[I], B = Route.Pos[(I + 1) % Route.Num()]; const int32 Mn = FMath::Max(1, FMath::RoundToInt(FVector::Dist(A, B) / 50)); for (int32 U = 0; U < Mn; ++U) { const FVector X = FMath::Lerp(A, B, float(U) / Mn); FHitResult Ht; H.Add(GetWorld()->LineTraceSingleByChannel(Ht, X + FVector(0, 0, 120), X - FVector(0, 0, 200), ECC_Visibility, Pm) ? Ht.ImpactPoint.Z : X.Z); At.Add(I); } }
		int32 Last = -99; for (int32 U = 3; U + 3 < H.Num(); ++U) if (const float Ds = FMath::Abs((H[U + 3] - H[U]) - (H[U] - H[U - 3])) / 150; Ds > .035f) { const int32 J = At[U]; Lim[J] = FMath::Min(Lim[J], FMath::Max(1.3f / Ds, 5.f)); if (Ds > .06f && U - Last > 12) { Last = U; UE_LOG(LogTemp, Display, TEXT("SA_BUMP s%.1f 坡度突变 %.0f%% 路面比路线高 %.0f cm"), Route.S[J] / 100, Ds * 100, H[U] - Route.Pos[J].Z); } }
	}
	for (float D = 0; D < 180; D += 6) { const int32 J = Route.Ahead(Idx, D * 100); const float Vt = .85f * FMath::Min(Route.Speed[J] * Pace * GripK, Lim[J] * Pace / .85f * Gk), Gr = D > 1 ? (Route.Pos[J].Z - Route.Pos[Idx].Z) / (D * 100) : 0; Tgt = FMath::Min(Tgt, FMath::Sqrt(Vt * Vt + 2 * FMath::Max(3.5f * Mu + 9.81f * Gr, 1.5f) * FMath::Max(D - 0.30f * V, 0.f))); }
	if (Jam < 900.f) Tgt = FMath::Min(Tgt, FMath::Sqrt(2 * 6.f * Jam) + 2.f);
	// 踏板只有 0/1：定一个想要的踏板深度，再点按去凑。驱动轮剩余抓地 = 摩擦圆扣掉侧向占用；没有牵引力控制与 ABS，打滑、抱死就松
	const int32 D0 = Sm.s.drive == sa::Drive::RWD ? 2 : 0, D1 = Sm.s.drive == sa::Drive::FF ? 1 : 3; double Fz = 0, Kp = 0, Kb = 0; for (int32 I = 0; I < 4; ++I) { if (I >= D0 && I <= D1) { Fz += Sm.w[I].fz; Kp = FMath::Max(Kp, Sm.w[I].kappa); } Kb = FMath::Min(Kb, Sm.w[I].kappa); }
	const float Ly = FMath::Clamp(FMath::Max(float(FMath::Abs(Sm.ayG)) / Mu, V > 5 ? FMath::Abs(Q) : 0.f) * 1.05f, 0.f, 1.f), Room = FMath::Sqrt(1 - Ly * Ly), Fe = FMath::Max(Sm.s.engineTorque(FMath::Max(Sm.rpm(), 2500.)) * FMath::Abs(Sm.ratio()) * .88 / Sm.s.ax[D0 / 2].r, 500.), Rear = V > 4 ? FMath::Abs(FMath::Atan2(float(Sm.vy - Sm.s.b * Sm.yaw), FMath::Abs(float(Sm.vx)))) : 0;   // Rear：后轴侧滑角
	WantT = V < Tgt ? FMath::Clamp(float(Mu * Fz * .85 * Room / Fe), .12f, 1.f) * FMath::Clamp((Tgt - V) * .6f + .25f, 0.f, 1.f) : 0; if (Rear > .20f || Kp > .16) WantT = 0; WantB = V > Tgt + .5f ? FMath::Clamp((V - Tgt) * .35f, .15f, .70f) * FMath::Max(Room, .25f) : 0; if (Kb < -.15 || Rear > .20f) WantB *= .3f;
	Press(K, bT, bB);
}

/** 护栏验收：-SAGuard 沿线每 50 m 向两侧护栏以 70 km/h、20° 撞一次，车身中心越过护栏面即为穿透。 */
bool ASAGameMode::GuardTest(float Dt)
{
	static const bool bOn = FParse::Param(FCommandLine::Get(), TEXT("SAGuard")); if (!bOn || !Car) return false;
	static int32 I = 0, Sd = -1, N = 0, Bad = 0; static float T = -1, Mx = 0, Wall = 0; static FVector O, Nm; static FString Nam; static int32 H0 = 0; static float Ang = 20, Gv = 70; static bool b1 = false; if (!b1) { b1 = true; FParse::Value(FCommandLine::Get(), TEXT("SAAng="), Ang); FParse::Value(FCommandLine::Get(), TEXT("SAGv="), Gv); }
	if (T >= 0) { T += Dt; { const FVector Pc = Car->Chassis->GetComponentTransform().TransformPosition(FVector(0, 0, 60)); const int32 J = Route.Nearest(Pc, I, 14); const FVector Dj = Route.Dir(J), Nj = FVector::CrossProduct(FVector::UpVector, Dj).GetSafeNormal() * Sd; Mx = FMath::Max(Mx, float((Pc - Route.Pos[J]) | Nj)); } if (FParse::Param(FCommandLine::Get(), TEXT("SAGuardLog"))) { const auto& M = Car->Sim(); const FTransform X = Car->Chassis->GetComponentTransform(); UE_LOG(LogTemp, Display, TEXT("SA_GL s%.0f 侧%d t%.2f 距墙%.2f 高%.2f 倾%.1f 俯%.1f 撞%d 触%d%d%d%d 压缩%.2f %.2f %.2f %.2f"), Route.S[I] / 100, Sd, T, (Wall - ((X.GetLocation() - O) | Nm)) / 100, (X.GetLocation().Z - Route.Pos[Route.Nearest(X.GetLocation(), I, 12)].Z) / 100, X.Rotator().Roll, X.Rotator().Pitch, Car->WallHits - H0, M.w[0].contact, M.w[1].contact, M.w[2].contact, M.w[3].contact, M.w[0].comp, M.w[1].comp, M.w[2].comp, M.w[3].comp); }
		if (T < 1.1f) return true; ++N; const bool B = Mx > Wall + 25; Bad += B; if (B) UE_LOG(LogTemp, Display, TEXT("SA_GUARD 穿透 s%.0f 侧%d 护栏距 %.2f 最远 %.2f 撞击 %d 高差 %.2f %s"), Route.S[I] / 100, Sd, Wall / 100, Mx / 100, Car->WallHits - H0, (Car->GetActorLocation().Z - O.Z) / 100, *Nam); T = -1; }
	while (true)
	{
		Sd = -Sd; if (Sd > 0 && N + I > 0) I += FMath::Max(1, FMath::RoundToInt(5000 / FMath::Max(FVector::Dist(Route.Pos[0], Route.Pos[1]), 1.))); if (I >= Route.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_GUARD 结束 共 %d 次 穿透 %d"), N, Bad); FPlatformMisc::RequestExit(false); return true; }
		const FVector D = Route.Dir(I); Nm = FVector::CrossProduct(FVector::UpVector, D).GetSafeNormal() * Sd; O = Route.Pos[I]; FHitResult Ht; FCollisionQueryParams Pm(NAME_None, false, Car);
		if (!GetWorld()->LineTraceSingleByChannel(Ht, O + FVector(0, 0, 60), O + FVector(0, 0, 60) + Nm * 1500, ECC_Visibility, Pm) || Ht.Distance < 200 || FMath::Abs(Ht.ImpactNormal | Nm) < .8f) { if (Sd < 0 && N == 0) N = 0; if (I == 0 && Sd < 0) ++I; continue; }
		Wall = Ht.Distance; Nam = GetNameSafe(Ht.GetActor()) + TEXT("/") + (Cast<UStaticMeshComponent>(Ht.GetComponent()) ? GetNameSafe(Cast<UStaticMeshComponent>(Ht.GetComponent())->GetStaticMesh()) : FString()); FRotator R = D.Rotation(); R.Yaw += Ang * Sd; Car->Chassis->Repair(); Car->Chassis->Teleport(FTransform(R, O + Nm * (Wall - 190) - D * 0 + FVector(0, 0, 12)), Gv * 27.78f); Car->KeySteer = Car->KeyThrottle = Car->KeyBrake = 0; H0 = Car->WallHits; T = Mx = 0; return true;
	}
}

/** 专项自查：-SARest 贴地重置，-SAWater 落水重置，-SACamTest 相机不入物体，-SAIdle 无输入与设置，-SAResetShot=路线进度 重置后截图。各自输出 SA_CHK 后退出 */
bool ASAGameMode::Checks(float Dt)
{
	static int32 Kind = -1; if (Kind < 0) { Kind = 0; int32 I = 0; for (const TCHAR* K : { TEXT("SARest"), TEXT("SAWater"), TEXT("SACamTest"), TEXT("SAIdle"), TEXT("SAAutoHold"), TEXT("SAStill") }) if (++I; FParse::Param(FCommandLine::Get(), K) || FString(FCommandLine::Get()).Contains(FString::Printf(TEXT("-%s="), K))) Kind = I; } if (!Kind) return false;
	if (Kind == 3 && FApp::CanEverRender()) { static const double R0 = FPlatformTime::Seconds(); if (WarmAt >= 0) WarmAt = -1; if (FPlatformTime::Seconds() - R0 < 14) return false; }   // 截图时等着色器与贴图
	static int32 N = -1, Bad = 0; static float T = 0; static FVector P0; T += Dt; const auto& M = Car->Sim(); const FVector P = Car->GetActorLocation(), V = Car->GetVelocity(); auto Done = [] { FPlatformMisc::RequestExit(false); Kind = 0; }; const int32 Rn = Route.Num();
	if (Kind == 1)
	{
		static float Dz = 0, Vz = 0, Lo = 1, Hi = 1, Dh = 0; static int32 Miss = 0; static float WD = 0, WV = 0; const float St = M.s.mass * 9.81f; Car->bAutoKeys = true;
		if (N < 0) { N = 0; T = 0; P0 = P; Dz = Vz = Dh = 0; Miss = 0; Lo = Hi = 1; return true; }   // 第 0 次就是开局
		Dz = FMath::Max(Dz, float(FMath::Abs(P.Z - P0.Z))); Vz = FMath::Max(Vz, float(FMath::Abs(V.Z))); Dh = FMath::Max(Dh, float(FVector::Dist2D(P, P0))); if (T > .03f) { const float L = Car->Chassis->SpringSum() / St; Lo = FMath::Min(Lo, L); Hi = FMath::Max(Hi, L); Miss += Car->WheelsOnGround() < 4; }
		if (T < 1.05f) return true; const bool B = Dz > 1 || Miss; Bad += B; WD = FMath::Max(WD, Dz); WV = FMath::Max(WV, Vz); UE_LOG(LogTemp, Display, TEXT("SA_CHK rest %d %s s%.0f 高度变化 %.2f cm 竖速 %.1f cm/s 平移 %.2f cm 载荷 %.2f~%.2f 静载 缺轮帧 %d 俯 %.1f 倾 %.1f%s"), N, N ? TEXT("重置") : TEXT("开局"), Route.S[Idx] / 100, Dz, Vz, Dh, Lo, Hi, Miss, Car->GetActorRotation().Pitch, Car->GetActorRotation().Roll, B ? TEXT(" 不合格") : TEXT(""));
		if (++N > 20) { UE_LOG(LogTemp, Display, TEXT("SA_CHK rest %s 共 %d 不合格 %d 最大高度变化 %.2f cm 最大竖速 %.1f cm/s"), *Car->Chassis->CarId, N, Bad, WD, WV); Done(); return true; }
		Safe = (N * Rn / 20 + 7) % Rn; ResetCar(); P0 = Car->GetActorLocation(); T = 0; Dz = Vz = Dh = 0; Miss = 0; Lo = Hi = 1; return true;
	}
	if (Kind == 2)
	{
		static TArray<FVector> At; static double Tw = -1; static int32 R0 = 0, Want = 0; Car->bAutoKeys = true;
		if (N < 0) { for (int32 I = 0; I < Rn && At.Num() < 6; I += Rn / 24) for (float A = 0; A < 360; A += 30) { bool b = false; for (float D = 4000; D < 60000 && !b; D += 2000) { const FVector Q = Route.Pos[I] + FRotator(0, A, 0).Vector() * D; FHitResult H; if (Water(Q) && Water(Q + FVector(900, 0, 0)) && !GetWorld()->LineTraceSingleByChannel(H, FVector(Q.X, Q.Y, 1500), FVector(Q.X, Q.Y, -100), ECC_Visibility)) { At.Add(FVector(Q.X, Q.Y, 800)); b = true; } } if (b) break; } UE_LOG(LogTemp, Display, TEXT("SA_CHK water 找到江面位置 %d"), At.Num()); N = 0; T = 0; if (!At.Num()) Done(); return true; }
		if (T < .5f) { if (N >= At.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_CHK water 共 %d 未重置 %d"), N, Bad); Done(); } Tw = -1; R0 = Resets; return true; }
		if (T < .5f + Dt * 1.5f) { Want = Safe; Car->bParked = false; Car->Chassis->Teleport(FTransform(FRotator(0, N * 70, 0), At[N]), N % 2 ? 1500 : 0); return true; }
		if (Tw < 0 && P.Z < 0) Tw = T; Hazard(Dt); if (Resets > R0 || T > 8) { const bool B = Resets == R0; Bad += B; UE_LOG(LogTemp, Display, TEXT("SA_CHK water %d 触水后 %.2f s 重置 %s 距最后安全点 %.0f m 四轮 %d 高差 %.1f cm"), N, T - Tw, B ? TEXT("没有") : TEXT("是"), FVector::Dist(Car->GetActorLocation(), Route.Pos[Want]) / 100, Car->WheelsOnGround(), Car->GetActorLocation().Z - Route.Pos[Idx].Z); ++N; T = 0; } return true;
	}
	if (Kind == 3)
	{
		// 场景 0 车尾贴墙，1 车尾贴车或街具，2 原地正常摆放；然后倒车打方向、前进掉头，中途回看并切换机位
		static int32 Sc = -1, Cnt[3] = {}, Fr[3] = {}, Bd[3] = {}, B0 = 0, F0 = 0; static bool bGo = false; Car->bAutoKeys = true; Car->bCamCheck = true; const ASACity* City = nullptr; if (TActorIterator<ASACity> C(GetWorld()); C) City = *C; constexpr float Dur = 5.f; static const int32 Pts = FParse::Param(FCommandLine::Get(), TEXT("SACamShot")) ? 4 : 24;
		if (bGo)
		{
			Car->bLookBack = T > 2.2f && T < 2.7f; const float K = int32(T * 3) % 4 == 0 ? 0 : N % 2 ? 1 : -1; Car->KeySteer = T < 2.5f ? K : -K; Car->KeyBrake = T > .4f && T < 2.7f; Car->KeyThrottle = T > 3.f; if (T > 1.4f && T < 1.4f + Dt * 1.1f) Car->NextCamera(); if (static const bool bSh = FApp::CanEverRender() && FParse::Param(FCommandLine::Get(), TEXT("SACamShot")); bSh) { static int32 Q = -1; const int32 Id = N * 100 + Sc * 10 + (T > 2.4f) + (T > 4.f); if (Q != Id && T > .8f) { Q = Id; FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/cam_%02d_%d_%d.png"), N, Sc, Id % 10), false, false); } } if (T > 3.6f && T < 3.6f + Dt * 1.1f) Car->NextCamera();
			if (T < Dur) return true; Fr[Sc] += Car->CamFrames - F0; Bd[Sc] += Car->CamBad - B0; ++Cnt[Sc]; bGo = false; Car->bLookBack = false;
		}
		while (true)
		{
			if (++Sc > 2 || N < 0) { Sc = 0; ++N; } if (N >= Pts) { for (int32 I = 0; I < 3; ++I) UE_LOG(LogTemp, Display, TEXT("SA_CHK cam %s 段 %d 帧 %d 违规 %d"), I == 0 ? TEXT("车尾贴墙") : I == 1 ? TEXT("车尾贴车或街具") : TEXT("路中"), Cnt[I], Fr[I], Bd[I]); UE_LOG(LogTemp, Display, TEXT("SA_CHK cam 总帧 %d 违规 %d 最近距车心 %.0f cm %s"), Car->CamFrames, Car->CamBad, Car->CamMin, *Car->CamWhy); Done(); return true; }
			const int32 I = (N * Rn / Pts + 11) % Rn; const FVector O = Route.Pos[I] + FVector(0, 0, 90); const float Half = Car->Vis->Spec().L * 50; FVector Dr = FVector::ZeroVector; float Ds = 1e9f; FTransform X;
			if (Sc < 2) for (float A = 0; A < 360; A += 10) { const FVector D = FRotator(0, Route.Dir(I).Rotation().Yaw + A, 0).Vector(); FHitResult H; float L = 1e9f; const bool bW = GetWorld()->LineTraceSingleByChannel(H, O, O + D * 1500, ECC_Camera, FCollisionQueryParams(NAME_None, false, Car)); if (Sc == 0) { if (bW && FMath::Abs(H.ImpactNormal.Z) < .4f) L = H.Distance; } else if (City) { const float F = City->Clear(O, O + D * 1500, 10); if (F < 1 && F * 1500 < (bW ? H.Distance : 1e9f)) L = F * 1500; } if (L < Ds) { Ds = L; Dr = D; } }
			if (Sc < 2) { if (Ds > 1500) continue; if (!Car->Settle(O + Dr * (Ds - Half - 25) - FVector(0, 0, 60), (-Dr).Rotation().Yaw, X)) continue; } else if (!Spot(I, X)) continue;
			Car->ResetTo(X); Car->CamMode = N % (ASACar::EyeOf(Car->Chassis->CarId) ? 4 : 3); Idx = I; B0 = Car->CamBad; F0 = Car->CamFrames; T = 0; bGo = true; return true;
		}
	}
	if (Kind == 5)
	{
		// 自动驻车（-SAAutoHold）：高空 8° 斜面上对照——不拉手刹会溜；停稳松踏板后自动拉住手刹不溜；踩油门或再踩刹车松开
		static int32 Ph = -1; static FTransform X0; APlayerController* PC = GetWorld()->GetFirstPlayerController(); auto& Cm = Car->Chassis->Cmd;
		auto Key = [&](ESAKey K, bool b) { if (PC) PC->InputKey(FInputKeyEventArgs::CreateSimulated(FSASettings::Get().K(K), b ? IE_Pressed : IE_Released, b ? 1.f : 0.f)); };
		auto Ck = [&](const TCHAR* W, bool b) { Bad += !b; UE_LOG(LogTemp, Display, TEXT("SA_CHK autohold %s %s（手刹 %d 自动 %d 车速 %.2f km/h 位移 %.2f cm 俯仰 %.1f 缺轮 %d）"), W, b ? TEXT("通过") : TEXT("失败"), Cm.bHand, Car->bAutoHold, Car->Kmh(), FVector::Dist(Car->GetActorLocation(), P0), Car->GetActorRotation().Pitch, 4 - Car->WheelsOnGround()); };
		if (Ph < 0)
		{
			Ph = 0; T = 0; Car->bAutoKeys = false; const FVector C0(0, 0, 60000); auto* A = GetWorld()->SpawnActor<AStaticMeshActor>(C0 - FVector(0, 0, 500), FRotator(8, 0, 0)); A->SetMobility(EComponentMobility::Movable); A->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"))); A->SetActorScale3D(FVector(4000, 4000, 10)); A->GetStaticMeshComponent()->SetCollisionProfileName(TEXT("BlockAll")); return true;
		}
		if (Ph == 0)
		{
			if (T < .5f) return true; const FVector C0(0, 0, 60000); if (!Car->Settle(C0, 0, X0)) { UE_LOG(LogTemp, Display, TEXT("SA_CHK autohold 斜面上放不下")); Done(); return true; }
			if (X0.GetRotation().GetForwardVector().Z > 0) Car->Settle(C0, 180, X0);   // 车头朝下坡
			Car->ResetTo(X0); Car->bParked = false; Car->bAutoKeys = true; P0 = Car->GetActorLocation(); T = 0; Ph = 1; return true;
		}
		if (Ph == 1) { if (T < 2.f) return true; const float D = float(FVector::Dist(Car->GetActorLocation(), P0)); Ck(TEXT("对照：不拉手刹斜坡上会溜车"), D > 20 && FMath::Abs(Car->GetActorRotation().Pitch) > 3); Car->bAutoKeys = false; Car->ResetTo(X0); Car->bParked = false; P0 = Car->GetActorLocation(); T = 0; Ph = 2; return true; }
		if (Ph == 2) { if (T < 3.f) return true; Ck(TEXT("松着踏板停稳后自动拉住手刹、3 s 不溜车"), Car->bAutoHold && Cm.bHand && FVector::Dist(Car->GetActorLocation(), P0) < 2 && FMath::Abs(Car->Kmh()) < .5f); Key(ESAKey::Throttle, true); T = 0; Ph = 3; return true; }
		if (Ph == 3) { if (T < 1.5f) return true; Ck(TEXT("踩油门自动松开并起步"), !Car->bAutoHold && Car->Kmh() > 5 && FVector::Dist(Car->GetActorLocation(), P0) > 50); Key(ESAKey::Throttle, false); Key(ESAKey::Brake, true); T = 0; Ph = 4; return true; }
		if (Ph == 4) { if (T < 5 && FMath::Abs(Car->Kmh()) > .5f) return true; Ck(TEXT("踩刹车停住"), FMath::Abs(Car->Kmh()) < .5f); Key(ESAKey::Brake, false); P0 = Car->GetActorLocation(); T = 0; Ph = 5; return true; }
		if (Ph == 5) { if (T < 2.5f) return true; Ck(TEXT("松开刹车后再次自动驻车、不溜车"), Car->bAutoHold && Cm.bHand && FVector::Dist(Car->GetActorLocation(), P0) < 2 && FMath::Abs(Car->Kmh()) < .5f); Key(ESAKey::Brake, true); T = 0; Ph = 6; return true; }
		if (Ph == 6) { if (T < .4f) return true; Ck(TEXT("再踩刹车松开自动驻车"), !Car->bAutoHold && !Cm.bHand); Key(ESAKey::Brake, false); T = 0; Ph = 7; return true; }
		if (Ph == 7) { if (T < 1.f) return true; Ck(TEXT("松开刹车后自动驻车恢复"), Car->bAutoHold && Cm.bHand); FSASettings::Get().bMenuOpen = true; P0 = Car->GetActorLocation(); T = 0; Ph = 8; return true; }
		if (Ph == 8) { if (T < .8f) return true; Ck(TEXT("打开菜单（暂停）期间自动驻车保持"), Car->bAutoHold && Cm.bHand && FVector::Dist(Car->GetActorLocation(), P0) < 2); FSASettings::Get().bMenuOpen = false; T = 0; Ph = 9; return true; }
		if (Ph == 9) { if (T < .8f) return true; Ck(TEXT("关菜单后驻车仍在、不溜车"), Car->bAutoHold && Cm.bHand && FVector::Dist(Car->GetActorLocation(), P0) < 2); UE_LOG(LogTemp, Display, TEXT("SA_CHK autohold 共 10 项 失败 %d"), Bad); Done(); return true; }
	}
	if (Kind == 6)
	{
		// 静止画面实测（-SAStill=目录 [-SACam=bridge|car] [-SAFrames=张] [-SATag=名] [-SACVars="名字=值;…"]）：固定机位，预热后连续截帧，离线量闪烁与颗粒
		static ACameraActor* Cam = nullptr; static FString Dir, Tag; static int32 Total = 30, Cap = 0; static double W0 = 0; static FVector VP = FVector::ZeroVector; static bool bBridge = true;
		if (N < 0)
		{
			N = 0; T = 0; W0 = FPlatformTime::Seconds(); FParse::Value(FCommandLine::Get(), TEXT("SAStill="), Dir); FParse::Value(FCommandLine::Get(), TEXT("SAFrames="), Total); Tag = TEXT("still"); FParse::Value(FCommandLine::Get(), TEXT("SATag="), Tag); if (!Dir.IsEmpty()) IFileManager::Get().MakeDirectory(*Dir, true);
			FString CamN = TEXT("bridge"); FParse::Value(FCommandLine::Get(), TEXT("SACam="), CamN); bBridge = CamN == TEXT("bridge");
			FString Cv; if (FParse::Value(FCommandLine::Get(), TEXT("SACVars="), Cv)) { TArray<FString> L; Cv.ParseIntoArray(L, TEXT(";"), true); for (const FString& X : L) { FString Kn, Vl; if (X.Split(TEXT("="), &Kn, &Vl)) { if (IConsoleVariable* Cv1 = IConsoleManager::Get().FindConsoleVariable(*Kn.TrimStartAndEnd())) { Cv1->Set(*Vl.TrimStartAndEnd(), ECVF_SetByCode); UE_LOG(LogTemp, Display, TEXT("SA_CHK still 设 %s = %s"), *Kn.TrimStartAndEnd(), *Vl.TrimStartAndEnd()); } else UE_LOG(LogTemp, Warning, TEXT("SA_CHK still 找不到 CVar %s"), *Kn); } } }
			auto Cvv = [](const TCHAR* Nm) { const IConsoleVariable* C = IConsoleManager::Get().FindConsoleVariable(Nm); return C ? C->GetString() : TEXT("?"); };
			UE_LOG(LogTemp, Display, TEXT("SA_CHK still 机位 %s 帧数 %d 目录 %s"), *CamN, Total, *Dir);
			UE_LOG(LogTemp, Display, TEXT("SA_CHK still 参数 AA=%s 百分比=%s 动态=%s 动态范围=%s~%s 预算=%s TSR历史=%s TSR闪烁=%s 细几何=%s 颗粒=%s 锐化=%s"), *Cvv(TEXT("r.AntiAliasingMethod")), *Cvv(TEXT("r.ScreenPercentage")), *Cvv(TEXT("r.DynamicRes.OperationMode")), *Cvv(TEXT("r.DynamicRes.MinScreenPercentage")), *Cvv(TEXT("r.DynamicRes.MaxScreenPercentage")), *Cvv(TEXT("r.DynamicRes.FrameTimeBudget")), *Cvv(TEXT("r.TSR.History.ScreenPercentage")), *Cvv(TEXT("r.TSR.ShadingRejection.Flickering")), *Cvv(TEXT("r.TSR.ThinGeometryDetection")), *Cvv(TEXT("r.FilmGrain")), *Cvv(TEXT("r.Tonemapper.Sharpen")));
			Car->bAutoKeys = true;
			if (bBridge && FApp::CanEverRender())
			{
				// 片头“大桥与对岸天际线”机位（SAAttract.cpp 的 bridge）中点：相机 (-9500, 2000, 7650) 看 (-42500, -47500, 7500)，55°
				VP = FVector(-9500, 2000, 7650); const FVector Look(-42500, -47500, 7500);
				Cam = GetWorld()->SpawnActor<ACameraActor>(); Cam->GetCameraComponent()->bConstrainAspectRatio = false; Cam->GetCameraComponent()->SetFieldOfView(55); Cam->SetActorLocationAndRotation(VP, (Look - VP).Rotation());
				if (APlayerController* PC = GetWorld()->GetFirstPlayerController()) { PC->SetViewTarget(Cam); if (PC->GetHUD()) PC->GetHUD()->bShowHUD = false; }
				if (TActorIterator<ASACity> It(GetWorld()); It) It->Focus(VP); IStreamingManager::Get().AddViewLocation(VP, 1.f, false, 14.f);
			}
			float Hh = -1.f; if (FParse::Value(FCommandLine::Get(), TEXT("SAHour="), Hh)) if (TActorIterator<ASACity> It(GetWorld()); It) It->SetHour(Hh);   // 验证雾时段用
			return true;
		}
		if (bBridge) { if (TActorIterator<ASACity> It(GetWorld()); It) It->Focus(VP); }
		static double Busy = 0; if (Cap == 0 && SAShadersBusy() && FPlatformTime::Seconds() - W0 < 110) { Busy = FPlatformTime::Seconds(); return true; }   // 编译完再等 8 秒才开拍
		if (FPlatformTime::Seconds() - FMath::Max(W0, Busy) < 8) return true;   // 着色器、贴图、TSR 历史与动态分辨率先稳定
		if (Cap >= Total) { if (FPlatformTime::Seconds() - W0 < 9) return true; UE_LOG(LogTemp, Display, TEXT("SA_CHK still 完成 共 %d 帧"), Cap); Done(); return true; }
		{ FDynamicResolutionStateInfos I; GEngine->GetDynamicResolutionCurrentStateInfos(I); const float F = I.ResolutionFractionApproximations[GDynamicPrimaryResolutionFraction];
		  float Hh = -1.f, FD = -1.f, FF = 0.f; if (TActorIterator<ASACity> It(GetWorld()); It) Hh = It->Hour; if (TActorIterator<AExponentialHeightFog> Fg(GetWorld()); Fg) { FD = Fg->GetComponent()->FogDensity; FF = Fg->GetComponent()->FogHeightFalloff; }
		  UE_LOG(LogTemp, Display, TEXT("SA_CHK still 帧 %02d 内部分辨率 %.1f%% 动态 %d 时刻 %.2f 雾密度 %.5f 雾衰减 %.3f"), Cap, F * 100.f, I.Status == EDynamicResolutionStatus::Enabled ? 1 : 0, Hh, FD, FF); }
		FScreenshotRequest::RequestScreenshot(Dir / FString::Printf(TEXT("%s_%03d.png"), *Tag, Cap), false, false); ++Cap; T = 0;
		return true;
	}
	// 4：无输入。真实按键通道（不是虚拟键），松开手刹后静置 5 s，再点一下左键
	{
		static float Mt = 0, S0 = 0, Dev = 0; static int32 Ph = 0; APlayerController* PC = GetWorld()->GetFirstPlayerController(); const auto& D = Car->Chassis->Drv; auto Key = [&](bool b) { if (PC) PC->InputKey(FInputKeyEventArgs::CreateSimulated(FSASettings::Get().K(ESAKey::Left), b ? IE_Pressed : IE_Released, b ? 1.f : 0.f)); };
		const FVector C0(0, 0, 60000); if (N < 0) { N = 0; T = 0; auto* A = GetWorld()->SpawnActor<AStaticMeshActor>(C0 - FVector(0, 0, 500), FRotator::ZeroRotator); A->SetMobility(EComponentMobility::Movable); A->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"))); A->SetActorScale3D(FVector(4000, 4000, 10)); A->GetStaticMeshComponent()->SetCollisionProfileName(TEXT("BlockAll")); return true; }
		if (Ph == 0) { if (T < .2f) return true; FTransform X; const bool b = Car->Settle(C0, 0, X); UE_LOG(LogTemp, Display, TEXT("SA_CHK idle 贴地 %d z %.2f"), b, X.GetLocation().Z - C0.Z); Car->bAutoKeys = false; Car->ResetTo(X); Car->bParked = false; P0 = X.GetLocation(); Ph = 1; T = 0; Mt = 0; return true; }
		if (Ph == 1) { Mt = FMath::Max(Mt, float(FMath::Abs(D.steer) + D.throttle + D.brake)); if (T < 5) return true; UE_LOG(LogTemp, Display, TEXT("SA_CHK idle %s 静置 5 s 油门刹车转角最大和 %.6f 位移 %.3f cm 速度 %.3f cm/s"), *Car->Chassis->CarId, Mt, FVector::Dist(P, P0), V.Size()); Key(true); Ph = 2; T = 0; return true; }
		if (Ph == 2) { if (T < .15f) return true; Key(false); Ph = 3; T = 0; return true; }
		if (Ph == 3) { if (T < .02f) { S0 = D.steer; Dev = 0; return true; } if (T > .2f) Dev = FMath::Max(Dev, FMath::Abs(float(D.steer))); if (T < 4) return true; UE_LOG(LogTemp, Display, TEXT("SA_CHK idle 点左键 0.15 s 后转角 %.3f° 松手 0.2 s 后最大残留 %.6f° 油门 %.3f 刹车 %.3f 位移 %.3f cm"), S0 * 57.2958f, Dev * 57.2958f, D.throttle, D.brake, FVector::Dist(P, P0)); Ph = 4; T = 0; return true; }
		// 改键、菜单屏蔽、写回设置、车库换车
		static int32 St2 = -1; static float Ms = 0; auto& S = FSASettings::Get(); auto Any = [&](const FKey& K, bool b) { if (PC) PC->InputKey(FInputKeyEventArgs::CreateSimulated(K, b ? IE_Pressed : IE_Released, b ? 1.f : 0.f)); }; auto Ck = [&](const TCHAR* W, bool b) { Bad += !b; UE_LOG(LogTemp, Display, TEXT("SA_CHK set %s %s"), W, b ? TEXT("对") : TEXT("错")); }; auto To = [&](int32 I) { St2 = I; T = 0; };
		if (St2 < 0) { S.Key[int32(ESAKey::Throttle)] = EKeys::I; S.Key[int32(ESAKey::Camera)] = EKeys::K; S.SteerSpeed = 1.5f; S.bTcs = S.bAbs = false; ++S.Rev; To(0); return true; }
		if (T < .3f) return true;
		switch (St2)
		{
		case 0: { const sa::DriverInput D0; Ck(TEXT("转向速度按默认值乘 1.5"), FMath::IsNearlyEqual(D.speedScale, D0.speedScale * 1.5, 1e-6)); ++S.Rev; Any(EKeys::W, true); To(1); break; }
		case 1: { const sa::DriverInput D0; Ck(TEXT("再次应用不累乘"), FMath::IsNearlyEqual(D.speedScale, D0.speedScale * 1.5, 1e-6)); Ck(TEXT("改键后旧油门键无效"), D.throttle == 0); Any(EKeys::W, false); Any(EKeys::I, true); To(2); break; }
		case 2: Ck(TEXT("新油门键有效"), D.throttle > .9); S.bMenuOpen = true; To(3); break;
		case 3: Ck(TEXT("菜单打开时踏板为 0（键仍按着）"), D.throttle == 0 && D.brake == 0); S.bMenuOpen = false; Any(EKeys::I, false); Any(EKeys::K, true); To(4); break;
		case 4: Ck(TEXT("新视角键有效"), Car->CamMode == 1); Any(EKeys::K, false); Any(EKeys::C, true); Any(EKeys::T, true); Any(EKeys::V, true); Any(EKeys::Y, true); Any(EKeys::Z, true); To(5); break;
		case 5: Ck(TEXT("旧视角键无效"), Car->CamMode == 1); Ck(TEXT("T/V/Y/Z 写回设置并作用到车"), S.bTcs && M.tcs && S.bAbs && M.abs && !S.bAuto && !M.autoGear && S.Assist == 0 && M.mode == sa::Mode::Stable); for (const FKey& K : { EKeys::C, EKeys::T, EKeys::V, EKeys::Y, EKeys::Z }) Any(K, false); ResetCar(); OpenGarage(); To(6); break;
		case 6: Ck(TEXT("OpenGarage 打开车库"), Car->bGarage); Car->SetModel(Car->GetModel() + 5); P0 = Car->GetActorLocation(); Ms = 0; To(7); break;
		case 7: Ms = FMath::Max(Ms, float(FMath::Abs(P.Z - P0.Z))); if (T < 1.3f) return true; UE_LOG(LogTemp, Display, TEXT("SA_CHK set 换成 %s 后 1 s 高度变化 %.2f cm 四轮 %d"), *Car->Chassis->CarId, Ms, Car->WheelsOnGround()); Ck(TEXT("换车贴地"), Ms < 1 && Car->WheelsOnGround() == 4); ResetCar(); To(8); break;
		default: Ck(TEXT("重置会退出车库"), !Car->bGarage && Car->WheelsOnGround() == 4 && Car->bParked); UE_LOG(LogTemp, Display, TEXT("SA_CHK set 错误 %d 项"), Bad); Done(); }
		return true;
	}
}

/** 引擎内验收：-SATest 在高空测试台上依次跑直线、点按漂移、擦墙、正撞、追尾、贴身驶过，逐项输出 SA_TEST。-SATest=名称 只跑一项。 */
bool ASAGameMode::DriveTest(float Dt)
{
	static int32 St = -1; static float T = 0; static FString Only; static AStaticMeshActor* Wall = nullptr; static ASATraffic* Rig = nullptr; static TArray<FString> Q; static float V0 = 0, Mx = 0, Mn = 1e9f, Mark = 0, KClock = 0, Duty = .6f, Acc = 0, Ok = 0, Best = 0, HoldT = 0, Tk = 0; static bool bIn = false; static int32 Keys = 0, Shot = 0; static FVector P0, Pv0; static TArray<TPair<float, float>> Hist; const float Z0 = 60000;
	if (St == -2) return false; if (St == -1) { if (!FParse::Value(FCommandLine::Get(), TEXT("SATest="), Only) && !FParse::Param(FCommandLine::Get(), TEXT("SATest"))) { St = -2; return false; } }
	auto Box = [&](const FVector& P, const FRotator& R, const FVector& Sz) { FActorSpawnParameters Pm; Pm.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; auto* A = GetWorld()->SpawnActor<AStaticMeshActor>(P, R, Pm); A->SetMobility(EComponentMobility::Movable); A->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"))); A->SetActorScale3D(Sz / 100); A->GetStaticMeshComponent()->SetCollisionProfileName(TEXT("BlockAll")); return A; };
	const FVector C0(0, 0, Z0); USAChassis* Ch = Car->Chassis; const float V = Car->GetVelocity().Size() * .036f; T += Dt;
	auto Next = [&] { ++St; T = 0; Mx = Mark = Ok = Best = Acc = Tk = 0; Mn = 1e9f; bIn = false; Keys = 0; Shot = 0; Hist.Reset(); Car->KeySteer = Car->KeyThrottle = Car->KeyBrake = 0; Car->bKeyHand = false; if (Wall) { Wall->Destroy(); Wall = nullptr; } if (Rig && Rig->bActive) Rig->Sleep(); Car->WallHits = Car->CarHits = 0; };
	bool bWait = false; static bool bReady = false; if (!bReady && FApp::CanEverRender()) { static const double R0 = FPlatformTime::Seconds(); WarmAt = -1; if (FPlatformTime::Seconds() - R0 < 12) { T = 0; Car->ResetTo(FTransform(C0)); bWait = true; } else bReady = true; }   // 等着色器与贴图就绪
	if (FApp::CanEverRender())   // 近景相机：正撞拍车头，追尾拍两车之间，擦墙拍受损侧
	{
		WarmAt = -1; static ACameraActor* Cm = nullptr; if (!Cm) { Cm = GetWorld()->SpawnActor<ACameraActor>(); Cm->GetCameraComponent()->bConstrainAspectRatio = false; Cm->GetCameraComponent()->SetFieldOfView(48); if (auto* PC = GetWorld()->GetFirstPlayerController()) { PC->SetViewTarget(Cm); if (PC->GetHUD()) PC->GetHUD()->bShowHUD = false; } }
		const FTransform X = Ch->GetComponentTransform(); const FString K = Q.IsValidIndex(St) ? Q[St] : FString(); const FVector Of = K == TEXT("drift") ? FVector(-620, -420, 260) : K == TEXT("scrape") ? FVector(330, 420, 190) : FVector(330, -430, 210), At = X.TransformPosition(K == TEXT("drift") ? FVector(0, 0, 50) : FVector(110, 0, 50)); const FVector Ps = X.TransformPosition(Of); Cm->SetActorLocationAndRotation(Ps, (At - Ps).Rotation());
	}
	if (bWait) return true;
	auto Snap = [&](const TCHAR* N) { if (Shot++ == 0 && FApp::CanEverRender()) FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/test_%s_%s.png"), *Ch->CarId, N), false, false); if (Shot == 1) for (const FSADent& D : Ch->Dents) UE_LOG(LogTemp, Display, TEXT("SA_DENT %s 点 %.0f %.0f %.0f 向 %.0f %.0f %.0f 径 %.0f"), N, D.P.X, D.P.Y, D.P.Z, D.D.X, D.D.Y, D.D.Z, D.R); };
	if (St == -1) { Q = { TEXT("line"), TEXT("drift"), TEXT("scrape"), TEXT("front"), TEXT("rear"), TEXT("pass") }; if (!Only.IsEmpty()) { TArray<FString> W; Only.ParseIntoArray(W, TEXT("+")); Q = W; } Box(C0 - FVector(0, 0, 500), FRotator::ZeroRotator, FVector(400000, 400000, 1000)); Car->bAutoKeys = true; Rig = GetWorld()->SpawnActor<ASATraffic>(); Next(); }
	if (St >= Q.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_TEST 完成")); FPlatformMisc::RequestExit(false); St = 1000; return true; } const FString N = Q[St]; static int32 Begun = -1; const bool b0 = Begun != St; Begun = St; const float Half = FSACarSpec::All()[Car->GetModel()].L * 50, HalfW = FSACarSpec::All()[Car->GetModel()].W * 50; const FTransform Go(FRotator::ZeroRotator, C0);
	Car->Sim().tcs = N != TEXT("drift");   // 漂移项按关掉 TCS 测
	if (N == TEXT("line"))
	{
		if (b0) Car->ResetTo(Go); if (T > .8f && !bIn) { Car->KeyThrottle = 1; if (Mark == 0) Mark = T; if (V > 100) { V0 = T - Mark; bIn = true; P0 = Car->GetActorLocation(); Car->KeyThrottle = 0; Car->KeyBrake = 1; } } if (bIn && V < 2) { UE_LOG(LogTemp, Display, TEXT("SA_TEST line %s 0-100 %.2f s 刹停 %.1f m 侧移 %.2f m"), *Ch->CarId, V0, FVector::Dist2D(P0, Car->GetActorLocation()) / 100, Car->GetActorLocation().Y / 100); Next(); } else if (T > 30) { UE_LOG(LogTemp, Display, TEXT("SA_TEST line 超时 %.0f km/h"), V); Next(); }
	}
	else if (N == TEXT("drift"))
	{
		// 只有 0/1 按键、10 Hz、约 150 ms 反应延迟。驾驶员与 stage3/physics_test 共用 SADriftDriver.h，逐个试半径与目标侧偏，任一组合连续 10 s 即止
		static sa::DriftDriver Dd; static int32 Cb = 0; static float Tr = 0, BestAll = 0, Info[5] = {}, On = 0, In = 0, Held = 0; static int32 Again = 0;   // On/In：漂移中油门键按住的时长与总时长，≥0.9 不算点按，单独记在 Held
		static TArray<float> Rs; if (!Rs.Num()) { float X = 0; if (FParse::Value(FCommandLine::Get(), TEXT("SARad="), X)) Rs = { X }; else Rs = { 24, 28, 20, 34, 16, 40 }; } const double R = Rs[Cb / 2 % Rs.Num()];
		static FSADriftScore Sc; static float ScT = 0, ScA = 0; if (b0 || Again) { Sc.Reset(); Sc.Hits = Car->WallHits + Car->CarHits; ScT = ScA = 0; } Sc.Tick(*Car, Dt); if (Sc.Angle > 0) { ScT += Dt; ScA += Dt * float(Car->GetVelocity().Size()) * .036f; }
		if (b0) { Cb = 0; BestAll = Held = 0; Again = 1; } if (Again) { Again = 0; Dd = sa::DriftDriver(); Dd.R = Rs[Cb / 2 % Rs.Num()]; Dd.betaT = Cb % 2 ? 28 : 24; Dd.style(Cb / (Rs.Num() * 2)); Car->ResetTo(Go); Car->bParked = Ch->Cmd.bHand = false; Ch->Teleport(Go, Dd.startSpeed(Car->Sim()) * 100); Tr = 0; On = In = 0; Ok = Best = Mx = 0; Mn = 1e9f; Keys = 0; Car->KeySteer = Car->KeyThrottle = 0; Car->bKeyHand = false; return true; }
		const auto& M = Car->Sim(); Tr += Dt; const double Pk = Dd.keyS; Dd.update(Dt, M, Ch->Drv); if (Dd.keyS != Pk && Dd.keyS != 0) ++Keys; Car->KeySteer = Dd.keyS; Car->KeyThrottle = Dd.keyT; Car->bKeyHand = Dd.hand;
		const float Be = -float(M.beta) * 57.3f; if (Tr > 3) { if (Be > 10 && Be < 50 && V > 14) { Ok += Dt; In += Dt; On += Dd.keyT * Dt; Best = FMath::Max(Best, Ok); Mx = FMath::Max(Mx, Be); Mn = FMath::Min(Mn, Be); } else Ok = 0; } if (Tr > 7 && Be > 18) Snap(TEXT("drift"));
		if (Tr > 22) { UE_LOG(LogTemp, Display, TEXT("SA_DRIFTSCORE %s 时长 %.1f s 得分 %.0f 平均车速 %.0f"), *Ch->CarId, ScT, Sc.Live + Sc.Total, ScA / FMath::Max(ScT, .1f)); const float Du = In > 0 ? On / In : 0; if (Du >= .9f) Held = FMath::Max(Held, Best); else if (Best > BestAll) { BestAll = Best; Info[4] = Du; Info[0] = R; Info[1] = Mn; Info[2] = Mx; Info[3] = Keys; } if (BestAll < 10 && ++Cb < Rs.Num() * 4) Again = 1; else { UE_LOG(LogTemp, Display, TEXT("SA_TEST drift %s 半径 %.0f 连续 %.1f s 侧偏 %.0f~%.0f° 转向点按 %.0f 次 油门占空 %.2f 试了 %d 组（油门几乎不松的组最长 %.1f s，不计）"), *Ch->CarId, Info[0], BestAll, Info[1], Info[2], Info[3], Info[4], FMath::Min(Cb + 1, Rs.Num() * 4), Held); Next(); } }
	}
	else if (N == TEXT("hand"))   // 手刹入漂：直线→按方向→拉手刹→松开后一直按住方向与油门；手刹时长、车速各走一遍。后四项松手刹 0.1 s 后松油 0.25 s 再踩，看后轮多久重新空转
	{
		static int32 Hc = 0, Ga = 0, Gb = 0; static float Ht = 0, Pk = 0, Rt = 0, Af = 0, Re = -1, Pd = 1, S1 = 0, S3 = 0; static bool bNew = true; if (b0) { Hc = 0; bNew = true; } const float Hold = (Hc & 1) ? .8f : .4f, V1 = (Hc & 2) ? 80 : 60, Of = .65f + Hold, On = Of + .25f; const bool bLift = Hc >= 4;
		if (bNew) { bNew = false; Ht = Pk = Rt = Af = 0; Re = -1; Pd = 1; Ga = Gb = 0; Car->ResetTo(Go); Car->bParked = Ch->Cmd.bHand = false; Ch->Teleport(Go, V1 / .036f); Car->KeySteer = Car->KeyThrottle = 0; Car->bKeyHand = false; return true; }
		Ch->Sim.tcs = false; const auto& M = Car->Sim(); Ht += Dt; Car->KeySteer = Ht > .3f ? -1 : 0; Car->bKeyHand = Ht > .55f && Ht < .55f + Hold; Car->KeyThrottle = Ht > .55f && !(bLift && Ht > Of && Ht < On); const float A = float(M.rearDir) * 57.3f; Pk = FMath::Max(Pk, A); if (Ht > .55f) Rt = FMath::Max(Rt, float(Ch->Drv.steer) * 57.3f); if (Ht < 1.05f + Hold) Af = A;
		if (Ht < Of) Ga = M.gear; else if (Ht < On + .5f) Gb = FMath::Max(Gb, M.gear); if (Ht > .55f + (bLift ? On - .55f : 0) + .3f) Pd = FMath::Min(Pd, float(Ch->Drv.throttle));
		const float Sl = float(M.w[2].slipX + M.w[3].slipX) / 2; if (Ht < On + .1f) S1 = Sl; if (Ht < On + .3f) S3 = Sl;
		if (bLift && Ht > On && Re < 0 && (M.w[2].slipX + M.w[3].slipX) / 2 > FMath::Max(1., FMath::Max(M.vx, 3.) * FMath::Tan(FMath::Min(FMath::Abs(M.rearDir), 1.)) * .5)) Re = Ht - On;
		if (Ht > 3.5f + Hold) { UE_LOG(LogTemp, Display, TEXT("SA_TEST hand %s 手刹%.1fs %.0f km/h%s 按住左时前轮往右最多 %.1f° 松手刹半秒后滑移角 %.0f° 最大滑移角 %.0f° 挡位 %d→%d 按住加速时踏板最浅 %.2f%s"), *Ch->CarId, Hold, V1, bLift ? TEXT(" 松油再踩") : TEXT(""), Rt, Af, Pk, Ga, Gb, Pd, bLift ? *FString::Printf(TEXT(" 再踩后 %.2f s 打滑 0.1/0.3 s 时空转 %.1f/%.1f m/s TCS%d"), Re, S1, S3, M.tcs) : TEXT("")); bNew = true; if (++Hc >= 8) Next(); }
	}
	else if (N == TEXT("scrape"))
	{
		if (b0) { Wall = Box(C0 + FVector(4000, 600, 50), FRotator::ZeroRotator, FVector(12000, 40, 100)); Car->ResetTo(Go); Car->bParked = Ch->Cmd.bHand = false; Ch->Teleport(FTransform(FRotator(0, 15, 0), C0 + FVector(0, 0, 3)), 2222); V0 = 80; Car->KeyThrottle = 0; } Mx = FMath::Max(Mx, FMath::Abs(float(Car->GetActorRotation().Roll))); if (FApp::CanEverRender() && T > 1.35f && Wall) Wall->SetActorLocation(FVector(0, 0, -90000)); if (T > 1.5f) Snap(TEXT("scrape")); if (T > 2.2f) { UE_LOG(LogTemp, Display, TEXT("SA_TEST scrape %s 80→%.1f km/h 损失 %.0f%% 最大侧倾 %.1f° 离墙 %.2f m 接触 %d 凹陷 %d"), *Ch->CarId, V, (1 - V / 80) * 100, Mx, (580 - Car->GetActorLocation().Y) / 100, Car->WallHits, Ch->Dents.Num()); Next(); }
	}
	else if (N == TEXT("front"))
	{
		if (b0) { Wall = Box(C0 + FVector(1200, 0, 100), FRotator::ZeroRotator, FVector(100, 1600, 200)); Car->ResetTo(Go); Car->bParked = Ch->Cmd.bHand = false; Ch->Teleport(Go, 1389); } if (Car->WallHits && Mark == 0) Mark = T; if (Mark > 0) Mn = FMath::Min(Mn, float(Car->Sim().vx)); if (FApp::CanEverRender() && Mark > 0 && T > Mark + .5f && Wall) Wall->SetActorLocation(FVector(0, 0, -90000)); if (Mark > 0 && T > Mark + .8f) Snap(TEXT("front")); if (T > 3) { float D = 0; for (const auto& X : Ch->Dents) D = FMath::Max(D, float(X.D.Size())); UE_LOG(LogTemp, Display, TEXT("SA_TEST front %s 50 km/h 溃缩 %.1f cm 回弹 %.1f km/h (%.0f%%) 凹陷 %d 吸能 %.0f kJ 初始动能 %.0f kJ 车头距墙 %.0f cm"), *Ch->CarId, D, -FMath::Min(Mn, 0.f) * 3.6f, -FMath::Min(Mn, 0.f) / 13.89f * 100, Ch->Dents.Num(), Ch->Absorbed / 1000, .5 * Ch->Sim.s.mass * 13.89 * 13.89 / 1000, 1150 - Car->GetActorLocation().X - Half); Next(); }
	}
	else if (N == TEXT("rear"))
	{
		if (b0) { Car->ResetTo(Go); Car->bParked = Ch->Cmd.bHand = false; Ch->Teleport(Go, 1389); UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("/Game/Cars/Meshes/T_car_%s.T_car_%s"), *Ch->CarId, *Ch->CarId)); Rig->Wake(Ch->CarId, M, FTransform(C0 + FVector(1400, 0, 0)), 0, { 1, 1, 1, 0 }, false); Rig->Follow(C0 + FVector(5000, 0, 0), 0); } if (Car->CarHits && Mark == 0) { Mark = T; } if (Mark > 0 && !bIn && T > Mark + .06f) { bIn = true; const float A = Car->GetVelocity().X / 100, B = Rig->GetVelocity().X / 100; UE_LOG(LogTemp, Display, TEXT("SA_TEST rear %s 撞后 自车 %.1f 前车 %.1f m/s 动量误差 %.1f%% 动能比 %.2f"), *Ch->CarId, A, B, ((A + B) / 13.89f - 1) * 100, (A * A + B * B) / (13.89f * 13.89f)); } if (Mark > 0 && T > Mark + .5f) Snap(TEXT("rear")); if (T > 3.5f) { if (!bIn) UE_LOG(LogTemp, Display, TEXT("SA_TEST rear 未接触")); Next(); }
	}
	else if (N == TEXT("bus"))   // 公交与普通车同样的撞法：追尾停着的、撞侧面、对撞；普通车用桑塔纳对照
	{
		static int32 Bc = 0; static float Bt = 0, Up = 0, Tl = 0, Hz = 0; static bool bNew = true; if (b0) { Bc = 0; bNew = true; } const bool bBus = Bc & 1; const int32 Way = Bc / 2; const float L = bBus ? 542 : 227, W = bBus ? 132 : 85;
		if (bNew)
		{
			bNew = false; Bt = Up = Tl = Hz = 0; if (Rig->bActive) Rig->Sleep(); Car->ResetTo(Go); Car->bParked = Ch->Cmd.bHand = false; Ch->Teleport(Go, 1389); const FString M = bBus ? TEXT("/Game/City/Meshes/T_car4_d.T_car4_d") : TEXT("/Game/Cars/Meshes/T_car_santana.T_car_santana");
			Rig->Wake(bBus ? TEXT("bus") : TEXT("santana"), LoadObject<UStaticMesh>(nullptr, *M), FTransform(FRotator(0, Way == 1 ? 90 : Way == 2 ? 180 : 0, 0), C0 + FVector(1200 + (Way == 1 ? W : L), 0, 0)), Way == 2 ? 833 : 0, bBus ? TArray<float>{ 1, 1, 1 } : TArray<float>{ 1, 1, 1, 0 }, false); Rig->Follow(Way == 2 ? C0 - FVector(90000, 0, 0) : Rig->GetActorLocation() + Rig->GetActorForwardVector() * 1000, Way == 2 ? 833 : 0); return true;
		}
		Bt += Dt; const FRotator Ra = Car->GetActorRotation(), Rb = Rig->GetActorRotation(); Up = FMath::Max(Up, float(Car->GetActorLocation().Z - C0.Z)); Tl = FMath::Max(Tl, FMath::Max(FMath::Abs(float(Ra.Pitch)), FMath::Abs(float(Ra.Roll)))); Hz = FMath::Max(Hz, FMath::Max(FMath::Abs(float(Rb.Pitch)), FMath::Abs(float(Rb.Roll))));
		if (FApp::CanEverRender())   // 站在被撞的一侧看整辆车：先带自车拍，再藏起自车拍凹陷
		{
			static ACameraActor* Cm = nullptr; static int32 Sn = 0; if (!Cm) { Cm = GetWorld()->SpawnActor<ACameraActor>(); Cm->GetCameraComponent()->bConstrainAspectRatio = false; Cm->GetCameraComponent()->SetFieldOfView(50); } if (Bt < .1f) { Sn = 0; Car->SetActorHiddenInGame(false); }
			const FVector Lo = Rig->GetActorLocation() + FVector(-L * (Way == 1 ? .1f : .5f), 0, 130), Ey = Lo + (bBus ? FVector(-1000, -750, 260) : FVector(-560, -420, 170)); Cm->SetActorLocationAndRotation(Ey, (Lo - Ey).Rotation()); if (auto* PC = GetWorld()->GetFirstPlayerController()) PC->SetViewTarget(Cm); if (Bt > 3) Car->SetActorHiddenInGame(true);
			if (Sn < 2 && Bt > (Sn ? 3.6f : 2.6f)) { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/test_%s_%s%d_%d.png"), *Ch->CarId, bBus ? TEXT("bus") : TEXT("npc"), Way, Sn), false, false); ++Sn; }
		}
		if (Bt > 4) { UE_LOG(LogTemp, Display, TEXT("SA_TEST bus %s %s 接触 %d 被撞标记 %d 自车抬升 %.0f cm 倾角 %.0f° 吸能 %.0f kJ 凹陷 %d | 对方倾角 %.0f° 吸能 %.0f kJ 凹陷 %d 4 秒后车速 %.1f 移动 %.1f m"), bBus ? TEXT("公交") : TEXT("普通车"), Way == 0 ? TEXT("追尾") : Way == 1 ? TEXT("撞侧面") : TEXT("对撞"), Car->CarHits, Rig->bHit, Up, Tl, Ch->Absorbed / 1000, Ch->Dents.Num(), Hz, Rig->Chassis->Absorbed / 1000, Rig->Chassis->Dents.Num(), Rig->GetVelocity().Size() / 100, FVector::Dist2D(Rig->GetActorLocation(), C0) / 100); bNew = true; Car->CarHits = 0; if (++Bc >= 6) Next(); }
	}
	else if (N == TEXT("pass"))
	{
		if (b0) { Wall = Box(C0 + FVector(3000, HalfW + 10 + 20, 60), FRotator::ZeroRotator, FVector(4000, 40, 120)); Car->ResetTo(Go); Car->bParked = Ch->Cmd.bHand = false; Ch->Teleport(Go, 1667); } if (T > 3.2f) { UE_LOG(LogTemp, Display, TEXT("SA_TEST pass %s 间距 10 cm 接触 %d 侧移 %.1f cm"), *Ch->CarId, Car->WallHits, Car->GetActorLocation().Y); Next(); }
	}
	else Next(); return true;
}

/** 固定机位截图：-SACams=机位文件；每行 名称 x y z 目标x y z 视角（局部米制坐标）。每机位预热后截图并记录帧时间。 */
bool ASAGameMode::Cams()
{
	static FString File; if (CamAt == -1 && !FParse::Value(FCommandLine::Get(), TEXT("SACams="), File)) { CamAt = -2; } if (CamAt == -2) return false;
	static TArray<FString> Nm; if (CamAt == -1)
	{
		TArray<FString> L; FFileHelper::LoadFileToStringArray(L, *File); for (const FString& X : L) { TArray<FString> W; X.ParseIntoArrayWS(W); if (W.Num() < 8) continue; Nm.Add(W[0]); TArray<float> V; for (int32 I = 1; I < 8; ++I) V.Add(FCString::Atof(*W[I])); CamList.Add(V); }
		CamA = GetWorld()->SpawnActor<ACameraActor>(); CamA->GetCameraComponent()->bConstrainAspectRatio = false; if (auto* PC = GetWorld()->GetFirstPlayerController()) { PC->SetViewTarget(CamA); if (PC->GetHUD()) PC->GetHUD()->bShowHUD = false; } CamAt = 0; CamF = 0;
	}
	if (CamAt >= CamList.Num()) { FPlatformMisc::RequestExit(false); return true; }
	const TArray<float>& C = CamList[CamAt]; FVector A(C[0] * 100, -C[1] * 100, C[2] * 100), B(C[3] * 100, -C[4] * 100, C[5] * 100);
	float Tq = 0, Hq = -1; if (TActorIterator<ASACity> It(GetWorld()); It)   // -SATrain=秒：列车定在进站停车前几秒（负数为停站中），机位按车头坐标给；-SAHour=时刻
	{
		if (FParse::Value(FCommandLine::Get(), TEXT("SAHour="), Hq)) It->SetHour(Hq);
		if (FParse::Value(FCommandLine::Get(), TEXT("SATrain="), Tq)) { It->TrainCue(Tq); const FTransform X = It->TrainHead(); A = X.TransformPosition(A); B = X.TransformPosition(B); }
	}
	 CamA->SetActorLocationAndRotation(A, (B - A).Rotation()); CamA->GetCameraComponent()->SetFieldOfView(C[6]);
	const int32 Warm = CamAt == 0 ? 160 : 70; ++CamF; if (CamF == Warm - 30) CamT = FPlatformTime::Seconds();
	if (CamF == Warm) { UE_LOG(LogTemp, Display, TEXT("SA_CAM %s 帧时间 %.1f ms"), *Nm[CamAt], (FPlatformTime::Seconds() - CamT) / 30 * 1000); const TCHAR* K = TimeMode == 2 ? TEXT("night") : TimeMode == 1 ? TEXT("dusk") : TEXT("day"); FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/cam_%s_%s.png"), K, *Nm[CamAt]), false, false); }
	if (CamF > Warm + 3) { ++CamAt; CamF = 0; }
	return true;
}

/** 车库（G）：就地停车，上下选部位、左右换件、X 分解、A/D 转视角、W/S 远近。配置存到 Saved/garage.txt。 */
void ASAGameMode::Garage()
{
	APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC || AutoLaps > 0 || FSASettings::Get().bMenuOpen) return; auto Hit = [PC](FKey K) { return PC->WasInputKeyJustPressed(K); };
	if (Hit(EKeys::G) || (Car->bGarage && Hit(EKeys::Escape))) SetGarage(!Car->bGarage); if (!Car->bGarage) return;
	const int32 Rows = Slot_Num; if (Hit(EKeys::Up)) GarRow = (GarRow + Rows - 1) % Rows; if (Hit(EKeys::Down)) GarRow = (GarRow + 1) % Rows;
	const int32 D = int32(Hit(EKeys::Right) || Hit(EKeys::Enter)) - int32(Hit(EKeys::Left)); if (D) Car->Vis->SetSlot(GarRow, Car->Vis->Kit[GarRow] + D);
	if (Hit(EKeys::X)) Car->Vis->bExplode = !Car->Vis->bExplode; if (Hit(EKeys::O)) Car->Vis->bOpen = !Car->Vis->bOpen; const float Dt = GetWorld()->GetDeltaSeconds(); Car->GarYaw += Dt * 75.f * (PC->IsInputKeyDown(EKeys::A) - PC->IsInputKeyDown(EKeys::D)); Car->GarDist = FMath::Clamp(Car->GarDist + Dt * 320.f * (PC->IsInputKeyDown(EKeys::S) - PC->IsInputKeyDown(EKeys::W)), 330.f, 900.f);
}

/** 车辆棚拍：-SACarShots=文件，每行 名称 车型 方位角 俯仰 距离 视角 分解(0/1) HUD(0/1) [配置逗号串]。 */
bool ASAGameMode::CarShots()
{
	static TArray<FString> L; static int32 At = -1, F = 0; if (At == -2) return false;
	if (At == -1) { FString P; if (!FParse::Value(FCommandLine::Get(), TEXT("SACarShots="), P) || !FFileHelper::LoadFileToStringArray(L, *P)) { At = -2; return false; } At = 0; WarmAt = -1; Car->bFreeCam = true; Car->SetGarage(true); }
	while (At < L.Num() && L[At].TrimStartAndEnd().IsEmpty()) ++At; if (At >= L.Num()) { FPlatformMisc::RequestExit(false); return true; }
	TArray<FString> W; L[At].ParseIntoArrayWS(W); auto Fl = [&](int32 I) { return FCString::Atof(*W[I]); };
	if (F == 0)
	{
		TArray<int32> K; if (W.Num() > 8) { TArray<FString> Q; W[8].ParseIntoArray(Q, TEXT(",")); for (const FString& X : Q) K.Add(FCString::Atoi(*X)); } Car->Vis->Kit.Reset(); const int32 I = FSACarSpec::Find(W[1]); if (I < 0) { ++At; return true; } Car->Kits.FindOrAdd(W[1]) = K; Car->SetModel(I);
		Car->GarYaw = Fl(2); Car->bGarHud = Fl(7) > 0; Car->GarPitch = Fl(3); Car->GarDist = Fl(4); Car->Vis->bExplode = Fl(6) == 1.f; Car->Vis->bOpen = Fl(6) == 2.f; if (auto* PC = GetWorld()->GetFirstPlayerController(); PC && PC->GetHUD()) PC->GetHUD()->bShowHUD = Fl(7) > 0;
	}
	// 只在 -SACarShots 审阅模式统计预热后的实测帧间隔。包含引擎与整张场景的开销。
	const int32 Warm = At == 0 ? 170 : 75;
	static double SampleStart = 0.;
	++F;
	if (F == Warm - 40) SampleStart = FPlatformTime::Seconds();
	if (F == Warm)
	{
		const double FrameMs = (FPlatformTime::Seconds() - SampleStart) * 1000. / 40.;
		UE_LOG(LogTemp, Display, TEXT("SA_CAR_REVIEW %s %s %d frames=40 mean_ms=%.3f"), *W[0], *W[1], TimeMode, FrameMs);
		FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/car_%s_%s.png"), TimeMode == 2 ? TEXT("night") : TimeMode == 1 ? TEXT("dusk") : TEXT("day"), *W[0]), Fl(7) > 0, false);
	}
	if (F > Warm + 3) { ++At; F = 0; } return true;
}

/** 开局预热：黑屏下让镜头沿路线飞一遍，意图是提前载入沿途资源。实测对卡顿没有稳定收益，默认关闭，-SAWarm 开启。 */
bool ASAGameMode::WarmUp()
{
	if (WarmAt < 0) return false;
	APlayerController* PC = GetWorld()->GetFirstPlayerController(); const int32 Steps = 150;
	if (WarmAt == 0 && (!PC || !FApp::CanEverRender() || bShots || !FParse::Param(FCommandLine::Get(), TEXT("SAWarm")))) { WarmAt = -1; return false; }
	if (WarmAt == 0) { CamA = GetWorld()->SpawnActor<ACameraActor>(); CamA->GetCameraComponent()->bConstrainAspectRatio = false; CamA->GetCameraComponent()->SetFieldOfView(100.f); PC->SetViewTarget(CamA); Car->DisableInput(PC); }
	if (WarmAt >= Steps * 2) { PC->SetViewTarget(Car); CamA->Destroy(); CamA = nullptr; Car->EnableInput(PC); Place(Idx); WarmAt = -1; UE_LOG(LogTemp, Display, TEXT("SA_WARM 预热完成")); return false; }
	const int32 I = (WarmAt / 2) * Route.Num() / Steps; FRotator R = Route.Dir(I).Rotation(); R.Yaw += (WarmAt / 2) % 3 == 0 ? 0.f : (WarmAt / 2) % 3 == 1 ? 55.f : -55.f;
	CamA->SetActorLocationAndRotation(Route.Pos[I] + FVector(0, 0, 260), R); ++WarmAt; return true;
}

void ASAGameMode::Shots()
{
	static const float At[] = { 0.03f, 0.13f, 0.185f, 0.245f, 0.31f, 0.40f, 0.55f, 0.66f, 0.72f, 0.80f, 0.90f, 0.93f, 0.95f };
	static const float Yaw[] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 140.f, 60.f };
	const float Prog = Route.S[Idx] / Route.Length; const bool bMore = Lap == 1 && ShotAt < UE_ARRAY_COUNT(At);
	Car->ShotYaw = bMore ? Yaw[ShotAt] : 0;
	if (GEngine->GameViewport) GEngine->GameViewport->bDisableWorldRendering = !(bMore && Prog > At[ShotAt] - 0.018f);   // 只在截图点前约 70m 起渲染，省时间
	if (Lap == 1 && ShotAt < UE_ARRAY_COUNT(At) && Route.S[Idx] / Route.Length >= At[ShotAt])
	{
		FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/%s_%02d.png"), TimeMode == 2 || (TimeMode == 0 && bNight) ? TEXT("night") : TimeMode == 1 ? TEXT("dusk") : TEXT("day"), ShotAt), true, false); ++ShotAt;
	}
}

void ASAGameMode::Finish(const FString& Why)
{
	if (Ft.Num() > 60) { TArray<float> A = Ft; A.Sort(); float S = 0; for (float X : A) S += X; UE_LOG(LogTemp, Display, TEXT("SA_FPS_COMPILE 剔除着色器编译中的帧 %d"), FtSkip); UE_LOG(LogTemp, Display, TEXT("SA_FPS 帧数 %d 平均 %.1f ms 中位 %.1f P95 %.1f P99 %.1f 最大 %.1f"), A.Num(), S / A.Num(), A[A.Num() / 2], A[A.Num() * 95 / 100], A[A.Num() * 99 / 100], A.Last()); }
	UE_LOG(LogTemp, Display, TEXT("SA_MEM 进程物理内存 %.0f MB 系统可用 %.0f MB"), FPlatformMemory::GetStats().UsedPhysical / 1048576.0, FPlatformMemory::GetStats().AvailablePhysical / 1048576.0);
	UE_LOG(LogTemp, Display, TEXT("SA_RESULT why=%s laps=%d best=%.2f hits=%d resets=%d maxair=%.2f airframes=%d/%d maxlat=%.2f maxkmh=%.0f carhits=%d keyflips=%d scrape=%.1fs"), *Why, Lap - 1, BestLap, Car->WallHits, Resets, MaxAir, AirFrames, Frames, MaxLat, MaxKmh, Car->CarHits, KeyFlips, ScrapeT);
	FString Out; if (!FParse::Value(FCommandLine::Get(), TEXT("SAOut="), Out)) Out = FPaths::ProjectSavedDir() / TEXT("auto.csv");
	FFileHelper::SaveStringToFile(Csv, *Out); AutoLaps = 0; FPlatformMisc::RequestExit(false);
}

static FString KeyName(const FKey& K) { return K == EKeys::BackSpace ? FString(TEXT("Backspace")) : K == EKeys::SpaceBar ? FString(TEXT("空格")) : K.GetDisplayName(false).ToString(); }   // Mac 上引擎把退格键叫 Del

void ASAHUD::DrawHUD()
{
	Super::DrawHUD();
	const ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); if (!G || !G->Car || !Canvas || G->Route.Num() == 0) return;
	const bool bGame = G->WarmAt < 0 && G->bPlaced && !G->Car->bGarage; const float U = Canvas->SizeY / 1080.f * (bGame ? FSASettings::Get().UiScale : 1.f); /* 界面缩放只作用于行车界面 */ const float W = Canvas->SizeX, H = Canvas->SizeY;
	static UFont* Font = LoadObject<UFont>(nullptr, TEXT("/Engine/EngineFonts/Roboto.Roboto"));   // 画布文字必须有 UFont 对象，否则整段不画
	if (G->WarmAt >= 0 || !G->bPlaced) { DrawRect(FLinearColor(.004f, .006f, .012f, 1), 0, 0, W, H); auto Mid = [&](const FString& X, float Y, int32 Sz, FLinearColor C) { FCanvasTextItem T(FVector2D(W * .5f, Y), FText::FromString(X), FSlateFontInfo(Font, FMath::RoundToInt(Sz * U), TEXT("Bold")), C); T.bCentreX = true; Canvas->DrawItem(T); }; Mid(TEXT("速 度 觉 醒"), H * .40f, 54, FLinearColor::White); Mid(TEXT("重庆 · 李子坝   城市加载中"), H * .52f, 20, FLinearColor(.2f, .9f, 1)); DrawRect(FLinearColor(1, 1, 1, .12f), W * .35f, H * .60f, W * .30f, 4 * U); DrawRect(FLinearColor(1, .25f, .6f), W * .35f, H * .60f, W * .30f * FMath::Max(G->WarmAt, 0) / 300.f, 4 * U); return; }
	const bool bPlate = bGame && FSASettings::Get().bContrast; auto Plate = [&](const FString& S, float X, float Y, const FSlateFontInfo& F, float A) { if (!bPlate || S.IsEmpty()) return; const FVector2D Z(FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(S, F)); DrawRect(FLinearColor(0, 0, 0, .82f), X - Z.X * A - 6 * U, Y - U, Z.X + 12 * U, Z.Y + 2 * U); };   // 高对比底板
	auto Txt = [&](const FString& S, float X, float Y, int32 Size, FLinearColor C) { const FSlateFontInfo Fi(Font, FMath::RoundToInt(Size * U), TEXT("Bold")); Plate(S, X, Y, Fi, 0); if (bPlate) C = C.A < .5f ? FLinearColor(.16f, .16f, .17f) : C.CopyWithNewOpacity(1); FCanvasTextItem T(FVector2D(X, Y), FText::FromString(S), Fi, C); T.EnableShadow(FLinearColor(0, 0, 0, .8f)); Canvas->DrawItem(T); };
	auto Clock = [](float T) { return T <= 0 ? FString(TEXT("--:--.--")) : FString::Printf(TEXT("%d:%05.2f"), int32(T) / 60, FMath::Fmod(T, 60.f)); };
	const FLinearColor Cy(.2f, .9f, 1), Wh(1, 1, 1), Mg(1, .25f, .6f);
	if (G->Car->bGarage)
	{
		const USACarBody* B = G->Car->Vis; const FSACarSpec& S = B->Spec(); const float X0 = 60 * U; float Y = 70 * U; DrawRect(FLinearColor(.004f, .006f, .012f, .62f), 0, 0, 620 * U, H);
		Txt(S.Name, X0, Y, S.Name.Len() > 30 ? 20 : 27, Wh); Y += 50 * U; Txt(FString::Printf(TEXT("%s   %s   %s"), *S.Years, *S.Engine, *S.Drive), X0, Y, 17, Cy); Y += 32 * U; Txt(FString::Printf(TEXT("%.0f kW   %.0f N·m   %.0f kg"), S.Power, S.Torque, S.Mass), X0, Y, 17, Cy); Y += 62 * U;
		for (int32 I = 0; I < Slot_Num; ++I)
		{
			const bool bS = I == G->GarRow; if (bS) DrawRect(FLinearColor(1, .25f, .6f, .35f), X0 - 18 * U, Y - 6 * U, 540 * U, 42 * U); Txt(USACarBody::SlotName(I), X0, Y, 19, bS ? Wh : FLinearColor(.75f, .78f, .8f));
			const FString V = B->OptName(I, B->Kit[I]); Txt(bS ? TEXT("‹  ") + V + TEXT("  ›") : V, X0 + 170 * U, Y, 19, bS ? Wh : Cy); Y += 48 * U;
		}
		Txt(TEXT("↑↓ 选部位   ←→ 更换   X 分解/组装   O 开合门盖"), X0, H - 118 * U, 15, Wh); Txt(TEXT("A/D 转视角   W/S 远近   N 昼夜   G 出库"), X0, H - 86 * U, 15, Wh); return;
	}
	const FSASettings& Set = FSASettings::Get(); auto Big = [&](const FString& S, float Y, FLinearColor C) { Plate(S, W * .5f, Y, FSlateFontInfo(Font, FMath::RoundToInt(30 * U), TEXT("Bold")), .5f); FCanvasTextItem T(FVector2D(W * .5f, Y), FText::FromString(S), FSlateFontInfo(Font, FMath::RoundToInt(30 * U), TEXT("Bold")), C); T.bCentreX = true; T.EnableShadow(FLinearColor(0, 0, 0, .8f)); Canvas->DrawItem(T); };
	if (GetWorld()->GetTimeSeconds() - G->NoteT < 2.5) Big(G->Note, H * .3f, Cy); if (G->Stuck > 3) Big(FString::Printf(TEXT("按 %s 重置到道路"), *KeyName(Set.K(ESAKey::Reset))), H * .4f, Mg);
	if (const auto* Q = GetWorld()->GetSubsystem<USASpots>()) if (const FString N = Q->Prompt(); !N.IsEmpty()) { const FString L = FString::Printf(TEXT("按 %s 换乘  %s"), *KeyName(Set.K(ESAKey::Swap)), *N); int32 Ln = 0; for (const TCHAR C : L) Ln += C > 0x2e80 ? 40 : 21; DrawRect(FLinearColor(0, 0, 0, .5f), W * .5f - (Ln * .5f + 22) * U, H * .56f - 8 * U, (Ln + 44) * U, 56 * U); Big(L, H * .56f, Wh); }
	USARace* R0 = USARace::Of(this); if (R0) R0->Hud(Canvas, Font, U); if (auto* St = USAStreet::Of(this)) St->Hud(Canvas, Font, U);
	if (!Set.bHud) return;
	// 血条：自己的常驻在车速上方；别的车受过伤、警车和对手靠近时显示在车顶
	auto Bar = [&](float X, float Y, float Bw, float Bh, float F, float A) { DrawRect(FLinearColor(0, 0, 0, .6f * A), X - 2 * U, Y - 2 * U, Bw + 4 * U, Bh + 4 * U); DrawRect((F > .5f ? FLinearColor(.2f, .9f, .45f) : F > .25f ? FLinearColor(1, .72f, .1f) : FLinearColor(1, .16f, .12f)).CopyWithNewOpacity(A), X, Y, Bw * FMath::Clamp(F, 0.f, 1.f), Bh); };
	{
		const auto& K = *G->Car->Chassis; const double Tn = GetWorld()->GetTimeSeconds(); const float Y = H - 262 * U; Bar(W - 330 * U, Y, 290 * U, 14 * U, K.HpF(), 1); if (Tn - K.HurtAt < .25) DrawRect(FLinearColor(1, 1, 1, .5f), W - 330 * U, Y, 290 * U * K.HpF(), 14 * U); Txt(FString::Printf(TEXT("车况 %d%%"), FMath::CeilToInt32(K.HpF() * 100)), W - 330 * U, Y - 28 * U, 16, Tn < K.Shield ? Cy : Wh);
		const FVector Me = G->Car->GetActorLocation(); FVector Eye; FRotator Er; PlayerOwner->GetPlayerViewPoint(Eye, Er); auto Over = [&](const AActor* A, const USAChassis& Q, bool bAlways) { if ((!bAlways && Q.Hp >= Q.HpMax()) || A->IsHidden()) return; const FVector P = A->GetActorLocation() + FVector(0, 0, 215); const float D = FVector::Dist(P, Me); if (D > 9000 || ((P - Eye) | Er.Vector()) < 100) return; FHitResult Ht; FCollisionQueryParams Pm(NAME_None, false, A); Pm.AddIgnoredActor(G->Car); if (GetWorld()->LineTraceSingleByChannel(Ht, Eye, P, ECC_Visibility, Pm)) return; const FVector S = Project(P); const float Bw = FMath::Clamp(150000.f / FMath::Max(D, 1200.f), 44.f, 110.f) * U; Bar(S.X - Bw / 2, S.Y, Bw, 7 * U, Q.HpF(), FMath::Clamp((9000 - D) / 2000, 0.f, 1.f)); };
		for (TActorIterator<ASACar> X(GetWorld()); X; ++X) if (X->bNpc) Over(*X, *X->Chassis, true); for (TActorIterator<ASATraffic> X(GetWorld()); X; ++X) if (X->bActive) Over(*X, *X->Chassis, false);
	}
	const float V = FMath::Abs(G->Car->Kmh()); const int32 Gear = G->Car->Sim().gear;
	Txt(FString::Printf(TEXT("%.0f"), V), W - 330 * U, H - 190 * U, 72, Wh); Txt(TEXT("km/h"), W - 130 * U, H - 120 * U, 22, Cy);
	Txt(Gear < 0 ? TEXT("R") : Gear == 0 ? TEXT("N") : FString::FromInt(Gear), W - 120 * U, H - 185 * U, 40, Mg);
	const float Rpm = float(G->Car->Sim().rpm() / G->Car->Sim().s.red);
	DrawRect(FLinearColor(0, 0, 0, .5f), W - 330 * U, H - 60 * U, 290 * U, 12 * U); DrawRect(Rpm > .88f ? Mg : Cy, W - 330 * U, H - 60 * U, 290 * U * FMath::Clamp(Rpm, 0.f, 1.f), 12 * U);
	{ const auto& Q = G->Car->Sim(); const FLinearColor Dim(1, 1, 1, .35f), Am(1, .72f, .1f); const float Y = H - 225 * U; Txt(Q.autoGear ? TEXT("AT") : TEXT("MT"), W - 60 * U, H - 172 * U, 16, Cy); Txt(TEXT("TCS"), W - 285 * U, Y, 18, !Q.tcs ? Dim : Q.tcActive ? Am : Wh); Txt(TEXT("ESC"), W - 155 * U, Y, 18, Q.mode == sa::Mode::Off ? Dim : Q.escActive ? Am : Wh); if (Q.mode != sa::Mode::Off) Txt(G->Car->ModeName(), W - 108 * U, Y, 18, Cy); Txt(TEXT("ABS"), W - 220 * U, Y, 18, !Q.abs ? Dim : Q.absActive ? Am : Wh); if (Q.slide > .05) Txt(FString::Printf(TEXT("漂移 %.0f°"), FMath::Abs(Q.beta) * 57.3), W - 330 * U, Y - 34 * U, 22, Mg.CopyWithNewOpacity(Mg.A * float(Q.slide))); }
	if (!R0)
	{
	Txt(FString::Printf(TEXT("%s  第 %d 圈"), FSARouteInfo::Of(USARace::BootRoute()).Name, FMath::Max(G->Lap, 1)), 40 * U, 30 * U, 24, Cy);
	Txt(TEXT("本圈  ") + Clock(G->LapStart >= 0 ? G->Now - G->LapStart : 0), 40 * U, 72 * U, 28, Wh);
	Txt(TEXT("最佳  ") + Clock(G->BestLap), 40 * U, 116 * U, 20, Wh);
	if (G->SecDelta != 0) Txt(FString::Printf(TEXT("分段  %s %.2f"), G->SecDelta < 0 ? TEXT("▼ 快") : TEXT("▲ 慢"), FMath::Abs(G->SecDelta)), 40 * U, 150 * U, 20, G->SecDelta < 0 ? FLinearColor(.25f, .7f, 1) : FLinearColor(1, .6f, .05f));   // 蓝与橙，加箭头和字，不靠红绿分辨
	}
	const float Z = G->Car->GetActorLocation().Z / 100; const TCHAR* Lay = Z < 35 ? TEXT("L0 滨江") : Z < 65 ? TEXT("L1 正街") : Z < 100 ? TEXT("L2 山腰") : TEXT("L3 高架");
	Txt(FString::Printf(TEXT("%s  %.0f m"), Lay, Z), W - 300 * U, 30 * U, 24, Mg);
	if (TActorIterator<ASACity> Ct(GetWorld()); Ct && (Ct->Wet > .02f || Ct->Rain > .02f)) Txt(FString::Printf(TEXT("%s  路面抓地 %.0f%%"), ASACity::SkyName(Ct->Rain > .02f ? ASACity::ESky::Rain : ASACity::ESky::After), float(USAChassis::RoadGrip) * 100), W - 300 * U, 66 * U, 17, Cy);
	if ((G->Car->bParked || G->Car->bAutoHold) && !G->Car->bAutoKeys) Txt(TEXT("手刹"), W - 60 * U, H - 145 * U, 16, FLinearColor(1, .72f, .1f));
	auto Kn = [&](ESAKey K) { return KeyName(Set.K(K)); };
	Txt(FString::Printf(TEXT("%s 手刹  %s/%s 升降挡  %s 自动/手动  %s ESC  %s 牵引力  %s ABS  %s 机位  方向键/鼠标 视角  %s 后视  %s 昼夜  %s 换乘  G 车库  %s 重置并修复"), *Kn(ESAKey::Hand), *Kn(ESAKey::ShiftUp), *Kn(ESAKey::ShiftDown), *Kn(ESAKey::Gearbox), *Kn(ESAKey::Mode), *Kn(ESAKey::Tcs), *Kn(ESAKey::Abs), *Kn(ESAKey::Camera), *Kn(ESAKey::LookBack), *Kn(ESAKey::Night), *Kn(ESAKey::Swap), *Kn(ESAKey::Reset)), 40 * U, H - 50 * U, 15, FLinearColor(1, 1, 1, .7f));
}
