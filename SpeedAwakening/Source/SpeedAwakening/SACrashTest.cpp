// 引擎内碰撞与操控实测（-SACrash[=对象+对象]，-SAHandle）。在高空平台上逐项跑，只读结果，不改任何参数。
// 碰撞：每个对象 × 车速 × 偏置，记录重心最大抬升、最大竖直速度、侧倾俯仰、四轮离地时间、撞后速度与两车动量。
// 操控：走真实按键通道（KeySteer 经输入层），记录 0.5/1/2 秒的侧移、侧向加速度、航向，以及 100–0 刹停距离。
#include "SACar.h"
#include "SACity.h"
#include "SAChassis.h"
#include "SAGarage.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/FileHelper.h"

#if !UE_BUILD_SHIPPING
/** 护栏接缝：-SAGuardEnds=用例文件 [-SAV=110]。每例贴着护栏滑过接缝，记录 1.6 秒后的速度、最大抬升与侧倾 */
static bool GuardEnds(ASACar* Car, float Dt)
{
	static int32 On = -1; static TArray<FString> L; static int32 I = 0, Bad[4] = {}, Num[4] = {}; static float T = -1, V = 110, V1 = 0, Mz = 0, Mr = 0, Z0 = 0; if (On < 0) { FString F; On = FParse::Value(FCommandLine::Get(), TEXT("SAGuardEnds="), F) && FFileHelper::LoadFileToStringArray(L, *F); FParse::Value(FCommandLine::Get(), TEXT("SAV="), V); if (On > 0) Car->bAutoKeys = true; } if (On <= 0) return false;   // 没带参数时什么都不能碰
	if (I >= L.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_GE 结束 共 %d 失败 %d （卡住：接缝 %d / %d 尽头 %d / %d 墙中段 %d / %d 网格中段 %d / %d）"), Num[0] + Num[1] + Num[2] + Num[3], Bad[0] + Bad[2] + Bad[3], Bad[0], Num[0], Bad[1], Num[1], Bad[2], Num[2], Bad[3], Num[3]); FPlatformMisc::RequestExit(false); I = -1; On = 2; return true; } if (On == 2) return true;
	TArray<FString> W; L[I].ParseIntoArray(W, TEXT(" ")); if (W.Num() < 5) { ++I; return true; } USAChassis* Ch = Car->Chassis; const int32 K = FMath::Clamp(FCString::Atoi(*W[4]), 0, 3); static const int32 Ko = [] { int32 X = -1; FParse::Value(FCommandLine::Get(), TEXT("SAGeOnly="), X); return X; }(); if (Ko >= 0 && I != Ko) { ++I; return true; }
	if (T < 0) { FTransform X; const FVector P(FCString::Atof(*W[0]), FCString::Atof(*W[1]), FCString::Atof(*W[2])); if (!Car->Settle(P, FCString::Atof(*W[3]), X)) { ++I; return true; } Car->ResetTo(X); Ch->Teleport(X, V * 27.78f); Car->bParked = false; Car->KeySteer = Car->KeyThrottle = Car->KeyBrake = 0; T = 0; Mz = Mr = V1 = 0; return true; }
	T += Dt; const FVector U = Ch->GetPhysicsLinearVelocity(), P = Ch->GetComponentLocation(); const FRotator R = Ch->GetComponentRotation(); if (T < .5f) { V1 = U.Size() * .036f; Z0 = P.Z; } else { Mr = FMath::Max(Mr, FMath::Abs(float(R.Roll))); Mz = FMath::Max(Mz, FMath::Abs(float(Ch->GetPhysicsAngularVelocityInRadians().Y))); }
	if (Ko >= 0) UE_LOG(LogTemp, Display, TEXT("SA_GT %.3f 位 %.0f %.0f %.0f 速 %.0f 向 %.1f 倾 %.1f 俯 %.1f 轮 %d 载 %.0f"), T, P.X, P.Y, P.Z, U.Size() * .036f, R.Yaw, R.Roll, R.Pitch, Ch->Sim.contacts(), Ch->SpringSum());
	if (T > 1.6f) { const float V2 = U.Size() * .036f; const bool b = V2 < V1 * .55f || Mr > 60; Bad[K] += b; ++Num[K]; UE_LOG(LogTemp, Display, TEXT("SA_GE %d 类%d 速度 %.0f → %.0f 侧倾 %.0f 俯仰角速 %.1f 位 %.0f %.0f %.0f%s"), I, K, V1, V2, Mr, Mz, P.X, P.Y, P.Z, b ? TEXT(" 卡住") : TEXT("")); T = -1; ++I; } return true;
}

bool SACrashRun(UWorld* W, ASACar* Car, ASACity* City, float Dt)
{
	if (Car && GuardEnds(Car, Dt)) return true;
	static int32 On = -1; static FString Only; if (On < 0) { On = FParse::Value(FCommandLine::Get(), TEXT("SACrash="), Only) || FParse::Param(FCommandLine::Get(), TEXT("SACrash")) ? 1 : FParse::Param(FCommandLine::Get(), TEXT("SAHandle")) ? 2 : 0; } if (!On || !Car || !City) return false;
	struct FCase { FString N; float V, Off; }; static TArray<FCase> Q; static int32 I = -1; static float T = 0; static FVector At; static ASATraffic* Rig = nullptr; static AStaticMeshActor* Wall = nullptr; USAChassis* Ch = Car->Chassis; const float Z0 = 60000;
	auto Box = [&](const FVector& P, const FVector& Sz) { FActorSpawnParameters Pm; Pm.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn; auto* A = W->SpawnActor<AStaticMeshActor>(P, FRotator::ZeroRotator, Pm); A->SetMobility(EComponentMobility::Movable); A->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"))); A->SetActorScale3D(Sz / 100); A->GetStaticMeshComponent()->SetCollisionProfileName(TEXT("BlockAll")); return A; };
	if (I < 0)
	{
		I = 0; T = 0; Car->bAutoKeys = true; Box(FVector(0, 0, Z0 - 500), FVector(900000, 900000, 1000)); Rig = W->SpawnActor<ASATraffic>();
		if (On == 1) { TArray<FString> L; if (Only.IsEmpty()) L = { TEXT("F_pole"), TEXT("F_lamp"), TEXT("V_tree1"), TEXT("F_bin"), TEXT("wall"), TEXT("rear"), TEXT("side"), TEXT("head"), TEXT("van") }; else Only.ParseIntoArray(L, TEXT("+")); for (const FString& N : L) { float Fv = -1, Fo = -1; FParse::Value(FCommandLine::Get(), TEXT("SAV="), Fv); FParse::Value(FCommandLine::Get(), TEXT("SAOff="), Fo); for (float V : { 40.f, 80.f, 130.f }) for (float O : { 0.f, .45f, .85f }) if ((Fv < 0 || Fv == V) && (Fo < 0 || FMath::Abs(Fo - O) < .01f)) Q.Add({ N, V, O }); } }
		else for (float V : { 60.f, 80.f, 100.f, 130.f }) for (const TCHAR* N : { TEXT("steer"), TEXT("gas"), TEXT("trail"), TEXT("stop") }) Q.Add({ N, V, 0 });
	}
	if (I >= Q.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_CR 完成 %d"), Q.Num()); FPlatformMisc::RequestExit(false); I = 1 << 20; return true; } if (I == 1 << 20) return true;
	const FCase& C = Q[I]; const auto& M = Ch->Sim; const FVector G = FVector((M.s.wb() * .5 - M.s.a) * 100, 0, M.s.h * 100); auto Cg = [&] { return Ch->GetComponentTransform().TransformPosition(G); }; const FVector Vc = Ch->GetPhysicsLinearVelocity();
	static float Z1, Mz, Mvz, Mr, Mp, Air, Vb, Hit, Mw, V2, E0, Dv; static FVector P0, Rv; static float S5, S1, S2, A3, Ay, Yw, Steer; static bool bFlip; static FString Csv; static float Fb;
	if (T == 0)
	{
		At = FVector(-400000 + (I % 40) * 20000, -300000 + (I / 40) * 30000 + (On == 1 ? (I % 7) * 3000 : 0), Z0); Car->ResetTo(FTransform(At)); Car->bParked = Ch->Cmd.bHand = false; Car->KeySteer = Car->KeyThrottle = Car->KeyBrake = 0; Car->bKeyHand = false; Ch->Teleport(FTransform(At), C.V * 27.78f); if (Rig->bActive) Rig->Sleep(); if (Wall) { Wall->Destroy(); Wall = nullptr; }
		const float L = FSACarSpec::All()[Car->GetModel()].L * 50, Hw = FSACarSpec::All()[Car->GetModel()].W * 50, D = FMath::Max(C.V * 27.78f * .55f, 500.f) + L; const FVector O = At + FVector(D, Hw * C.Off, 0); Z1 = 0; Mz = Mvz = Mr = Mp = Air = Mw = V2 = 0; Hit = -1; bFlip = false; S5 = S1 = S2 = A3 = Ay = Yw = Steer = Fb = 0; P0 = At; Csv.Reset(); Dv = 0;
		if (On == 1)
		{
			auto Load = [&](const TCHAR* K, const FTransform& X, float Sp) { Rig->Wake(K, LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("/Game/Cars/Meshes/T_car_%s.T_car_%s"), K, K)), X, Sp, { 1, 1, 1, 0 }, false); Rig->Follow(X.TransformPosition(FVector(90000, 0, 0)), Sp); };
			if (C.N == TEXT("wall")) Wall = Box(O + FVector(50 + C.Off * 0, Hw * C.Off + (C.Off > 0 ? 400 : 0), 45), FVector(100, 800, 90));
			else if (C.N == TEXT("rear")) Load(TEXT("santana"), FTransform(O + FVector(230, 0, 0)), 0);
			else if (C.N == TEXT("van")) Load(TEXT("v60"), FTransform(O + FVector(240, 0, 0)), C.V * 27.78f * .35f);
			else if (C.N == TEXT("side")) Load(TEXT("santana"), FTransform(FRotator(0, 90, 0), O + FVector(90, C.Off * 80, 0)), 0);
			else if (C.N == TEXT("head")) Load(TEXT("golf2"), FTransform(FRotator(0, 180, 0), O + FVector(C.V * 27.78f * .45f, Hw * C.Off, 0)), C.V * 27.78f * .5f);
			else if (!City->TestProp(C.N, FTransform(FRotator(0, 0, 0), O))) { UE_LOG(LogTemp, Display, TEXT("SA_CR 没有 %s"), *C.N); ++I; return true; }
		}
		T = 1e-4f; return true;
	}
	T += Dt; if (T > .15f && Z1 == 0) { Z1 = Cg().Z; Vb = Vc.Size2D(); } const FRotator R = Ch->GetComponentRotation(); const float Up = Ch->GetUpVector().Z;
	static const bool bTr = FParse::Param(FCommandLine::Get(), TEXT("SATrace")); if (bTr && Z1 > 0 && T < 3) UE_LOG(LogTemp, Display, TEXT("SA_TR %.3f z %.1f vx %.1f vz %.2f 俯 %.1f 倾 %.1f 角速 %.2f %.2f %.2f 悬 %.0f"), T, Cg().Z - Z1, Vc.X / 100, Vc.Z / 100, R.Pitch, R.Roll, Ch->GetPhysicsAngularVelocityInRadians().X, Ch->GetPhysicsAngularVelocityInRadians().Y, Ch->GetPhysicsAngularVelocityInRadians().Z, Ch->SpringSum());
	if (On == 1)
	{
		if (Rig->bActive && Hit < 0) Rv = Rig->Chassis->GetPhysicsLinearVelocity(); if (Hit < 0 && Z1 > 0 && (Vc.Size2D() < Vb * .985f - 20 || Ch->Absorbed > 0)) { Hit = T; }
		if (Hit < 0) { if (T > .1f) Vb = Vc.Size2D(); } else { const float A = Ch->GetPhysicsAngularVelocityInRadians().Size(); Mw = FMath::Max(Mw, A); Mz = FMath::Max(Mz, float(Cg().Z - Z1)); Mvz = FMath::Max(Mvz, float(Vc.Z)); Mr = FMath::Max(Mr, FMath::Abs(float(R.Roll))); Mp = FMath::Max(Mp, FMath::Abs(float(R.Pitch))); if (!M.contacts()) Air += Dt; bFlip |= Up < .3f; if (T < Hit + .15f) V2 = Vc.Size2D(); if (T < Hit + .35f && Rig->bActive) Dv = Rig->Chassis->GetPhysicsLinearVelocity().Size(); }
		if (T > (Hit < 0 ? 3.f : Hit + 2.6f))
		{
			const FVector Pr = Rig->bActive ? Rig->GetActorLocation() - At : FVector::ZeroVector; UE_LOG(LogTemp, Display, TEXT("SA_CR %s %s %.0f 偏%.2f %s抬升 %.0f cm 上抛 %.1f m/s 侧倾 %.0f 俯仰 %.0f 离地 %.2f s 转速 %.1f rad/s 撞后 %.0f km/h 吸能 %.0f kJ 对方 %.0f km/h 倾 %.0f 高 %.0f%s"), *Ch->CarId, *C.N, C.V, C.Off, Hit < 0 ? TEXT("未接触 ") : TEXT(""), Mz, Mvz / 100, Mr, Mp, Air, Mw, V2 * .036f, Ch->Absorbed / 1000, Dv * .036f, Rig->bActive ? Rig->GetActorRotation().Roll : 0, Pr.Z, bFlip ? TEXT(" 翻车") : Mz > 45 || Air > .35f ? TEXT(" 起飞") : TEXT(""));
			T = 0; ++I;
		}
		return true;
	}
	// 操控：0.6 秒稳住后开始按
	const float K0 = .6f, U = T - K0; if (U < 0) { P0 = Ch->GetComponentLocation(); Yw = R.Yaw; Car->KeyThrottle = M.vx * 3.6 < C.V ? .5f : 0; return true; } const bool bStop = C.N == TEXT("stop");
	Car->KeySteer = bStop ? 0 : 1; Car->KeyThrottle = bStop || C.N == TEXT("trail") ? 0 : C.N == TEXT("gas") ? 1 : (M.vx * 3.6 < C.V) ? .6f : 0; Car->KeyBrake = bStop || C.N == TEXT("trail") ? 1 : 0;
	const float Sy = (Ch->GetComponentLocation().Y - P0.Y) / 100; Ay = FMath::Max(Ay, float(FMath::Abs(M.vx * M.yaw) / 9.81)); if (U < .3f) A3 = FMath::Abs(M.vx * M.yaw) / 9.81; if (U < .5f) S5 = Sy; if (U < 1.f) S1 = Sy; if (U < 2.f) { S2 = Sy; Steer = Ch->Drv.steer * 57.3f; Fb = R.Yaw - Yw; Mw = FMath::Max(Mw, FMath::Abs(float(M.beta)) * 57.3f); V2 = M.vx * 3.6; }
	if (bStop ? (M.vx < .3) : (U > 2.05f)) { if (bStop) { UE_LOG(LogTemp, Display, TEXT("SA_HD %s 刹停 %.0f km/h %.1f m 用时 %.2f s 侧移 %.2f"), *Ch->CarId, Vb * .036f, FVector::Dist2D(P0, Ch->GetComponentLocation()) / 100, U, Sy); } else { UE_LOG(LogTemp, Display, TEXT("SA_HD %s %s %.0f km/h 0.3秒 %.2f g 最大 %.2f g 侧移 0.5s %.2f 1s %.2f 2s %.2f m 2秒航向 %.0f° 侧偏 %.0f° 转角 %.1f° 车速 %.0f"), *Ch->CarId, *C.N, C.V, A3, Ay, S5, S1, S2, Fb, Mw, Steer, V2); } T = 0; ++I; }
	return true;
}
#endif
