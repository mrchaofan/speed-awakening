// 停车点换车的自动走查（-SASpotTest[=遍数]，配 -SAAuto=0）与逐点拍照（-SASpotShots，昼夜由 -SANight 决定）。全部走真实按键通道。
#include "SASpots.h"
#include "SAZones.h"
#include "SACity.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "SASettings.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformMemory.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "UObject/UObjectArray.h"
#include "UObject/UObjectGlobals.h"
#include "UnrealClient.h"

struct FSpotTest
{
	USASpots& S; int32 K = 0, Ph = 0, Tour = 0, Tours = 2, Bad = 0, Ok = 0, N0 = 0, Try = 0, Frames = 0, Pops = 0, CamIn = 0, NoPark = 0, Same = 0, MoveSeen = 0, MaxLeftSeen = 0; float T = 0, Quiet = 1, Z0 = 0, MaxDz = 0, MaxOld = 0, MaxV = 0, Peak = 0; FTransform T0, New; FSACarState Keep; FString Want; struct FSnap { FVector P; bool bVis; }; TMap<uint32, FSnap> Was; FVector Eye = FVector::ZeroVector; int32 WasSwaps = 0; TArray<float> Obj, Mem; TWeakObjectPtr<ASATraffic> Block; TSet<FKey> Down; int32 Hold = 0; TMap<uint32, int32> Told; TArray<uint32> Ex; int32 Hits = 0; TArray<FVector> Old, Lane; TArray<TPair<FVector, float>> Way; TArray<float> Mind;
	explicit FSpotTest(USASpots& X) : S(X) {}
	void Ck(const FString& W, bool b) { b ? ++Ok : ++Bad; if (!b) UE_LOG(LogTemp, Warning, TEXT("SA_SPOT_T 错 点%d %s：%s"), K, K < S.Spots.Num() ? *S.Spots[K].Car : TEXT("-"), *W); }
	void Key(const FKey& X, bool b) { if (b == Down.Contains(X)) return; if (b) Down.Add(X); else Down.Remove(X); if (APlayerController* PC = S.GetWorld()->GetFirstPlayerController()) PC->InputKey(FInputKeyEventArgs::CreateSimulated(X, b ? IE_Pressed : IE_Released, b ? 1.f : 0.f)); }
	FKey Sk(ESAKey X) const { return FSASettings::Get().K(X); }
	void Why(const TCHAR* W) { const ASACar* M = S.Me(); FString L; for (const auto& H : S.Held) if (FVector::Dist(H.T.GetLocation(), M->GetActorLocation()) < 3000) L += FString::Printf(TEXT(" [%s 旧%d 间距%.0f 高差%.0f 立%.2f 刚体%d 画面%d]"), *H.S.Id, H.Spot < 0, USASpots::Gap(H.T, USASpots::Half(H.S.Id), M->GetActorTransform(), USASpots::Half(M->Chassis->CarId)), H.T.GetLocation().Z - M->GetActorLocation().Z, H.T.GetUnitAxis(EAxis::Z).Z, H.Rig.IsValid(), H.A.IsValid()); UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 诊断 %s 阶段 %d 时 %.2f 车速 %.2f 触地 %d 立 %.2f 静止 %.2f 撞墙 %d 撞车 %d%s"), W, Ph, T, M->GetVelocity().Size() * .036f, M->WheelsOnGround(), M->GetActorUpVector().Z, S.Still, M->WallHits, M->CarHits, *L); }
	void Go(int32 P) { Ph = P; T = 0; }
	/** 把玩家车放到第 I 点旁：车位坐标系里前 F、左 L（厘米，车身间隙） */
	bool Put(const FTransform& At, float F, float Side, bool bFlip = false) { ASACar* M = S.Me(); FTransform X; const FVector P = At.TransformPosition(FVector(F, Side, 0)); if (!M->Settle(P, At.Rotator().Yaw + (bFlip ? 180 : 0), X) || FMath::Abs(X.GetLocation().Z - At.GetLocation().Z) > 90) return false; if (FSAZones::Get().Why(X.GetLocation())) return false; const FVector U(0, 0, 75); const FVector Fw = X.GetUnitAxis(EAxis::X) * 150; if (M->Free(X.GetLocation() + U - Fw, X.GetLocation() + U + Fw, 70) < 1) return false; for (const auto& Y : S.Held) if (FMath::Abs(Y.T.GetLocation().Z - X.GetLocation().Z) < 300 && USASpots::Gap(X, USASpots::Half(M->Chassis->CarId), Y.T, USASpots::Half(Y.S.Id)) < 30) return false; const FVector2D D = USASpots::Half(M->Chassis->CarId); FCollisionQueryParams Pm(NAME_None, false, M); if (S.GetWorld()->OverlapBlockingTestByChannel(X.TransformPosition(FVector(0, 0, 80)), X.GetRotation(), ECC_Camera, FCollisionShape::MakeBox(FVector(D.X + 8, D.Y + 8, 50)), Pm)) return false; for (TActorIterator<ASATraffic> N(S.GetWorld()); N; ++N) if (N->bActive) for (float Q : { 0.f, .7f, 1.4f }) { FTransform Y = N->GetActorTransform(); Y.AddToTranslation(N->GetVelocity() * Q); if (FMath::Abs(Y.GetLocation().Z - X.GetLocation().Z) < 300 && USASpots::Gap(X, D, Y, USASpots::Half(N->Chassis->CarId)) < 80) return false; } if (S.City.IsValid()) { TArray<TPair<FVector, FVector>> Nw; S.City->NearCars(X.GetLocation(), 4000, Nw); for (const auto& N : Nw) for (float Q : { 0.f, .35f, .7f, 1.05f, 1.4f }) if (const FVector Dv = N.Key + N.Value * Q - X.GetLocation(); FMath::Abs(Dv.Z) < 300 && (N.Value.SizeSquared() < 2500 ? Dv.Size2D() < 350 : FMath::Abs(Dv | N.Value.GetSafeNormal()) < 780 && FMath::Abs(FVector::CrossProduct(Dv, N.Value.GetSafeNormal()).Z) < 250)) return false; }   /* 不把车放到正驶过的车流上 */ M->ResetTo(X); Quiet = .7f; return true; }
	bool Beside(const FTransform& At, float G) { const float L = -(USASpots::Half(S.Me()->Chassis->CarId).Y + 95 + G); for (float F : { 0.f, 60.f, -60.f, 150.f, -150.f, 250.f, -250.f }) if (Put(At, F, L)) return true; for (float F : { 560.f, -560.f, 620.f, -620.f }) for (float Y : { 0.f, -80.f, -160.f }) if (Put(At, F, Y)) return true; return false; }
	static float Diff(const FSACarState& A, const FSACarState& B) { if (A.Id != B.Id || A.Kit != B.Kit || A.Dents.Num() != B.Dents.Num() || A.Lost.Num() != B.Lost.Num() || !A.Lost.Includes(B.Lost) || A.Loose.Num() != B.Loose.Num() || A.Energy.Num() != B.Energy.Num()) return 1e3f; float D = FMath::Abs(A.Absorbed - B.Absorbed); for (int32 I = 0; I < A.Dents.Num(); ++I) D += (A.Dents[I].P - B.Dents[I].P).Size() + (A.Dents[I].D - B.Dents[I].D).Size() + FMath::Abs(A.Dents[I].R - B.Dents[I].R); return D; }
	void Hurt() { ASACar* M = S.Me(); FSACarState X = M->State(); X.Dents.Reset(); for (int32 I = 0; I < 3; ++I) { FSADent D; D.P = FVector(205, -50 + I * 45, 55); D.D = FVector(-14 - I * 3, 2, 0); D.R = 55 + I * 5; X.Dents.Add(D); } X.Lost = { TEXT("BumperF"), TEXT("MirrorL") }; X.Loose = { TEXT("Hood") }; X.Energy.Add(TEXT("BumperF"), 43000); X.Energy.Add(TEXT("Hood"), 30000); X.Absorbed = 73000; const FTransform P = M->GetActorTransform(); M->Adopt(X, P); Quiet = .7f; }
	void Count(const TCHAR* W) { CollectGarbage(GARBAGE_COLLECTION_KEEPFLAGS, true); Obj.Add(GUObjectArray.GetObjectArrayNumMinusAvailable()); Mem.Add(FPlatformMemory::GetStats().UsedPhysical / 1048576.f); int32 A = 0; for (TActorIterator<AActor> X(S.GetWorld()); X; ++X) ++A; UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 对象 %s：%.0f 个 Actor %d 内存 %.0f MB 停着 %d 刚体池 %d"), W, Obj.Last(), A, Mem.Last(), S.Held.Num(), S.Pool.Num()); }
	/** 独立于回收规则的逐帧监视：画面里 690 m 内的车不得凭空出现、消失或跳位；镜头不得进到停着的车里 */
	void Watch(float Dt)
	{
		TMap<uint32, FSnap> Now; int32 Left = 0; const ASACar* M0 = S.Me(); for (const auto& H : S.Held) { Now.Add(H.Id, { H.T.GetLocation(), H.A.IsValid() }); Left += H.Spot < 0; } MaxLeftSeen = FMath::Max(MaxLeftSeen, Left); const APlayerController* PC = S.GetWorld()->GetFirstPlayerController(); const FVector C = PC->PlayerCameraManager->GetCameraLocation(); Quiet -= Dt; if (FVector::DistSquared(Eye, C) > FMath::Square(5000.f)) Quiet = FMath::Max(Quiet, .1f); Eye = C;   // 镜头瞬移算切镜，0.1 s 后照常检查
		auto See = [&](const FVector& P) { return FVector::Dist(C, P) < 69000 && S.City->Seen(P + FVector(0, 0, 60), 150); };
		if (Quiet <= 0 && S.Swaps == WasSwaps)
		{
			++Frames; for (const auto& X : Now) { const FSnap* O = Was.Find(X.Key); if (X.Value.bVis && (!O || !O->bVis) && See(X.Value.P)) { ++Pops; UE_LOG(LogTemp, Warning, TEXT("SA_SPOT_T 画面内出现 %u 距 %.0f m 位置 %.0f %.0f %.0f 镜头 %.0f %.0f 新登记 %d"), X.Key, FVector::Dist(C, X.Value.P) / 100, X.Value.P.X / 100, X.Value.P.Y / 100, X.Value.P.Z / 100, C.X / 100, C.Y / 100, !O); } if (O && (O->P - X.Value.P).Size() > 60 && See(X.Value.P)) { ++MoveSeen; UE_LOG(LogTemp, Warning, TEXT("SA_SPOT_T 画面内跳位 %u %.0f cm"), X.Key, (O->P - X.Value.P).Size()); } }
			for (const auto& X : Was) if (const FSnap* N = Now.Find(X.Key); X.Value.bVis && (!N || !N->bVis) && See(X.Value.P)) { ++Pops; UE_LOG(LogTemp, Warning, TEXT("SA_SPOT_T 画面内消失 %u 距 %.0f m"), X.Key, FVector::Dist(C, X.Value.P) / 100); }
			for (const auto& H : S.Held) { const FVector L = H.T.InverseTransformPosition(C); const FVector2D D = USASpots::Half(H.S.Id); if (FMath::Abs(L.X) < D.X && FMath::Abs(L.Y) < D.Y && L.Z > 0 && L.Z < 120) ++CamIn; }
		}
		for (const auto& X : S.Held) if (X.bHurt || X.Rig.IsValid()) if (const int32 Q = (X.Rig.IsValid() ? 1 : 0) + (X.bHurt ? 2 : 0); Told.FindOrAdd(X.Id) != Q)
		{
			Told[X.Id] = Q; float D = 1e9f; FString Wh; for (TActorIterator<ASATraffic> N(S.GetWorld()); N; ++N) if (N->bActive && *N != X.Rig.Get()) if (const float G = USASpots::Gap(X.T, USASpots::Half(X.S.Id), N->GetActorTransform(), USASpots::Half(N->Chassis->CarId)); G < D) { D = G; Wh = FString::Printf(TEXT("%s 间距 %.0f 速度 %.0f"), *N->Chassis->CarId, G, N->GetVelocity().Size() * .036f); }
			UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 阶段 %d 点%d 车 %s 旧车%d %s%s 玩家间距 %.0f 车速 %.1f；最近车流 %s"), Ph, K, *X.S.Id, X.Spot < 0, Q & 1 ? TEXT("换刚体 ") : TEXT("静止 "), Q & 2 ? TEXT("被碰过") : TEXT(""), USASpots::Gap(X.T, USASpots::Half(X.S.Id), M0->GetActorTransform(), USASpots::Half(M0->Chassis->CarId)), M0->GetVelocity().Size() * .036f, *Wh);
		}
		Was = MoveTemp(Now); WasSwaps = S.Swaps; const ASACar* M = S.Me(); if (!S.Prompt().IsEmpty() && M->GetVelocity().Size() > 3.3f / .036f) { Ck(FString::Printf(TEXT("车速 %.1f 时还有提示"), M->GetVelocity().Size() * .036f), false); }
	}
	int32 Lefts() const { int32 N = 0; for (const auto& H : S.Held) N += H.Spot < 0; return N; } int32 Present() const { int32 N = 0; for (const FSpot& X : S.Spots) N += X.bPresent; return N; }
	void Next() { Key(Sk(ESAKey::Hand), false); if (++K < S.Spots.Num()) { Go(0); return; } K = 0; ++Tour; Count(*FString::Printf(TEXT("第 %d 遍走完"), Tour)); Go(Tour < Tours ? 0 : 20); }
	const USASpots::FHeld* At(const FVector& P, float R = 60) const { return S.Held.FindByPredicate([&](const USASpots::FHeld& H) { return FVector::Dist(H.T.GetLocation(), P) < R; }); }
	void Done() { UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 结束 失败 %d 通过 %d 换乘 %d 次 | 换乘后高度变化最大 %.2f cm 旧车位移最大 %.2f cm 撞击前最高 %.0f km/h | 监视 %d 帧 画面内出现/消失 %d 跳位 %d 镜头进车 %d 旧车最多 %d 辆"), Bad, Ok, S.Swaps, MaxDz, MaxOld, Peak, Frames, Pops, MoveSeen, CamIn, MaxLeftSeen); FPlatformMisc::RequestExit(false); Ph = 99; }
	void Step(float Dt);
};

void FSpotTest::Step(float Dt)
{
	T += Dt; Watch(Dt); ASACar* M = S.Me(); const FKey F = Sk(ESAKey::Swap), W = Sk(ESAKey::Throttle), H = Sk(ESAKey::Hand); const float V = M->GetVelocity().Size() * .036f;
	const FSpot* Sp = S.Spots.IsValidIndex(K) ? &S.Spots[K] : nullptr; const FTransform Bay = Sp ? FTransform(FRotator(0, Sp->Yaw, 0), Sp->P) : FTransform::Identity;
	switch (Ph)
	{
	case 0:   // 先放到 12 m 外：不得有提示
		if (T < 0) break; if (T < Dt * 1.5f) { bool b = false; for (float X : { -1300.f, 1300.f, -1700.f, 1700.f, -1000.f, 1000.f }) { for (float Y : { -230.f, -330.f, -130.f, -450.f, 0.f }) if (Put(Bay, X, Y)) { b = true; break; } if (b) break; } if (!b) { ++NoPark; for (float Y : { -800.f, -1000.f, -650.f }) if (Put(Bay, 0, Y)) { b = true; break; } } if (!b && Try++ < 20) { T = -.5f; break; } Ck(FString::Printf(TEXT("12 m 外放得下车（试 %d 次）"), Try), b); Try = 0; N0 = S.Swaps; }
		if (T > .8f && !S.Prompt().IsEmpty()) { Ck(TEXT("远处有提示：") + S.Prompt(), false); Go(1); break; }
		if (T > 1 && !Sp->bPresent && T < 6) break;   // 上一遍取走的车：等它补回来（此处已在 150 m 内，说明上一段路上没补上）
		if (T > 1.6f) { Key(F, true); Ck(TEXT("停车点有车"), Sp->bPresent); Go(1); }
		break;
	case 1:   // 远处按键无效，然后开到车旁
		if (T < .3f) break; Key(F, false); if (T < .7f) break; Ck(TEXT("没提示时按键不换"), S.Swaps == N0); if (!Sp->bPresent) { Next(); break; }
		Want = FSACarSpec::All()[FSACarSpec::Find(Sp->Car)].Name; if (!Put(Bay, -420, -(USASpots::Half(M->Chassis->CarId).Y + 175)) && !Beside(Bay, 70)) { if (Try++ < 20) { T = .7f - .5f; break; } Try = 0; Ck(TEXT("车旁放得下玩家车"), false); Next(); break; } MaxV = 0; Try = 0; Go(2); break;
	case 2:   // 真的开一小段再停：行驶中由 Watch 检查没有提示
		if (T < .3f) { MaxV = 0; Hold = 0; } MaxV = FMath::Max(MaxV, V); if (MaxV > 5 || T > 2.5f) Hold = 1; Key(W, T > .3f && !Hold); Key(H, Hold == 1); if (T > .8f && Hold && V < .3f) { Key(H, false); Ck(FString::Printf(TEXT("能开动（%.1f km/h）"), MaxV), MaxV > 3.5f); Go(3); } else if (T > 6) { Key(H, false); Ck(TEXT("停不下来"), false); Go(3); } break;
	case 3: if (T < .5f) break; if (S.Prompt().IsEmpty()) { if (!Beside(Bay, 70)) Ck(TEXT("车旁放得下玩家车"), false); } Go(4); break;
	case 4:   // 停稳有提示，1 秒不按不换；然后把当前车弄坏
		if (T < 1.2f) break; Ck(TEXT("停稳靠近有提示：") + S.Prompt(), !S.Prompt().IsEmpty() && Want.StartsWith(S.Prompt())); Ck(TEXT("不按不换"), S.Swaps == N0); Hurt(); Go(5); break;
	case 5:   // 油门踩着的同时按换乘
	case 7: case 9:
		if (T < .8f) break; { const auto* Tg = S.Find(S.Aim); if (Tg || Try >= 3) Ck(FString::Printf(TEXT("第 %d 次换乘前有提示"), (Ph - 3) / 2), !S.Prompt().IsEmpty()); if (!Tg) { Why(TEXT("换乘前没提示")); if (Try++ < 3) { Beside(Bay, 70); T = -.5f; break; } Next(); break; } Try = 0; New = Tg->T; Keep = Ph == 5 || Ph == 9 ? M->State() : Keep; Hits = M->CarHits; T0 = M->GetActorTransform(); Z0 = -1e9f; N0 = S.Swaps; Want = Tg->S.Id; Key(F, true); Key(W, true); Go(Ph + 1); } break;
	case 6: case 8: case 10:
		if (S.Swaps == N0 + 1 && Z0 < -1e8f) { Z0 = M->GetActorLocation().Z; Ck(FString::Printf(TEXT("换乘当帧就位（差 %.2f cm）"), FVector::Dist(M->GetActorLocation(), New.GetLocation())), FVector::Dist(M->GetActorLocation(), New.GetLocation()) < 5 && M->Chassis->CarId == Want); }
		if (Z0 > -1e8f && V > 1) Ck(FString::Printf(TEXT("换乘后自己动了 %.1f km/h"), V), false); if (T > .3f) Key(F, false); if (T < 1.6f) break;
		{
			const float Dz = FMath::Max(FMath::Abs(M->GetActorLocation().Z - Z0), FMath::Abs(M->GetActorLocation().Z - New.GetLocation().Z)); const auto* O = At(T0.GetLocation()); const float Od = O ? FVector::Dist(O->T.GetLocation(), T0.GetLocation()) : 999; MaxDz = FMath::Max(MaxDz, Dz); MaxOld = FMath::Max(MaxOld, Od);
			UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 点%d %s 第%d次 高度变化 %.2f cm 四轮 %d 手刹 %d 油门 %.2f 速度 %.2f 旧车位移 %.2f cm 侧倾俯仰 %.1f %.1f"), K, *M->Chassis->CarId, (Ph - 4) / 2, Dz, M->WheelsOnGround(), M->Chassis->Cmd.bHand, M->Chassis->Drv.throttle, V, Od, M->GetActorRotation().Roll, M->GetActorRotation().Pitch);
			Ck(TEXT("只换一次"), S.Swaps == N0 + 1); Ck(TEXT("四轮触地"), M->WheelsOnGround() == 4); Ck(FString::Printf(TEXT("高度变化 %.2f"), Dz), Dz < 1); Ck(TEXT("手刹拉住"), M->Chassis->Cmd.bHand); Ck(TEXT("按着的油门不进新车"), M->Chassis->Drv.throttle < .01f && V < .5f); Ck(TEXT("旧车留在原地"), O && Od < 4); if (!O || Od >= 4) { Why(TEXT("旧车不在原地")); if (const auto* L = S.Held.FindByPredicate([](const auto& Y) { return Y.Spot < 0; })) UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 按键时在 %s，旧车在 %s，撞车 %d→%d"), *T0.GetLocation().ToString(), *L->T.GetLocation().ToString(), Hits, M->CarHits); }
			if (Ph == 6 || Ph == 10) Ck(FString::Printf(TEXT("旧车损伤保留 %.3f"), O ? Diff(O->S, Keep) : -1), O && Diff(O->S, Keep) < .01f); if (Ph == 8) { Ck(FString::Printf(TEXT("换回后损伤还在 %.3f"), Diff(M->State(), Keep)), Diff(M->State(), Keep) < .01f); }
			if (Ph == 6) { Ck(TEXT("新车是全新的"), !M->Chassis->Dents.Num() && !M->Chassis->Gone().Num()); }
			Key(W, false);
		}
		Go(Ph + 1); break;
	case 11: MaxV = T < .3f ? 0 : FMath::Max(MaxV, V); Key(W, T > .3f && MaxV < 6); if (MaxV >= 6 || T > 2.5f) { Key(H, true); Ck(FString::Printf(TEXT("松开再踩能开走 %.1f"), MaxV), MaxV > 3); Go(12); } break;
	case 12: if (T < 1.2f) break; Next(); break;

	case 20:   // 去很远处：全部旧车回收、全部停车点补齐
		if (T < Dt * 1.5f) { Key(H, false); int32 J = 0; const auto& Rt = S.Game()->Route; float Bd = 0; for (int32 I = 0; I < Rt.Num(); I += 10) { float Mn = 1e9f; for (const FSpot& X : S.Spots) Mn = FMath::Min(Mn, FVector::Dist(X.P, Rt.Pos[I])); for (const auto& X : S.Held) Mn = FMath::Min(Mn, FVector::Dist(X.T.GetLocation(), Rt.Pos[I])); if (Mn > Bd) { Bd = Mn; J = I; } } Ck(TEXT("放到远处"), S.PlaceAt(J)); Quiet = .7f; UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 远处：离最近的停车点 %.0f m"), Bd / 100); }
		if (T > 3 && Hold < 4) { M->bLookBack = Hold % 2 == 0; ++Hold; Quiet = .3f; T = 1; break; }   // 前后各看一阵，画面内的要转开才换
		if (T > 3) { M->bLookBack = false; Ck(FString::Printf(TEXT("旧车回收 剩 %d"), Lefts()), Lefts() == 0); Ck(FString::Printf(TEXT("停车点补齐 %d/%d"), Present(), S.Spots.Num()), Present() == S.Spots.Num()); K = 0; Hold = 0; Go(21); } break;
	case 21:   // 车位被占：延后补
		if (T < Dt * 1.5f) { K = -1; const FVector P = M->GetActorLocation(); for (int32 I = 0; I < S.Spots.Num(); ++I) if (FVector::Dist(S.Spots[I].P, P) > 16000 && !S.Seen(S.Spots[I].P)) K = I; if (K < 0) { Ck(TEXT("找不到看不见的停车点"), false); Go(23); break; } const int32 I = S.Held.IndexOfByPredicate([&](const auto& X) { return X.Spot == K; }); auto* C = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Cars/Meshes/T_car_golf2.T_car_golf2")); const FTransform X = S.Held[I].T; S.Kill(I); Block = S.GetWorld()->SpawnActor<ASATraffic>(ASATraffic::StaticClass(), FTransform(FVector(0, 0, -50000))); Block->Wake(TEXT("golf2"), C, X, 0, { 1, 1, 1, 0 }, true); }
		if (T > 3) { Ck(TEXT("车位被占时不补"), !S.Spots[K].bPresent); Block->Sleep(); Go(22); } break;
	case 22: if (T > 2) { Ck(TEXT("让出后补上"), S.Spots[K].bPresent); Block->Destroy(); K = 0; Go(23); } break;

	case 23:   // 撞停着的车：找一个前后有 9 m 直路的点
		if (K >= S.Spots.Num()) { K = 0; Go(30); break; } if (T < Dt * 1.5f) { bool b = false; for (float X : { -950.f, 950.f, -800.f, 800.f }) { for (float Y : { -60.f, -110.f }) { const FVector A = Bay.TransformPosition(FVector(X, Y, 80)), B = Bay.TransformPosition(FVector(X > 0 ? 420 : -420, Y, 80)); if (M->Free(A, B, 85) >= 1 && Put(Bay, X, Y, X > 0)) { b = true; break; } } if (b) break; } if (!b) { ++K; T = 0; break; } T0 = Bay; }
		if (T > .8f) { if (!Sp->bPresent || M->WheelsOnGround() < 4) { ++K; T = 0; break; } M->bParked = false; M->Chassis->Teleport(M->GetActorTransform(), 1200); Hold = 0; Hold = 0; MaxV = 0; Go(24); } break;
	case 24: if (T > MaxV) { MaxV += .5f; if (T < 3) Why(TEXT("撞车过程")); } Peak = FMath::Max(Peak, V); Key(H, T > .15f); for (const auto& X : S.Held) if (X.Rig.IsValid()) { Hold = 1; if (X.Rig->bHit && X.A.IsValid() && FVector::Dist(X.A->GetActorLocation(), X.Rig->GetActorLocation()) > 15) Ck(TEXT("画面跟丢刚体"), false); }
		if (T > 6) { Key(H, false); const auto* X = S.Held.FindByPredicate([&](const auto& Y) { return Y.Spot == K; }); Ck(TEXT("撞前换成刚体"), Hold == 1); Ck(TEXT("撞坏的车还在"), X != nullptr); if (X) { UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 撞 点%d %s 推移 %.0f cm 凹陷 %d 处 玩家凹陷 %d 刚体已停 %d 提示 %s"), K, *X->S.Id, FVector::Dist(X->T.GetLocation(), Bay.GetLocation()), X->S.Dents.Num(), M->Chassis->Dents.Num(), !X->Rig.IsValid(), *S.Prompt()); Ck(TEXT("停放车记下损伤"), X->bHurt && X->S.Dents.Num() > 0); New = X->T; Keep = X->S; } Go(25); } break;
	case 25: if (T < Dt * 1.5f && !Beside(New, 60)) { ++Same; if (Same < 3) { ++K; Go(23); } else Go(30); break; } if (T > 2.2f) { Ck(TEXT("撞坏的车能提示：") + S.Prompt(), !S.Prompt().IsEmpty()); N0 = S.Swaps; Key(F, true); Go(26); } break;
	case 26: if (T > .3f) Key(F, false); if (T > 1.6f) { Ck(TEXT("撞坏的车能换乘"), S.Swaps == N0 + 1); Ck(FString::Printf(TEXT("撞坏的车带着凹陷换来 %d/%d 四轮 %d"), M->Chassis->Dents.Num(), Keep.Dents.Num(), M->WheelsOnGround()), M->Chassis->Dents.Num() == Keep.Dents.Num() && M->WheelsOnGround() == 4); if (++Same < 3) { ++K; Go(23); } else Go(30); } break;

	case 30:   // 同一处连换 30 次
		if (T < Dt * 1.5f) { K = 0; Hold = 0; int32 J = 0; for (; J < S.Spots.Num(); ++J) if (S.Spots[J].bPresent && FVector::Dist(S.Spots[J].P, M->GetActorLocation()) > 20000) { K = J; break; } if (!Beside(FTransform(FRotator(0, S.Spots[K].Yaw, 0), S.Spots[K].P), 60)) Ck(TEXT("连换点放得下车"), false); }
		if (T > 1.5f) { Go(31); } break;
	case 31: Key(F, T > .1f && T < .2f); if (T > 1) { ++Hold; if (Hold == 4) { Count(TEXT("连换前")); N0 = S.Swaps; } if (Hold == 34) { Count(TEXT("连换 30 次后")); Ck(FString::Printf(TEXT("连换次数 %d"), S.Swaps - N0), S.Swaps - N0 == 30); Go(33); break; } T = 0; } break;
	case 32: { const int32 N = Obj.Num(); if (N >= 4) { Ck(FString::Printf(TEXT("第二遍后对象数 %.0f→%.0f"), Obj[0], Obj[1]), Obj[1] - Obj[0] < 300); } Ck(FString::Printf(TEXT("连换后对象数 %.0f→%.0f"), Obj[N - 2], Obj[N - 1]), Obj[N - 1] - Obj[N - 2] < 60); Ck(FString::Printf(TEXT("连换后内存 %.0f→%.0f MB"), Mem[N - 2], Mem[N - 1]), Mem[N - 1] - Mem[N - 2] < 40); Ck(TEXT("画面内没有凭空出现或消失"), Pops == 0 && MoveSeen == 0); Ck(TEXT("镜头没进到停着的车里"), CamIn == 0); Done(); } break;
	case 33:   // 旧车超过 3 辆：人为在 150 m 内摆 6 辆，看得见的一辆都不许动，看不见的从最远的开始回收到 3 辆
		if (T < Dt * 1.5f) { Ex.Reset(); const FVector P = M->GetActorLocation(), D = M->GetActorForwardVector(); for (float X : { 4000.f, 6000.f, -4000.f, -6000.f, -8000.f, -10000.f }) { USASpots::FHeld N; N.S.Id = TEXT("golf2"); N.S.Kit.SetNumZeroed(Slot_Num); N.T = FTransform(P + D * X + FVector(0, 0, 500)); N.bSet = true; N.Id = S.NextId++; Ex.Add(N.Id); S.Held.Add(MoveTemp(N)); } Quiet = .7f; }
		if (T > 3) { FString L; for (uint32 X : Ex) L += S.Find(X) ? TEXT("1") : TEXT("0"); UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 超额回收：前方 40/60 m、后方 40/60/80/100 m 剩 %s，旧车共 %d"), *L, Lefts()); Ck(TEXT("超出 3 辆的回收"), Lefts() == 3 && L.StartsWith(TEXT("11")) && L.EndsWith(TEXT("000"))); for (uint32 X : Ex) if (const int32 I = S.Held.IndexOfByPredicate([&](const auto& Y) { return Y.Id == X; }); I >= 0) S.Kill(I); Quiet = .5f; Was.Reset(); Go(34); } break;
	case 34:   // 旧车留在车道里，车流会不会穿过它（只报数，不判对错：避让归车流那边）
		if (T < Dt * 1.5f) { Old.Reset(); S.City->NearCars(M->GetActorLocation(), 40000, Old); break; }
		if (T > .5f && !Way.Num()) { TArray<FVector> Nw; S.City->NearCars(M->GetActorLocation(), 40000, Nw); for (const FVector& A : Nw) { const FVector* B = nullptr; for (const FVector& O : Old) if (!B || FVector::DistSquared(O, A) < FVector::DistSquared(*B, A)) B = &O; if (B && FVector::Dist(A, *B) > 250 && FVector::Dist(A, *B) < 1300) Way.Emplace(A, (A - *B).Rotation().Yaw); } if (!Way.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 附近没有行驶中的车流，略过")); Go(32); } break; }
		if (T > 5 && !Lane.Num()) { TArray<FVector> Nw; S.City->NearCars(M->GetActorLocation(), 60000, Nw); for (const auto& Y : Way) { const float Dp = FVector::Dist(Y.Key, M->GetActorLocation()); bool bNear = Dp < 4000 || Dp > 13500; for (const FVector& Q : Lane) bNear |= FVector::Dist(Q, Y.Key) < 3000; for (const FVector& Q : Nw) bNear |= FVector::Dist(Q, Y.Key) < 5000; USASpots::FHeld N; FTransform X; if (bNear || !M->Settle(Y.Key, Y.Value, X)) continue; N.S.Id = TEXT("golf2"); N.S.Kit.SetNumZeroed(Slot_Num); N.T = X; N.bSet = true; N.Id = S.NextId++; S.Held.Add(N); Ex.Add(N.Id); Lane.Add(X.GetLocation()); Mind.Add(1e9f); if (Lane.Num() >= 3) break; } Was.Reset(); Quiet = 1; if (!Lane.Num() && T > 25) { UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 找不到空车道，略过")); Go(32); } break; }   // 放在刚有车开过、50 m 内没有车的地方
		if (Lane.Num()) { TArray<FVector> Nw; S.City->NearCars(M->GetActorLocation(), 60000, Nw); for (TActorIterator<ASATraffic> X(S.GetWorld()); X; ++X) if (X->bActive && !S.Pool.Contains(*X)) Nw.Add(X->GetActorLocation()); for (int32 I = 0; I < Lane.Num(); ++I) if (S.Find(Ex[Ex.Num() - Lane.Num() + I])) for (const FVector& A : Nw) Mind[I] = FMath::Min(Mind[I], float(FVector::Dist(A, Lane[I]))); if (T > 65) { FString L; for (float X : Mind) L += FString::Printf(TEXT(" %.1f"), X / 100); UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 车道里的旧车 %d 辆，一分钟内车流中心最近（小于 3 m 即穿过）%s m，此刻还在 %d 辆"), Lane.Num(), *L, Lefts()); Go(32); } } break;
	default: break;
	}
}

bool USASpots::PlaceAt(int32 I) const { return Game()->Place(I); }
bool USASpots::Test(float Dt)
{
	static int32 On = -1; if (On < 0) { On = FCString::Strstr(FCommandLine::Get(), TEXT("-SASpotTest")) != nullptr; } if (!On || GetWorld()->GetTimeSeconds() < 5) return false;
	static TUniquePtr<FSpotTest> X; if (!X) { X = MakeUnique<FSpotTest>(*this); FParse::Value(FCommandLine::Get(), TEXT("SASpotTest="), X->Tours); X->Ck(FString::Printf(TEXT("停车点数 %d"), Spots.Num()), Spots.Num() == 15); int32 Set = 0; for (const FHeld& H : Held) Set += H.bSet; UE_LOG(LogTemp, Display, TEXT("SA_SPOT_T 开始 贴地就绪 %d/%d"), Set, Held.Num()); } if (static bool bL = FParse::Param(FCommandLine::Get(), TEXT("SASpotLane")); bL) { bL = false; X->Obj = X->Mem = { 0, 0 }; X->Go(34); } X->Step(Dt); return true;
}

/** 每点三张：路上看车位、玩家停在旁边（带界面提示）、换乘后。文件 Saved/Shots/spot_昼夜_序号_车型_a|b|c.png */
bool USASpots::Shots(float Dt)
{
	static int32 On = -1, K = 0, Ph = 0; static float T = 0; static FString Set; static TWeakObjectPtr<ACameraActor> Cam; if (On < 0) { On = FCString::Strstr(FCommandLine::Get(), TEXT("-SASpotShots")) != nullptr; if (FParse::Value(FCommandLine::Get(), TEXT("SASpotShots="), Set, false)) while (K < Spots.Num() && !(TEXT(",") + Set + TEXT(",")).Contains(TEXT(",") + Spots[K].Car + TEXT(","))) ++K; } if (!On || GetWorld()->GetTimeSeconds() < 8) return false;
	APlayerController* PC = GetWorld()->GetFirstPlayerController(); ASACar* M = Me(); if (!Cam.IsValid()) { Cam = GetWorld()->SpawnActor<ACameraActor>(); Cam->GetCameraComponent()->SetConstraintAspectRatio(false); } if (K >= Spots.Num()) { FPlatformMisc::RequestExit(false); return true; }
	const FTransform B(FRotator(0, Spots[K].Yaw, 0), Spots[K].P); auto Snap = [&](const TCHAR* X, bool bUi) { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / FString::Printf(TEXT("Shots/spot_%s_%02d_%s_%s.png"), Game()->bNight ? TEXT("night") : TEXT("day"), K, *Spots[K].Car, X), bUi, false); }; FSpotTest X(*this); T += Dt;
	auto Look3 = [&] { FVector A = B.TransformPosition(FVector(640, -620, 260)); const FVector C = B.TransformPosition(FVector(-20, 20, 70)); const float Fr = M->Free(C + (A - C).GetSafeNormal() * 330, A, 25); A = C + (A - C).GetSafeNormal() * (330 + (FVector::Dist(A, C) - 330) * Fr); Cam->SetActorLocationAndRotation(A, (C - A).Rotation()); Cam->GetCameraComponent()->SetFieldOfView(70); };
	switch (Ph)
	{
	case 0: if (T < Dt * 1.5f) { if (!X.Put(B, -1000, -230) && !X.Put(B, 1000, -230) && !X.Put(B, -1300, -330)) X.Beside(B, 60); Look3(); PC->SetViewTarget(Cam.Get()); } if (T > 2.5f) { Snap(TEXT("a"), false); Ph = 1; T = 0; } break;
	case 1: if (T > .2f && T < .2f + Dt * 1.5f) { X.Beside(B, 60); PC->SetViewTarget(M); } if (T > 2.2f) { UE_LOG(LogTemp, Display, TEXT("SA_SPOT_S %d %s 提示 %s"), K, *Spots[K].Car, *Prompt()); Snap(TEXT("b"), true); Ph = 2; T = 0; } break;
	case 2: if (T > .2f && T < .2f + Dt * 1.5f) Press(); if (T > 2) { const FVector Cp = PC->PlayerCameraManager->GetCameraLocation(); UE_LOG(LogTemp, Display, TEXT("SA_SPOT_S %d 换乘后镜头离车 %.0f cm"), K, FVector::Dist(Cp, M->GetActorLocation())); Snap(TEXT("c"), true); Ph = 3; T = 0; } break;
	case 3: if (static const bool bHurt = FParse::Param(FCommandLine::Get(), TEXT("SASpotHurt")); !bHurt) { Ph = 9; break; } if (T > .2f && T < .2f + Dt * 1.5f) X.Hurt(); if (T > 1.2f && T < 1.2f + Dt * 1.5f) Press(); if (T > 2.6f) { Look3(); PC->SetViewTarget(Cam.Get()); Ph = 4; T = 0; } break;   // 把停车点的车弄坏后留下，看近、中、远三种距离
	case 4: case 5: case 6: if (T > .3f && T < .3f + Dt * 1.5f && Ph > 4) { const float D = Ph == 5 ? 9000 : 13000; const FVector C = B.TransformPosition(FVector(0, 0, 60)); const FVector A = C + (Cam->GetActorLocation() - C).GetSafeNormal2D() * D + FVector(0, 0, D * .12f); Cam->SetActorLocationAndRotation(A, (C - A).Rotation()); Cam->GetCameraComponent()->SetFieldOfView(Ph == 5 ? 6 : 4.2f); } if (T > 2.5f) { const FHeld* H = Held.FindByPredicate([](const FHeld& Y) { return Y.Spot < 0; }); UE_LOG(LogTemp, Display, TEXT("SA_SPOT_S 受损旧车 %s 近景网格 %d"), H ? *H->S.Id : TEXT("无"), H && H->A.IsValid() && H->A->bNear); Snap(Ph == 4 ? TEXT("d") : Ph == 5 ? TEXT("e") : TEXT("f"), false); ++Ph; T = 0; } break;
	case 7: if (T > .2f) Ph = 9; break;
	default: if (T > .2f) { ++K; if (Set.Len()) while (K < Spots.Num() && !(TEXT(",") + Set + TEXT(",")).Contains(TEXT(",") + Spots[K].Car + TEXT(","))) ++K; Ph = 0; T = 0; } break;
	}
	return true;
}
