#include "SAZones.h"
#include "SACar.h"
#include "SAGameMode.h"
#include "Components/StaticMeshComponent.h"
#include "Misc/CommandLine.h"
#include "Misc/Compression.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "UObject/UObjectIterator.h"

const FSAZones& FSAZones::Get() { static FSAZones Z; static bool b = Z.Load(); (void)b; return Z; }
bool FSAZones::Load()
{
	TArray<uint8> B; if (!FFileHelper::LoadFileToArray(B, *(FPaths::ProjectContentDir() / TEXT("Data/zones.bin"))) || B.Num() < 44 || FMemory::Memcmp(B.GetData(), "SAZN", 4)) { UE_LOG(LogTemp, Error, TEXT("SA_ZONE zones.bin 读取失败")); return false; }
	const uint8* P = B.GetData() + 4; auto I = [&] { int32 V; FMemory::Memcpy(&V, P, 4); P += 4; return V; }; auto F = [&] { float V; FMemory::Memcpy(&V, P, 4); P += 4; return V; }; I(); const int32 Wn = I(), Hn = I(); Ox = F(); Oy = F(); Lo[0] = F(); Lo[1] = F(); Hi[0] = F(); Hi[1] = F(); Raw.SetNumUninitialized(I());
	if (!FCompression::UncompressMemory(NAME_Zlib, Raw.GetData(), Raw.Num(), P, B.Num() - int32(P - B.GetData()))) { UE_LOG(LogTemp, Error, TEXT("SA_ZONE 解压失败")); return false; }
	const uint8* Q = Raw.GetData(); auto Lay = [&](FLayer& L, int32 X, int32 Y) { L.W = X; L.H = Y; L.N = Q; const int32 C = X * Y; uint32 S = 0; L.At.SetNumUninitialized(C / 64 + 1); for (int32 K = 0; K < C; ++K) { if (K % 64 == 0) L.At[K / 64] = S; S += Q[K]; } L.Z = Q + C; L.V = L.Z + S * 2; Q = L.V + S; };
	Lay(Ok, Wn, Hn); Lay(Bad, (Wn + 3) / 4, (Hn + 3) / 4); W = Wn; H = Hn; UE_LOG(LogTemp, Display, TEXT("SA_ZONE %d x %d 内存 %.1f MB"), W, H, (Raw.Num() + (Ok.At.Num() + Bad.At.Num()) * 4) / 1048576.f); return true;
}
bool FSAZones::FLayer::Cell(int32 X, int32 Y, uint32& A, uint32& B) const { if (X < 0 || Y < 0 || X >= W || Y >= H) return false; const int32 C = Y * W + X; A = At[C / 64]; for (int32 K = C & ~63; K < C; ++K) A += N[K]; B = A + N[C]; return true; }
const TCHAR* FSAZones::Why(const FVector& P) const
{
	if (!W) return nullptr; const float X = P.X * .01f, Y = P.Y * .01f, Zm = P.Z * .01f; uint32 A, B; auto Ze = [](const FLayer& L, uint32 I) { uint16 V; FMemory::Memcpy(&V, L.Z + I * 2, 2); return V * .05f - 50; };
	if (Ok.Cell(FMath::FloorToInt((X - Ox) / 2), FMath::FloorToInt((Y - Oy) / 2), A, B)) for (uint32 I = A; I < B; ++I) { const float S = Ze(Ok, I); if (Zm > S - 1 && Zm < S + Ok.V[I] * .1f) return nullptr; }
	if (X < Lo[0] || Y < Lo[1] || X > Hi[0] || Y > Hi[1]) return TEXT("已驶出地图范围，已重置");
	int32 Kd = 0; if (Bad.Cell(FMath::FloorToInt((X - Ox) / 8), FMath::FloorToInt((Y - Oy) / 8), A, B)) for (uint32 I = A; I < B; ++I) if (Ze(Bad, I) < Zm + 1) Kd = Bad.V[I];
	switch (Kd) { case 1: return TEXT("车辆进入建筑内部，已重置"); case 2: return TEXT("车辆进入车站内部，已重置"); case 3: return TEXT("车辆落在屋顶，已重置"); case 4: return TEXT("车辆进入轨道，已重置"); case 6: return TEXT("已离开可行驶区域，已重置"); default: return TEXT("车辆进入路面以下，已重置"); }
}

bool FSAZoneTest::Tick(ASAGameMode* G, float Dt)
{
	static bool bNoWork = FParse::Param(FCommandLine::Get(), TEXT("SANoWork"));   // 对照用：去掉全部封路件
	if (bNoWork) { int32 N = 0; for (TObjectIterator<UStaticMeshComponent> C; C; ++C) if (C->GetWorld() == G->GetWorld() && C->GetStaticMesh() && C->GetStaticMesh()->GetName().StartsWith(TEXT("J_"))) { C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetVisibility(false); ++N; } if (N) { bNoWork = false; UE_LOG(LogTemp, Display, TEXT("SA_ZT 去掉封路组件 %d"), N); } }
	static int32 Kind = -1; static FString Dir; if (Kind < 0) Kind = FParse::Value(FCommandLine::Get(), TEXT("SACloseTest="), Dir) ? 1 : FParse::Value(FCommandLine::Get(), TEXT("SAZoneTest="), Dir) ? 2 : 0; if (!Kind || !G->Car) return false;
	struct FCase { FVector P, D; FString N; float V; }; static TArray<FCase> Q; static TSet<FIntVector> In; static int32 I = -1, Bad = 0, R0 = 0; static float T = 0, Best = 0, Tr = 0; static bool bIn = false; static FVector At; static FString First; ASACar* Car = G->Car; if (G->GetWorld()->GetTimeSeconds() < 2) return true;
	auto Key = [](const FVector& P) { return FIntVector(FMath::FloorToInt(P.X / 50), FMath::FloorToInt(P.Y / 50), FMath::FloorToInt(P.Z / 100)); };
	if (I < 0)
	{
		I = 0; TArray<FString> L; FFileHelper::LoadFileToStringArray(L, *(Dir / (Kind == 1 ? TEXT("close_tests.txt") : TEXT("zone_tests.txt")))); int32 Si = 0, Sn = 1; FString Sh, Sa, Sb; if (FParse::Value(FCommandLine::Get(), TEXT("SAShard="), Sh) && Sh.Split(TEXT("/"), &Sa, &Sb)) { Si = FCString::Atoi(*Sa); Sn = FCString::Atoi(*Sb); }
		for (int32 K = Si; K < L.Num(); K += Sn) { TArray<FString> X; L[K].ParseIntoArrayWS(X); if (X.Num() < 4) continue; FCase C; C.P = FVector(FCString::Atof(*X[0]), FCString::Atof(*X[1]), FCString::Atof(*X[2])) * 100; C.D = Kind == 1 ? FVector(FCString::Atof(*X[3]), FCString::Atof(*X[4]), 0) : FVector(1, 0, 0); C.N = X.Last(); C.V = 0; if (Kind == 2) Q.Add(C); else for (float V : { 60.f, 110.f }) { C.V = V; Q.Add(C); } }
		if (Kind == 1) { TArray<uint8> B; FFileHelper::LoadFileToArray(B, *(Dir / TEXT("close_cells.bin"))); const float* F = reinterpret_cast<const float*>(B.GetData()); for (int32 K = 0; K < B.Num() / 12; ++K) for (int32 Z = 0; Z < 2; ++Z) In.Add(Key(FVector(F[K * 3], F[K * 3 + 1], F[K * 3 + 2] + Z * .8f) * 100)); }
		UE_LOG(LogTemp, Display, TEXT("SA_ZT 用例 %d"), Q.Num());
	}
	if (I >= Q.Num()) { UE_LOG(LogTemp, Display, TEXT("SA_ZT 结束 共 %d 不合格 %d"), Q.Num(), Bad); FPlatformMisc::RequestExit(false); return true; }
	const FCase& C = Q[I]; if (T == 0) { Car->bAutoKeys = true; Car->bParked = false; Car->KeySteer = Car->KeyBrake = 0; Car->KeyThrottle = Kind == 1; FTransform X; if (!Car->Settle(C.P, C.D.Rotation().Yaw, X) || Kind == 2) X = FTransform(C.D.Rotation(), C.P + FVector(0, 0, 12)); Car->Chassis->Repair(); Car->Chassis->Teleport(X, C.V * 27.78f); bIn = false; Best = Tr = 0; R0 = G->Resets; First.Reset(); G->Safe = (I * 97) % G->Route.Num(); G->Idx = G->Safe; }
	T += Dt; const FVector P = Car->GetActorLocation();
	if (Kind == 1)
	{
		const float D = (P - C.P) | C.D; if (D > Best) { Best = D; At = P; } if (!bIn && In.Contains(Key(P + FVector(0, 0, 20)))) { bIn = true; At = P; Best = 1e6; } if (T < (C.V > 80 ? 1.9f : 2.8f)) return true; Bad += bIn;
		UE_LOG(LogTemp, Display, TEXT("SA_ZT %s %.0f km/h %s 前进 %.1f m 止于 %.1f %.1f %.1f 自 %.1f %.1f %.1f"), *C.N, C.V, bIn ? TEXT("进入") : TEXT("挡住"), bIn ? (At - C.P | C.D) / 100 : Best / 100, At.X / 100, At.Y / 100, At.Z / 100, C.P.X / 100, C.P.Y / 100, C.P.Z / 100); ++I; T = 0; return true;
	}
	const int32 N0 = G->Resets; G->Idx = G->Route.Nearest(P, G->Idx); G->Hazard(Dt); if (G->Resets > N0 && Tr == 0) { Tr = T; First = G->Note; } if (Tr == 0 && T < 8) return true; if (Tr > 0 && T < Tr + 1.2f) return true;
	{ const bool B = Tr == 0 || G->Resets != R0 + 1 || FSAZones::Get().Why(Car->GetActorLocation()) != nullptr; Bad += B; UE_LOG(LogTemp, Display, TEXT("SA_ZT %s %.0f %.0f %.0f 用时 %.2f s 重置 %d 次 %s 四轮 %d 停在 %.1f %.1f %.1f%s"), *C.N, C.P.X / 100, C.P.Y / 100, C.P.Z / 100, Tr, G->Resets - R0, *First, Car->WheelsOnGround(), Car->GetActorLocation().X / 100, Car->GetActorLocation().Y / 100, Car->GetActorLocation().Z / 100, B ? TEXT(" 不合格") : TEXT("")); ++I; T = 0; } return true;
}
