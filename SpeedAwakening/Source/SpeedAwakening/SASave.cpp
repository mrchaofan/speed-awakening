// 进度存档。文本格式，一行一项，末行是前面全部内容的校验值；幽灵车另存二进制小文件。
#include "SASave.h"
#include "SAGarage.h"
#include "SASettings.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Crc.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"

namespace
{
	const TCHAR* Head = TEXT("SA_PROGRESS");
	uint32 Sum(const FString& S) { const FTCHARToUTF8 U(*S); return FCrc::MemCrc32(U.Get(), U.Length()); }
	/** 写临时文件 → 旧文件改名 .bak → 临时文件就位。任何一步断电，主文件与 .bak 至少有一个是完整的 */
	bool Swap(const FString& P, TFunctionRef<bool(const FString&)> Put, bool bKeep)
	{
		IFileManager& F = IFileManager::Get(); const FString T = P + TEXT(".tmp"); F.MakeDirectory(*FPaths::GetPath(P), true); if (!Put(T)) return false;
		if (bKeep && F.FileExists(*P)) F.Move(*(P + TEXT(".bak")), *P, true, true); return F.Move(*P, *T, true, true);
	}
	bool Num(const FString& S, float& V, float Lo, float Hi) { if (!S.IsNumeric()) return false; V = FCString::Atof(*S); return FMath::IsFinite(V) && V >= Lo && V <= Hi; }
}

// ---------------------------------------------------------------- 幽灵车

bool FSAGhost::At(float T, FTransform& X, float& Steer) const
{
	if (K.Num() < 2 || T < 0 || T > (K.Num() - 1) * Step) return false; const int32 I = FMath::Min(int32(T / Step), K.Num() - 2); const float A = T / Step - I; const FKey &P = K[I], &Q = K[I + 1];
	// 位置用埃尔米特插值，弯里不走折线；两帧相距太远是中途重置，直接跳过去
	if (FVector::DistSquared(P.P, Q.P) > FMath::Square(1500.)) { X = FTransform(P.R, P.P); Steer = P.Steer; return true; }
	auto Tan = [&](int32 J) { const FVector &L = K[FMath::Max(J - 1, 0)].P, &R = K[FMath::Min(J + 1, K.Num() - 1)].P; return FVector::DistSquared(L, R) > FMath::Square(3000.) ? Q.P - P.P : (R - L) * .5; };
	X = FTransform(FQuat::Slerp(P.R.Quaternion(), Q.R.Quaternion(), A), FMath::CubicInterp(P.P, Tan(I), Q.P, Tan(I + 1), A)); Steer = FMath::Lerp(P.Steer, Q.Steer, A); return true;
}
void FSAGhost::Pack(TArray<uint8>& Out) const
{
	Out.Reset(); FMemoryWriter W(Out); uint32 M = 0x31474153; int32 N = K.Num(), V = FSASave::Version; FString C = Car; float T = Time; TArray<int32> Kt = Kit; W << M << V << C << T << Kt << N; FIntVector L(0);
	for (int32 I = 0; I < N; ++I)
	{
		const FIntVector Q(FMath::RoundToInt(K[I].P.X), FMath::RoundToInt(K[I].P.Y), FMath::RoundToInt(K[I].P.Z)), D = Q - L; const bool bFar = I == 0 || FMath::Abs(D.X) > 32000 || FMath::Abs(D.Y) > 32000 || FMath::Abs(D.Z) > 32000; L = Q; uint8 F = bFar; W << F;
		if (bFar) { int32 X = Q.X, Y = Q.Y, Z = Q.Z; W << X << Y << Z; } else { int16 X = D.X, Y = D.Y, Z = D.Z; W << X << Y << Z; } uint16 R[3] = { FRotator::CompressAxisToShort(K[I].R.Pitch), FRotator::CompressAxisToShort(K[I].R.Yaw), FRotator::CompressAxisToShort(K[I].R.Roll) }; W << R[0] << R[1] << R[2]; int8 S = FMath::Clamp(FMath::RoundToInt(K[I].Steer * 150), -127, 127); W << S;
	}
	uint32 H = FCrc::MemCrc32(Out.GetData(), Out.Num()); W << H;
}
bool FSAGhost::Unpack(const TArray<uint8>& In)
{
	if (In.Num() < 24 || In.Num() > MaxBytes || FCrc::MemCrc32(In.GetData(), In.Num() - 4) != *reinterpret_cast<const uint32*>(In.GetData() + In.Num() - 4)) return false;
	FMemoryReader R(In); uint32 M = 0; int32 V = 0, N = 0; R << M << V; if (M != 0x31474153 || V != FSASave::Version) return false; R << Car << Time << Kit << N; if (R.IsError() || N < 2 || N > 9000) return false; K.SetNum(N); FIntVector L(0);
	for (FKey& X : K) { uint8 F = 0; R << F; if (F) { R << L.X << L.Y << L.Z; } else { int16 A = 0, B = 0, C = 0; R << A << B << C; L += FIntVector(A, B, C); } uint16 Q[3] = {}; int8 S = 0; R << Q[0] << Q[1] << Q[2] << S; X.P = FVector(L); X.R = FRotator(FRotator::DecompressAxisFromShort(Q[0]), FRotator::DecompressAxisFromShort(Q[1]), FRotator::DecompressAxisFromShort(Q[2])); X.Steer = S / 150.f; }
	return !R.IsError();
}

// ---------------------------------------------------------------- 存档

FSASave& FSASave::Get() { static FSASave S; static bool b = false; if (!b) { b = true; S.Load(); } return S; }
FString FSASave::Dir() { FString P; return FParse::Value(FCommandLine::Get(), TEXT("SASave="), P) ? P : FPaths::ProjectSavedDir() / TEXT("Progress"); }
bool FSASave::Off() { FString P; return FSASettings::Auto() && !FParse::Value(FCommandLine::Get(), TEXT("SASave="), P); }

FString FSASave::Text() const
{
	FString T = FString::Printf(TEXT("%s %d\nroute %d\ntips %u\n"), Head, Version, Route, Tips); for (const FString& C : Seen) T += FString::Printf(TEXT("found %s\n"), *C);
	if (Last.bSet) T += FString::Printf(TEXT("last %.1f %.1f %.1f %.2f %d %s\n"), Last.P.X, Last.P.Y, Last.P.Z, Last.Yaw, Last.Time, *Last.Car);
	for (const auto& [K, B] : Bests) T += FString::Printf(TEXT("best %s %.4f %.4f %.4f %.4f %d\n"), *K, B.T, B.Sec[0], B.Sec[1], B.Sec[2], B.Medal); for (const auto& [K, V] : Marks) T += FString::Printf(TEXT("mark %s %.3f\n"), *K, V); return T;
}
/** 校验通过才采用。单独一行不认识或越界就跳过那一行，不影响其余 */
bool FSASave::Read(const FString& File, FString& Why)
{
	FString S; if (!IFileManager::Get().FileExists(*File)) { Why = TEXT("没有"); return false; } if (IFileManager::Get().FileSize(*File) > 1 << 20 || !FFileHelper::LoadFileToString(S, *File)) { Why = TEXT("读不出"); return false; }
	const int32 E = S.Find(TEXT("sum "), ESearchCase::CaseSensitive, ESearchDir::FromEnd); if (E <= 0 || uint32(FCString::Strtoui64(*S.Mid(E + 4), nullptr, 10)) != Sum(S.Left(E))) { Why = TEXT("校验不符"); return false; }
	TArray<FString> L; S.Left(E).ParseIntoArrayLines(L); TArray<FString> W; if (!L.Num() || L[0].ParseIntoArrayWS(W) != 2 || W[0] != Head) { Why = TEXT("不是进度文件"); return false; } if (FCString::Atoi(*W[1]) > Version) { Why = TEXT("来自更新的版本"); return false; }
	Bests.Reset(); Seen.Reset(); Marks.Reset(); Last = FLast(); Route = 1; Tips = 0;
	for (int32 I = 1; I < L.Num(); ++I)
	{
		W.Reset(); L[I].ParseIntoArrayWS(W); if (W.Num() < 2) continue; const FString& K = W[0]; float V[4];
		if (K == TEXT("route")) Route = FCString::Atoi(*W[1]); else if (K == TEXT("tips")) Tips = uint32(FCString::Atoi(*W[1])); else if (K == TEXT("found")) { if (FSACarSpec::Find(W[1]) >= 0) Seen.Add(W[1]); }
		else if (K == TEXT("mark") && W.Num() == 3) { if (Num(W[2], V[0], 0, 1e7f)) Marks.Add(W[1], V[0]); }
		else if (K == TEXT("last") && W.Num() == 7) { if (Num(W[1], V[0], -1e6f, 1e6f) && Num(W[2], V[1], -1e6f, 1e6f) && Num(W[3], V[2], -1e4f, 1e5f) && Num(W[4], V[3], -360, 360) && FSACarSpec::Find(W[6]) >= 0) Last = { true, FVector(V[0], V[1], V[2]), V[3], FMath::Clamp(FCString::Atoi(*W[5]), 0, 2), W[6] }; }
		else if (K == TEXT("best") && W.Num() == 8 && FSACarSpec::Find(W[2]) >= 0) { bool b = true; for (int32 J = 0; J < 4; ++J) b &= Num(W[3 + J], V[J], .1f, 36000); if (b) { FSABest& B = Bests.Add(Id(FCString::Atoi(*W[1]), W[2])); B.T = V[0]; for (int32 J = 0; J < 3; ++J) B.Sec[J] = V[J + 1]; B.Medal = FMath::Clamp(FCString::Atoi(*W[7]), 0, 3); } }
	}
	return true;
}
void FSASave::Load()
{
	if (Off()) { State = TEXT("测试运行，不读写"); return; } const FString P = Dir() / TEXT("progress.sav"); FString A, B; IFileManager& F = IFileManager::Get();
	if (Read(P, A)) State = TEXT("正常"); else { const bool bBad = F.FileExists(*P); if (bBad) F.Copy(*(P + TEXT(".bad")), *P); State = Read(P + TEXT(".bak"), B) ? TEXT("主文件") + A + TEXT("，已用备份恢复") : bBad ? TEXT("主文件") + A + TEXT("，备份") + B + TEXT("，从头开始") : TEXT("新存档"); }
	UE_LOG(LogTemp, Display, TEXT("SA_SAVE 读取：%s 成绩 %d 条 已发现 %d 辆"), *State, Bests.Num(), Seen.Num());
}
bool FSASave::Save()
{
	bDirty = false; if (Off()) return true; const FString T = Text(), P = Dir() / TEXT("progress.sav"); FString Why; const bool bGood = [&] { FString S; const int32 E = FFileHelper::LoadFileToString(S, *P) ? S.Find(TEXT("sum "), ESearchCase::CaseSensitive, ESearchDir::FromEnd) : -1; return E > 0 && uint32(FCString::Strtoui64(*S.Mid(E + 4), nullptr, 10)) == Sum(S.Left(E)); }();   // 坏的主文件不许盖掉好的备份
	const bool b = Swap(P, [&](const FString& F) { return FFileHelper::SaveStringToFile(T + FString::Printf(TEXT("sum %u\n"), Sum(T)), *F, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM); }, bGood); if (!b) UE_LOG(LogTemp, Error, TEXT("SA_SAVE 写入失败 %s"), *P); return b;
}
bool FSASave::Record(int32 R, const FString& Car, const FSABest& B)
{
	FSABest& X = Bests.FindOrAdd(Id(R, Car)); const bool bNew = X.T <= 0 || B.T < X.T; const uint8 M = FMath::Max(X.Medal, B.Medal); if (bNew) X = B; X.Medal = M; bDirty = true; return bNew;
}
TSharedPtr<FSAGhost> FSASave::Ghost(int32 R, int32 C) const
{
	TArray<uint8> B; if (Off() || !FFileHelper::LoadFileToArray(B, *(Dir() / FString::Printf(TEXT("ghost_%d_%d.bin"), R, C)), FILEREAD_Silent)) return nullptr; TSharedPtr<FSAGhost> G = MakeShared<FSAGhost>(); if (G->Unpack(B) && FSACarSpec::Find(G->Car) >= 0) return G; UE_LOG(LogTemp, Warning, TEXT("SA_SAVE 幽灵车 %d_%d 损坏，已忽略"), R, C); return nullptr;
}
bool FSASave::PutGhost(int32 R, int32 C, const FSAGhost& G) const
{
	if (Off() || G.K.Num() < 2) return false; TArray<uint8> B; G.Pack(B); if (B.Num() > FSAGhost::MaxBytes) { UE_LOG(LogTemp, Warning, TEXT("SA_SAVE 幽灵车过长，不保存（%d 字节）"), B.Num()); return false; }
	const bool b = Swap(Dir() / FString::Printf(TEXT("ghost_%d_%d.bin"), R, C), [&](const FString& F) { return FFileHelper::SaveArrayToFile(B, *F); }, false); UE_LOG(LogTemp, Display, TEXT("SA_SAVE 幽灵车 %d_%d %d 帧 %d 字节"), R, C, G.K.Num(), B.Num()); return b;
}
