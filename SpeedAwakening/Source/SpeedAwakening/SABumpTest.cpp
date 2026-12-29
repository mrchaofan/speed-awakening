// 路面平整度普查（仅开发版）：-SABump=输入 -SABumpOut=输出。输入为每条路的左右边线行，引擎里按 10 cm 方格向下打射线，
// 记录实际参与碰撞的面高；相邻格高差超过阈值、或在保险杠高度横扫碰到东西都写出来。
#include "CoreMinimal.h"
#if !UE_BUILD_SHIPPING
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "Async/ParallelFor.h"
#include "Misc/FileHelper.h"
#include "CollisionQueryParams.h"
bool SABumpRun(UWorld* W, const AActor* Skip)
{
	FString In, Out; if (!FParse::Value(FCommandLine::Get(), TEXT("SABump="), In)) return false; FParse::Value(FCommandLine::Get(), TEXT("SABumpOut="), Out);
	TArray<uint8> B; if (!FFileHelper::LoadFileToArray(B, *In)) { UE_LOG(LogTemp, Error, TEXT("SA_BUMP 读不到输入")); return true; }
	const int32 N = *reinterpret_cast<const int32*>(B.GetData()); const float* F = reinterpret_cast<const float*>(B.GetData() + 4);   // 每块 13 个数：编号 + 四角（左前 右前 左后 右后）xyz
	TArray<FString> Rows; Rows.SetNum(N); FCollisionQueryParams Pm(NAME_None, true, Skip); const double T0 = FPlatformTime::Seconds();
	auto Name = [](const FHitResult& H) { const auto* C = Cast<UStaticMeshComponent>(H.GetComponent()); return C ? GetNameSafe(C->GetStaticMesh()) : GetNameSafe(H.GetComponent()); };
	ParallelFor(N, [&](int32 K)
	{
		const float* Q = F + K * 13; auto V = [&](int32 I) { return FVector(Q[1 + I * 3], Q[2 + I * 3], Q[3 + I * 3]); }; const FVector A = V(0), C = V(1), D = V(2), E = V(3);
		const int32 Nx = FMath::Clamp(FMath::CeilToInt32(FVector::Dist2D(A, C) / 10), 2, 400), Ny = FMath::Clamp(FMath::CeilToInt32(FMath::Max(FVector::Dist2D(A, D), FVector::Dist2D(C, E)) / 10), 2, 200);
		TArray<float> Z; TArray<FString> Nm; Z.Init(-1e9f, (Nx + 1) * (Ny + 1)); Nm.SetNum(Z.Num()); FString S;
		auto Pt = [&](int32 X, int32 Y) { const float U = float(X) / Nx, W1 = float(Y) / Ny; return FMath::Lerp(FMath::Lerp(A, C, U), FMath::Lerp(D, E, U), W1); };
		for (int32 Y = 0; Y <= Ny; ++Y) for (int32 X = 0; X <= Nx; ++X)
		{
			const FVector P = Pt(X, Y); FHitResult H; const int32 I = Y * (Nx + 1) + X;
			if (W->LineTraceSingleByChannel(H, P + FVector(0, 0, 130), P - FVector(0, 0, 150), ECC_Vehicle, Pm)) { Z[I] = H.ImpactPoint.Z; Nm[I] = Name(H); } else S += FString::Printf(TEXT("H,%d,%.0f,%.0f,%.0f,0,,\n"), int32(Q[0]), P.X, P.Y, P.Z);
		}
		auto Cmp = [&](int32 X0, int32 Y0, int32 X1, int32 Y1, int32 Xm, int32 Ym)   // 与再前一格的坡差：真正的台阶，而不是坡
		{
			const int32 W1 = Nx + 1; const float a = Z[Ym * W1 + Xm], b = Z[Y0 * W1 + X0], c = Z[Y1 * W1 + X1]; if (a < -1e8f || b < -1e8f || c < -1e8f) return; const float J = (c - b) - (b - a);
			if (FMath::Abs(J) > 1.2f) { const FVector P = Pt(X0, Y0); S += FString::Printf(TEXT("%s,%d,%.0f,%.0f,%.1f,%.1f,%s,%s\n"), Y1 == Y0 ? TEXT("X") : TEXT("Y"), int32(Q[0]), P.X, P.Y, b, J, *Nm[Y0 * W1 + X0], *Nm[Y1 * W1 + X1]); }
		};
		for (int32 Y = 0; Y <= Ny; ++Y) for (int32 X = 1; X < Nx; ++X) Cmp(X, Y, X + 1, Y, X - 1, Y);
		for (int32 Y = 1; Y < Ny; ++Y) for (int32 X = 0; X <= Nx; ++X) Cmp(X, Y, X, Y + 1, X, Y - 1);
		// 保险杠高度：30 cm 与 90 cm 处沿路扫 20 cm 球
		for (int32 X = 6; X <= Nx - 6; X += 3) for (float Hh : { 32.f, 95.f })
		{
			const float z0 = Z[X], z1 = Z[Ny * (Nx + 1) + X]; if (z0 < -1e8f || z1 < -1e8f) continue; FVector P0 = Pt(X, 0), P1 = Pt(X, Ny); P0.Z = z0 + Hh; P1.Z = z1 + Hh; FHitResult H;
			if (W->SweepSingleByChannel(H, P0, P1, FQuat::Identity, ECC_Vehicle, FCollisionShape::MakeSphere(20), Pm)) S += FString::Printf(TEXT("S,%d,%.0f,%.0f,%.1f,%.0f,%s,%.2f\n"), int32(Q[0]), H.ImpactPoint.X, H.ImpactPoint.Y, H.ImpactPoint.Z, Hh, *Name(H), H.ImpactNormal.Z);
		}
		Rows[K] = MoveTemp(S);
	});
	FString All; for (const FString& R : Rows) All += R; FFileHelper::SaveStringToFile(All, *Out, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	UE_LOG(LogTemp, Display, TEXT("SA_BUMP 块 %d 输出 %d 字 用时 %.1fs"), N, All.Len(), FPlatformTime::Seconds() - T0); return true;
}
#endif
