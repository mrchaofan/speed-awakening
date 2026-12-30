// 连续昼夜：太阳、月光、天光、雾、曝光、后期、材质参数、路灯与车灯全部由“时刻”一个量决定。
// 三档（白天 14 时、黄昏 18 时、夜晚 22 时）正好落在关键帧上，取值与原来逐项相同；其余时刻做保单调插值，不越界、不来回摆。
#include "SACity.h"
#include "SAChassis.h"
#include "SAGameMode.h"
#include "SASettings.h"
#include "Camera/PlayerCameraManager.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "ProceduralMeshComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/SkyLight.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"

namespace sasky
{
	enum { Pitch, Yaw, Lux, SunR, SunG, SunB, Sky, Fog, FogR, FogG, FogB, Night, Wet, Bias, ShadowC, Leak, Contrast, LampK, NumV };
	struct FKeyH { float H, V[NumV]; };
	/** 太阳仰角为负表示在地平线上。4.9 时与 20.2 时光强为 0，太阳与月亮在这一刻换位，看不出跳变 */
	constexpr float Rise = 4.9f, Set = 20.2f, MoonPitch = -34.f, MoonYaw = 120.f, MoonLux = .42f;
	const FKeyH Keys[] = {
		{  4.0f, {   8.f, -20.f, 0.0f, 1.f, .42f, .20f, 2.2f, .017f, .030f, .032f, .048f, 1.f,  .85f, 1.35f, .8f, .08f, 1.10f, 1.f } },
		{  4.9f, {   6.f, -14.f, 0.0f, 1.f, .42f, .20f, 2.3f, .0165f, .050f, .056f, .086f, .92f, .80f, 1.30f, .8f, .08f, 1.10f, 1.f } },
		{  5.9f, {  -2.f,  -4.f, 4.2f, 1.f, .56f, .38f, 2.5f, .0165f, .170f, .200f, .270f, .56f, .68f, 1.12f, .8f, .09f, 1.08f, 1.f } },
		{  7.0f, { -13.f,   8.f, 6.2f, 1.f, .74f, .54f, 2.9f, .0160f, .360f, .410f, .490f, .16f, .56f,  .90f, .70f, .17f, 1.06f, .5f } },
		{  8.6f, { -25.f,  28.f, 5.9f, 1.f, .85f, .69f, 3.0f, .0138f, .450f, .520f, .590f, .01f, .43f,  .70f, .58f, .25f, 1.04f, 0.f } },
		{ 10.5f, { -40.f,  52.f, 5.6f, 1.f, .90f, .77f, 3.1f, .0122f, .490f, .560f, .610f, 0.f,  .36f,  .57f, .5f, .30f, 1.03f, 0.f } },
		{ 14.0f, { -46.f, 100.f, 5.2f, 1.f, .93f, .82f, 3.2f, .0120f, .500f, .570f, .620f, 0.f,  .35f,  .55f, .5f, .30f, 1.03f, 0.f } },   // 白天
		{ 16.4f, { -26.f, 130.f, 7.0f, 1.f, .74f, .52f, 2.9f, .0125f, .450f, .450f, .450f, .06f, .43f,  .72f, .62f, .21f, 1.06f, .15f } },
		{ 18.0f, { -11.f, 150.f, 9.0f, 1.f, .55f, .26f, 2.4f, .0130f, .360f, .260f, .210f, .45f, .55f,  .95f, .8f, .08f, 1.10f, 1.f } },   // 黄昏
		{ 19.2f, {  -1.f, 162.f, 7.0f, 1.f, .44f, .20f, 2.3f, .0150f, .150f, .120f, .135f, .80f, .70f, 1.15f, .8f, .08f, 1.10f, 1.f } },
		{ 20.2f, {   6.f, 171.f, 0.0f, 1.f, .40f, .18f, 2.2f, .0165f, .050f, .050f, .078f, .96f, .81f, 1.30f, .8f, .08f, 1.10f, 1.f } },
		{ 21.2f, {   8.f, 180.f, 0.0f, 1.f, .40f, .18f, 2.2f, .0170f, .030f, .032f, .048f, 1.f,  .85f, 1.35f, .8f, .08f, 1.10f, 1.f } },   // 夜晚，一直到次日 4 时
	};
	constexpr int32 NumK = UE_ARRAY_COUNT(Keys);
	/** 保单调三次插值（Fritsch–Carlson）：关键帧处取值精确，斜率连续 */
	void Mood(float H, float* Out)
	{
		if (H <= Keys[0].H || H >= Keys[NumK - 1].H) { FMemory::Memcpy(Out, H <= Keys[0].H ? Keys[0].V : Keys[NumK - 1].V, sizeof(float) * NumV); return; }
		int32 I = 0; while (I < NumK - 2 && H >= Keys[I + 1].H) ++I; const float Dx = Keys[I + 1].H - Keys[I].H, U = (H - Keys[I].H) / Dx;
		for (int32 C = 0; C < NumV; ++C)
		{
			auto Slope = [C](int32 A) { return (Keys[A + 1].V[C] - Keys[A].V[C]) / (Keys[A + 1].H - Keys[A].H); };
			auto Tan = [&](int32 A) { if (A == 0 || A == NumK - 1) return 0.f; const float P = Slope(A - 1), Q = Slope(A); return P * Q <= 0 ? 0.f : 2 * P * Q / (P + Q); };
			const float A = Keys[I].V[C], B = Keys[I + 1].V[C], U2 = U * U, U3 = U2 * U; Out[C] = (2 * U3 - 3 * U2 + 1) * A + (U3 - 2 * U2 + U) * Dx * Tan(I) + (3 * U2 - 2 * U3) * B + (U3 - U2) * Dx * Tan(I + 1);
		}
	}
	/** 大雾时段（用户决定 103）：只在 4:00–10:00 起雾，4:00→4:48 渐入、9:12→10:00 渐出；其余时刻只留 5% 的薄大气透视，画面通透 */
	inline float FogWindow(float H) { return FMath::SmoothStep(4.f, 4.8f, H) * (1.f - FMath::SmoothStep(9.2f, 10.f, H)); }
	/** 分层雾（用户决定 104）：雾要挂在一定高度以上——参考高度 FogRefZ 米处密度等于时刻曲线的 V[Fog]，每升高 FogDoub 米翻一倍；低处（约 25 m）只剩 3%，100 m 约 20%，170 m 等于设定值，250 m 约 6 倍、楼顶没入雾中。
	    引擎公式 密度(z) = 密度0 × 2^(-衰减×(z-高度)/1000)（z 厘米，衰减 = FogHeightFalloff/1000），随高度增强必须取负的 FogHeightFalloff；雾窗之外回到原来的 +0.055 平雾、只剩 5% 薄大气透视。 */
	constexpr float FogRefZ = 170.f, FogDoub = 30.f, FogFallFlat = .055f, FogFallLift = -10.f / FogDoub;
}

void ASACity::SetTime(ESATime T) { static const float At[] = { 14.f, 18.f, 22.f }; FogV = FLinearColor(-1, -1, -1, 0); SetHour(At[int32(T)]); }

/** 灯头的强度与颜色。白天只有站房背后的深街亮着（230 cd 偏白），入夜全部渐亮到 420 cd 暖色 */
bool ASACity::DeepLamp(int32 I) const { return Lamps[I].Z > 5800.f && Lamps[I].SizeSquared2D() < FMath::Square(11000.f); }
void ASACity::LightLamp(int32 I)
{
	USpotLightComponent* L = Pool[I]; const bool bDeep = PoolAt.IsValidIndex(I) && Lamps.IsValidIndex(PoolAt[I]) && DeepLamp(PoolAt[I]);
	L->SetIntensity(bDeep || LampF >= 1 || LampF <= 0 ? FMath::Lerp(230.f, 420.f, LampF) : 420.f * LampF); L->SetLightColor(FMath::Lerp(FLinearColor(1.f, .90f, .76f), FLinearColor(1.f, .66f, .34f), LampF));
	if (RedR > 0 && LampF > 0 && PoolAt.IsValidIndex(I) && Lamps.IsValidIndex(PoolAt[I]) && FVector::DistSquared2D(Lamps[PoolAt[I]], RedP) < RedR * RedR) { if (RedZ < 0) L->SetLightColor(FLinearColor(1.f, .03f, .015f)); L->SetIntensity(L->Intensity * FMath::Abs(RedZ)); RedLit += RedZ <= -1; OutLit += RedZ == 0; }
}
void ASACity::Redden(float Dt)
{
	const float Was = RedR, Wz = RedZ; RedR = FMath::FInterpConstantTo(RedR, RedGoal, Dt, 17000.f);   // 250 m 用 1.5 秒
	if (RedR <= 0) RedZ = 1; else if (RedMode != Flick) RedZ = FMath::FInterpConstantTo(RedZ, RedMode == Dark ? 0.f : -1.f, Dt, 6.f);   // 熄灭 0.17 秒，熄灭后变红 0.17 秒
	else { if ((FlickT -= Dt) <= 0) { bFlickOn = !bFlickOn; FlickT = bFlickOn ? FMath::FRandRange(.26f, 1.1f) : FMath::FRandRange(.09f, .2f); FlickN += !bFlickOn; } RedZ = FMath::FInterpConstantTo(RedZ, bFlickOn ? 1.f : .04f, Dt, 14.f); }   // 忽明忽暗，长短不一；一明一暗至少 0.35 秒，每秒不超过 3 次（WCAG 2.3.1 防光敏性癫痫的上限）
	if (RedR == Was && RedZ == Wz) return; RedLit = OutLit = 0; for (int32 I = 0; I < Pool.Num(); ++I) LightLamp(I);
	if (!RedMpc) RedMpc = LoadObject<UMaterialParameterCollection>(nullptr, TEXT("/Game/Ghost/MPC_Ghost.MPC_Ghost")); if (RedMpc) if (auto* P = GetWorld()->GetParameterCollectionInstance(RedMpc)) P->SetVectorParameterValue(TEXT("Red"), FLinearColor(RedP.X, RedP.Y, RedZ, RedR));
}

/** 0~24 任意时刻。可以每帧调用：方向光只改朝向与强度；雾、天光、后期、材质参数变化足够大才写，避免每帧重建渲染状态 */
void ASACity::SetHour(float H)
{
	using namespace sasky; H = FMath::Fmod(H, 24.f); if (H < 0) H += 24.f; Hour = H; float V[NumV]; Mood(H, V);
	if (Rain > 0) { const float K = Rain, Lm = V[FogR] * .3f + V[FogG] * .55f + V[FogB] * .15f; V[Lux] *= 1 - .84f * K; V[SunR] = FMath::Lerp(V[SunR], .90f, K); V[SunG] = FMath::Lerp(V[SunG], .95f, K); V[SunB] = FMath::Lerp(V[SunB], 1.f, K); V[sasky::Sky] *= 1 - .22f * K; V[Fog] *= 1 + 1.3f * K; V[FogR] = FMath::Lerp(V[FogR], Lm * .80f, K); V[FogG] = FMath::Lerp(V[FogG], Lm * .86f, K); V[FogB] = FMath::Lerp(V[FogB], Lm * .94f, K); V[Bias] += .22f * K * (1 - V[Night]); V[Contrast] -= .03f * K; }
	V[sasky::Wet] = FMath::Lerp(V[sasky::Wet], 1.f, this->Wet);
	const float FogW = sasky::FogWindow(H), FogFall = FMath::Lerp(sasky::FogFallFlat, sasky::FogFallLift, FogW);   // 大雾只在 4–10 时（雨天的雾同样受此限制）；窗内切到分层雾
	V[Fog] *= FMath::Lerp(.05f, FMath::Pow(2.f, -sasky::FogRefZ / sasky::FogDoub), FogW);                            // 分层雾：FogRefZ 处仍是 V[Fog]，折算到高度 0 的密度
	const bool bMoon = H < Rise || H >= Set; const float Ml = MoonLux * (H < 12 ? FMath::SmoothStep(0.f, 1.f, (Rise - H) / .8f) : FMath::SmoothStep(0.f, 1.f, (H - Set) / 1.f));
	UWorld* W = GetWorld(); if (!Sun.Num()) { for (TActorIterator<ADirectionalLight> I(W); I; ++I) Sun.Add(*I); for (TActorIterator<ASkyLight> I(W); I; ++I) SkyL.Add(*I); for (TActorIterator<AExponentialHeightFog> I(W); I; ++I) FogA.Add(*I); for (TActorIterator<APostProcessVolume> I(W); I; ++I) Post.Add(*I); }   // 地图里的后期体积不止一个，必须全部写
	const FRotator R = bMoon ? FRotator(MoonPitch, MoonYaw, 0) : FRotator(V[Pitch], V[Yaw], 0); const FLinearColor Lc = bMoon ? FLinearColor(.48f, .64f, 1.f) : FLinearColor(V[SunR], V[SunG], V[SunB]);
	for (const auto& X : Sun) if (X.IsValid()) { auto* L = X->GetLightComponent(); L->SetIntensity(bMoon ? Ml : V[Lux]); L->SetLightColor(Lc); if (!X->GetActorRotation().Equals(R, .001)) X->SetActorRotation(R); }
	for (const auto& X : SkyL) if (X.IsValid() && !FMath::IsNearlyEqual(X->GetLightComponent()->Intensity, V[sasky::Sky], .0005f)) X->GetLightComponent()->SetIntensity(V[sasky::Sky]);
	if (const FLinearColor C(V[FogR], V[FogG], V[FogB]); FMath::Abs(FogV.R - C.R) + FMath::Abs(FogV.G - C.G) + FMath::Abs(FogV.B - C.B) + FMath::Abs(FogV.A - V[Fog]) * 20 > .0015f || FMath::Abs(FogFallV - FogFall) > 1e-4f) { FogV = C; FogV.A = V[Fog]; FogFallV = FogFall; for (const auto& X : FogA) if (X.IsValid()) { X->GetComponent()->SetFogDensity(V[Fog]); X->GetComponent()->SetFogInscatteringColor(C); X->GetComponent()->SetFogHeightFalloff(FogFall); } }
	for (const auto& X : Post) if (X.IsValid()) { auto& S = X->Settings; S.bOverride_AutoExposureBias = S.bOverride_LocalExposureShadowContrastScale = S.bOverride_LumenSkylightLeaking = S.bOverride_ColorContrast = true; S.AutoExposureBias = V[Bias]; S.LocalExposureShadowContrastScale = V[ShadowC]; S.LumenSkylightLeaking = V[Leak]; S.ColorContrast = FVector4(1, 1, 1, 1) * V[Contrast]; }
	if (Params) if (auto* P = W->GetParameterCollectionInstance(Params)) { P->SetScalarParameterValue(TEXT("Night"), V[Night]); P->SetScalarParameterValue(TEXT("Wet"), V[sasky::Wet]); }
	LampF = V[LampK]; const bool bOn = LampF > .001f; if (bOn != bLamps) { bLamps = bOn; for (USpotLightComponent* L : Pool) L->SetVisibility(bLamps); } for (int32 I = 0; I < Pool.Num(); ++I) LightLamp(I);
	for (USpotLightComponent* L : BeamL) L->SetIntensity(1.7f * LampF);
}

// ---------------------------------------------------------------- 天气

const TCHAR* ASACity::SkyName(ESky S) { return S == ESky::Rain ? TEXT("小雨") : S == ESky::After ? TEXT("雨后积水") : TEXT("晴"); }
/** 设置：0 晴 1 小雨 2 雨后 3 多变。干燥是原来的画面，一项都不改。抓地：湿透时是干路的 80%，雨停后积水慢慢退，约 88% */
void ASACity::Weather(float Dt)
{
	static int32 Force = -2; if (Force == -2) { Force = -1; FParse::Value(FCommandLine::Get(), TEXT("SAWeather="), Force); } const ASAGameMode* G = GetWorld()->GetAuthGameMode<ASAGameMode>(); const bool bFilm = G && G->bAttract; const int32 W = Force >= 0 ? Force : FSASettings::Auto() ? 0 : FSASettings::Get().Weather;
	if (W != SkyPick) { const bool bFirst = SkyPick < 0; SkyPick = W; SkyT = 200; Sky = W == 1 ? ESky::Rain : W == 2 ? ESky::After : ESky::Dry; if (bFirst || bFilm) { Rain = Sky == ESky::Rain; Wet = Sky == ESky::Rain ? 1 : Sky == ESky::After ? .6f : 0; SetHour(Hour); } }
	if (W == 3 && !bFilm && (SkyT -= Dt) < 0) { Sky = Sky == ESky::Dry ? ESky::Rain : Sky == ESky::Rain ? ESky::After : ESky::Dry; SkyT = Sky == ESky::Dry ? FMath::FRandRange(180.f, 360.f) : FMath::FRandRange(120.f, 220.f); }
	const float R0 = Rain, W0 = Wet; if (bFilm) Rain = Wet = 0; else { Rain = FMath::FInterpConstantTo(Rain, Sky == ESky::Rain ? 1.f : 0.f, Dt, 1 / 14.f); const float Wt = Sky == ESky::Rain ? 1 : Sky == ESky::After ? .6f : 0; Wet = FMath::FInterpConstantTo(Wet, Wt, Dt, Wt > Wet ? 1 / 25.f : 1 / 80.f); }
	if (R0 != Rain || W0 != Wet) SetHour(Hour); USAChassis::RoadGrip = 1 - .20f * Wet; RainMesh(Dt);
}
/** 雨丝：三层圆筒套着镜头，轴线对准雨滴相对镜头的速度，车越快雨丝越平、越长。头顶有遮挡时淡出 */
void ASACity::RainMesh(float Dt)
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (Rain <= .001f || !PC || !PC->PlayerCameraManager || !FApp::CanEverRender()) { if (RainC && RainC->IsVisible()) RainC->SetVisibility(false); if (Rain > 0 && PC) Cover = 0; return; }
	if (!RainC)
	{
		UMaterialInterface* Mt = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Race/M_Rain.M_Rain")); if (!Mt) return; RainC = NewObject<UProceduralMeshComponent>(this); RainC->SetMobility(EComponentMobility::Movable); RainC->SetUsingAbsoluteLocation(true); RainC->SetUsingAbsoluteRotation(true); RainC->SetupAttachment(RootComponent); RainC->SetCollisionEnabled(ECollisionEnabled::NoCollision); RainC->SetCastShadow(false); RainC->bReceivesDecals = false; RainC->SetAffectDynamicIndirectLighting(false); RainC->RegisterComponent();
		TArray<FVector> V, N; TArray<FVector2D> U; TArray<FColor> C; TArray<int32> F; int32 L = 0; for (float Rd : { 260.f, 560.f, 1200.f }) { const int32 Sg = 28; const float H = Rd * 3.2f, Rep = FMath::RoundToFloat(2 * PI * Rd / (7 + 3.5f * L)); for (int32 J = 0; J < 4; ++J) { const float Z = FMath::Lerp(-H, H, J / 3.f); for (int32 I = 0; I <= Sg; ++I) { const float A = 2 * PI * I / Sg; V.Add(FVector(FMath::Cos(A) * Rd, FMath::Sin(A) * Rd, Z)); N.Add(FVector::UpVector); U.Add(FVector2D(Rep * I / Sg + L * 1000, Z / 100)); C.Add(FColor(J == 0 || J == 3 ? 0 : 255, 90 * L, 0, 255)); } } const int32 B = L * 4 * (Sg + 1); for (int32 J = 0; J < 3; ++J) for (int32 I = 0; I < Sg; ++I) { const int32 A = B + J * (Sg + 1) + I; F.Append({ A, A + 1, A + Sg + 1, A + 1, A + Sg + 2, A + Sg + 1 }); } ++L; }
		RainC->CreateMeshSection(0, V, F, N, U, C, TArray<FProcMeshTangent>(), false); RainM = UMaterialInstanceDynamic::Create(Mt, this); RainC->SetMaterial(0, RainM); RainC->SetBoundsScale(3);
	}
	const FVector P = PC->PlayerCameraManager->GetCameraLocation(); FVector Cv = FVector::ZeroVector; if (const APawn* X = PC->GetPawn(); X && FVector::DistSquared(X->GetActorLocation(), P) < FMath::Square(2500.)) Cv = X->GetVelocity();
	if ((CoverT -= Dt) < 0) { CoverT = .15f; FHitResult H; const bool b = GetWorld()->LineTraceSingleByChannel(H, P + FVector(0, 0, 160), P + FVector(0, 0, 6000), ECC_Visibility, FCollisionQueryParams(NAME_None, false, PC->GetPawn())); CoverGoal = b ? 1.f : 0.f; } Cover = FMath::FInterpConstantTo(Cover, CoverGoal, Dt, 3.f);
	const FVector Rel = FVector(-60, 40, -650) - Cv; const float Sp = float(Rel.Size()) / 100; RainPh = FMath::Fmod(RainPh + Sp * Dt * .5f, 4096.f); RainC->SetVisibility(true); RainC->SetWorldLocationAndRotation(P, FRotationMatrix::MakeFromZ(-Rel).Rotator());
	RainM->SetScalarParameterValue(TEXT("Amt"), Rain * (1 - Cover)); RainM->SetScalarParameterValue(TEXT("Ph"), RainPh); RainM->SetScalarParameterValue(TEXT("Ln"), FMath::Clamp(Sp * .016f, .10f, .55f));
}

/** P 周围 260 m 是否已全部换成全细节 */
bool ASACity::Ready(const FVector& P) const
{
	if (PopH && PopH->IsLoadingInProgress()) return false; for (const auto& [K, T] : Tiles) if (!T.bCorridor && TileDist(K, P) < 26000.f && (!T.bNear || Queue.ContainsByPredicate([&](const TPair<FIntPoint, int32>& Q) { return Q.Key == K; }))) return false; return true;
}
