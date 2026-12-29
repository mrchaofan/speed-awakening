#include "SAGarage.h"
#include "SAChassis.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

const TArray<FSACarSpec>& FSACarSpec::All()
{
	static TArray<FSACarSpec> A; if (A.Num()) return A;
	FString S; TArray<TSharedPtr<FJsonValue>> J; FFileHelper::LoadFileToString(S, *(FPaths::ProjectContentDir() / TEXT("Data/cars.json"))); FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(S), J);
	for (const auto& V : J)
	{
		const TSharedPtr<FJsonObject> O = V->AsObject(); FSACarSpec& C = A.AddDefaulted_GetRef(); auto N = [&](const TCHAR* K) { return float(O->GetNumberField(FStringView(K))); }; auto Str = [&](const TCHAR* K) { return O->GetStringField(FStringView(K)); };
		C.Id = Str(TEXT("id")); C.Name = Str(TEXT("name")); C.Code = Str(TEXT("code")); C.Years = Str(TEXT("years")); C.Engine = Str(TEXT("engine")); C.Drive = Str(TEXT("drive")); C.Power = N(TEXT("power")); C.Torque = N(TEXT("torque")); C.Mass = N(TEXT("mass")); C.PopX = N(TEXT("popx")); C.PopZ = N(TEXT("popz")); C.L = N(TEXT("L")); C.W = N(TEXT("W")); C.H = N(TEXT("H")); C.Pop = N(TEXT("pop"));
		auto V3 = [&](const TCHAR* K) { const auto& Q = O->GetArrayField(FStringView(K)); return FVector(Q[0]->AsNumber(), Q[1]->AsNumber(), Q[2]->AsNumber()); }; C.Head = V3(TEXT("head")); C.Tail = V3(TEXT("tail")); C.Color = FLinearColor(V3(TEXT("color")));
		const auto& W = O->GetArrayField(TEXT("wheels")); for (int32 I = 0; I < 2; ++I) { const auto X = W[I]->AsObject(); C.Wx[I] = X->GetNumberField(TEXT("x")); C.Wy[I] = X->GetNumberField(TEXT("y")); C.Wr[I] = X->GetNumberField(TEXT("r")); C.Ww[I] = X->GetNumberField(TEXT("w"));
			if (X->HasField(TEXT("bump_m"))) C.BumpM[I] = X->GetNumberField(TEXT("bump_m"));
		}
		for (const auto& X : O->GetArrayField(TEXT("parts"))) C.Parts.Add(X->AsString());
		const TArray<TSharedPtr<FJsonValue>>* MeshNames = nullptr;
		C.bHasPartMeshes = O->TryGetArrayField(TEXT("part_meshes"), MeshNames);
		if (C.bHasPartMeshes) for (const auto& X : *MeshNames) C.PartMeshes.Add(X->AsString());
		const TArray<TSharedPtr<FJsonValue>>* Hs; if (O->TryGetArrayField(TEXT("hinges"), Hs)) for (const auto& X : *Hs) { const auto Q = X->AsObject(); const auto& A3 = Q->GetArrayField(TEXT("p")); const auto& B3 = Q->GetArrayField(TEXT("axis")); C.Hinges.Add(Q->GetStringField(TEXT("name")), { FVector(A3[0]->AsNumber(), -A3[1]->AsNumber(), A3[2]->AsNumber()) * 100, FVector(-B3[0]->AsNumber(), B3[1]->AsNumber(), -B3[2]->AsNumber()), float(FMath::DegreesToRadians(Q->GetNumberField(TEXT("deg")))) }); }   // 车坐标是右手系，这里换成 UE 左手系
		const TArray<TSharedPtr<FJsonValue>>* Links = nullptr;
		if (O->TryGetArrayField(TEXT("links"), Links))
		{
			for (const auto& X : *Links)
			{
				const auto Q = X->AsObject();
				const FString Child = Q->GetStringField(TEXT("child")), Parent = Q->GetStringField(TEXT("parent"));
				if (C.Parts.Contains(Child) && C.Parts.Contains(Parent) && Child != Parent) C.Parents.Add(Child, Parent);
				else UE_LOG(LogTemp, Error, TEXT("SA_CAR 无效父子关系 %s %s → %s"), *C.Id, *Child, *Parent);
			}
		}
		else // 兼容旧版清单
		{
			C.Parents.Add(TEXT("MirrorL"), TEXT("DoorL"));
			C.Parents.Add(TEXT("MirrorR"), TEXT("DoorR"));
			for (const FString& Part : C.Parts) if (Part.StartsWith(TEXT("Spoiler"))) C.Parents.Add(Part, TEXT("Trunk"));
		}
		const TSharedPtr<FJsonObject>* Moves = nullptr;
		if (O->TryGetObjectField(TEXT("explode"), Moves))
		{
			for (const FString& PartName : C.Parts)
			{
				if (!(*Moves)->HasField(FStringView(PartName))) continue;
				const auto& D = (*Moves)->GetArrayField(FStringView(PartName));
				if (D.Num() == 3) C.Explosion.Add(PartName, FVector(D[0]->AsNumber(), -D[1]->AsNumber(), D[2]->AsNumber()));
			}
		}
		if (C.Pop > 0 && !C.Hinges.Contains(TEXT("PopUp")))
			C.Hinges.Add(TEXT("PopUp"), {FVector(C.PopX * 100., 0, C.PopZ * 100.), FVector(0, 1, 0), -FMath::DegreesToRadians(C.Pop)});

	}
	if (!A.Num()) UE_LOG(LogTemp, Error, TEXT("SA_CAR cars.json 读取失败")); return A;
}
int32 FSACarSpec::Find(const FString& Id) { for (int32 I = 0; I < All().Num(); ++I) if (All()[I].Id == Id) return I; return INDEX_NONE; }

namespace
{
	struct FPaint { const TCHAR* N; FLinearColor C; };
	const FPaint Paints[] = { { TEXT("原厂色"), FLinearColor::White }, { TEXT("雪白"), { .78f, .78f, .77f } }, { TEXT("钛银"), { .42f, .43f, .45f } }, { TEXT("枪灰"), { .10f, .105f, .115f } }, { TEXT("曜黑"), { .008f, .009f, .011f } }, { TEXT("正红"), { .48f, .010f, .008f } }, { TEXT("暗酒红"), { .13f, .006f, .012f } }, { TEXT("湾岸蓝"), { .015f, .07f, .36f } }, { TEXT("午夜紫"), { .055f, .015f, .13f } }, { TEXT("赛车绿"), { .010f, .075f, .040f } }, { TEXT("琥珀橙"), { .66f, .13f, .008f } }, { TEXT("明黄"), { .70f, .42f, .010f } }, { TEXT("雾青"), { .14f, .33f, .34f } } };
	struct FRim { const TCHAR *Id, *N; };
	const FRim Rims[] = { { TEXT(""), TEXT("原厂") }, { TEXT("multi11"), TEXT("十一辐") }, { TEXT("star5"), TEXT("五星") }, { TEXT("wide5"), TEXT("宽五辐") }, { TEXT("cup5"), TEXT("杯赛五辐") }, { TEXT("wata8"), TEXT("八辐") }, { TEXT("twin6"), TEXT("六组双辐") }, { TEXT("twin5"), TEXT("五组双辐") }, { TEXT("twin7"), TEXT("七组双辐") }, { TEXT("mesh"), TEXT("网辐") }, { TEXT("y5"), TEXT("Y 形五辐") }, { TEXT("steel"), TEXT("钢圈") }, { TEXT("turbine"), TEXT("涡轮扇叶") }, { TEXT("volvo5"), TEXT("五组分叉辐") } };
	const float Stances[] = { 0.f, 2.f, 4.f };
	FVector DirOf(const FString& N)   // 分解方向（米，UE 轴：x 车头，y 右）
	{
		const float S = N.EndsWith(TEXT("L")) ? -1.f : 1.f;
		if (N == TEXT("BumperF")) return { 1.15f, 0, .15f }; if (N == TEXT("Lip_cf")) return { 1.55f, 0, .05f }; if (N == TEXT("BumperR")) return { -1.15f, 0, .15f }; if (N == TEXT("Diff_cf")) return { -1.55f, 0, .05f };
		if (N == TEXT("LampF")) return { .62f, 0, .42f }; if (N == TEXT("PopUp")) return { .45f, 0, .75f }; if (N == TEXT("LampR")) return { -.62f, 0, .42f }; if (N.StartsWith(TEXT("Hood"))) return { .35f, 0, 1.05f }; if (N == TEXT("Engine")) return { .12f, 0, .72f }; if (N == TEXT("Trunk")) return { -.45f, 0, 1.0f }; if (N.StartsWith(TEXT("Spoiler"))) return { -.75f, 0, 1.35f };
		if (N.StartsWith(TEXT("Fender"))) return { .30f, S * .85f, .22f }; if (N.StartsWith(TEXT("DoorR")) && N.Len() == 6) return { -.12f, S * 1.15f, .22f }; if (N.StartsWith(TEXT("Door"))) return { .06f, S * 1.15f, .22f }; if (N.StartsWith(TEXT("Skirt"))) return { 0, N == TEXT("Skirt_cf") ? 0.f : S * .8f, .02f }; if (N.StartsWith(TEXT("Mirror"))) return { .10f, S * 1.45f, .35f };
		if (N == TEXT("Glass")) return { 0, 0, 1.35f }; if (N == TEXT("Interior")) return { 0, 0, .16f }; if (N == TEXT("Body")) return { 0, 0, .75f }; if (N == TEXT("Floor")) return { 0, 0, .06f }; return FVector::ZeroVector;
	}
}

const TCHAR* USACarBody::SlotName(int32 S) { static const TCHAR* N[] = { TEXT("车漆"), TEXT("轮毂"), TEXT("尾翼"), TEXT("引擎盖"), TEXT("前铲"), TEXT("侧裙"), TEXT("扩散器"), TEXT("车高") }; return N[S]; }
TArray<FString> USACarBody::SpoilerOpts() const { TArray<FString> O; const auto& Q = Spec().Parts; if (Q.Contains(TEXT("Spoiler"))) O.Add(TEXT("Spoiler")); O.Add(TEXT("")); if (Q.Contains(TEXT("Spoiler_duck"))) O.Add(TEXT("Spoiler_duck")); if (Q.Contains(TEXT("Spoiler_gt"))) O.Add(TEXT("Spoiler_gt")); return O; }
int32 USACarBody::NumOpt(int32 S) const { switch (S) { case Slot_Paint: return UE_ARRAY_COUNT(Paints); case Slot_Wheel: return UE_ARRAY_COUNT(Rims); case Slot_Spoiler: return SpoilerOpts().Num(); case Slot_Hood: return Spec().Parts.Contains(TEXT("Engine")) ? 3 : 2; case Slot_Stance: return 3; default: return 2; } }
FString USACarBody::OptName(int32 S, int32 V) const
{
	if (S == Slot_Paint) return Paints[V].N; if (S == Slot_Wheel) return Rims[V].N; if (S == Slot_Hood) return V == 0 ? TEXT("原厂") : V == 1 ? TEXT("碳纤维") : TEXT("拆下（露出机舱）"); if (S == Slot_Stance) return V == 0 ? TEXT("原厂") : V == 1 ? TEXT("降低 20 mm") : TEXT("降低 40 mm");
	if (S == Slot_Spoiler) { const FString N = SpoilerOpts()[V]; return N == TEXT("Spoiler") ? TEXT("原厂") : N.IsEmpty() ? TEXT("无") : N == TEXT("Spoiler_gt") ? TEXT("GT 高翼") : TEXT("鸭尾"); } return V ? TEXT("碳纤维") : TEXT("无");
}
float USACarBody::Drop() const { return Stances[Kit[Slot_Stance]]; }

UStaticMeshComponent* USACarBody::Make(const FString& Mesh, bool bCarbon)
{
	UStaticMesh* S = LoadObject<UStaticMesh>(nullptr, *(TEXT("/Game/Cars/Meshes/") + Mesh + TEXT(".") + Mesh), nullptr, LOAD_NoWarn | LOAD_Quiet); if (!S) return nullptr;
	UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this); C->SetMobility(EComponentMobility::Movable); C->SetupAttachment(this); C->SetStaticMesh(S); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); if (Mesh.StartsWith(TEXT("KG_"))) C->SetCastShadow(false);
	for (int32 I = 0; I < C->GetNumMaterials(); ++I)
	{
		UMaterialInterface* M = C->GetMaterial(I); if (!M) continue; const FString N = M->GetName(); if (!N.StartsWith(TEXT("M_Car"))) continue;
		TObjectPtr<UMaterialInstanceDynamic>& D = Mid.FindOrAdd(FName(*(N + (bCarbon ? TEXT("_cb") : TEXT(""))))); if (!D) D = UMaterialInstanceDynamic::Create(M, this); C->SetMaterial(I, D);
	}
	C->SetEvaluateWorldPositionOffset(false); C->RegisterComponent(); Own.Add(C); return C;
}

TArray<FString> USACarBody::Wanted() const
{
	TArray<FString> W; for (const FString& N : Spec().Parts) if (!N.Contains(TEXT("_")) && N != TEXT("Spoiler") && N != TEXT("Hood") && N != TEXT("Engine")) W.Add(N);
	if (const FString S = SpoilerOpts()[Kit[Slot_Spoiler]]; !S.IsEmpty()) W.Add(S); W.Add(Kit[Slot_Hood] == 0 ? TEXT("Hood") : Kit[Slot_Hood] == 1 ? TEXT("Hood#cb") : TEXT("")); if (Spec().Parts.Contains(TEXT("Engine"))) W.Add(TEXT("Engine"));
	if (Kit[Slot_Lip]) W.Add(TEXT("Lip_cf")); if (Kit[Slot_Skirt]) W.Add(TEXT("Skirt_cf")); if (Kit[Slot_Diff]) { W.Remove(TEXT("Diffuser")); W.Add(TEXT("Diff_cf")); } W.Remove(TEXT(""));
	// 拆前翻罩时连同附着件取下。碳纤维换件保留同一套灯座和铰链。
	const FSACarSpec& Model = Spec();
	if (Kit[Slot_Hood] == 2) W.RemoveAll([&](const FString& Name) {
		const FString* Parent = Model.Parents.Find(Name);
		for (int32 I = 0; Parent && I < Model.Parents.Num(); ++I)
		{
			if (*Parent == TEXT("Hood")) return true;
			Parent = Model.Parents.Find(*Parent);
		}
		return false;
	});
	return W;
}

void USACarBody::Apply(bool bAnim)
{
	const FSACarSpec& S = Spec(); const TArray<FString> W = Wanted(); auto Kill = [&](UStaticMeshComponent* C) { if (C) { Own.Remove(C); C->DestroyComponent(); } };
	for (int32 I = P.Num() - 1; I >= 0; --I) if (!W.Contains(P[I].Name)) { for (UStaticMeshComponent* C : P[I].C) Kill(C); P.RemoveAt(I); }
	for (const FString& N : W)
	{
		if (P.ContainsByPredicate([&](const FPart& X) { return X.Name == N; })) continue; const bool bCb = N.EndsWith(TEXT("#cb")); const FString B = bCb ? N.LeftChop(3) : N; FPart X; X.Name = N; const FVector* Dir = S.Explosion.Find(B);
		X.Dir = (Dir ? *Dir : DirOf(B)) * 100.f;
		const FString* Current = &B;
		for (int32 Depth = 0; Current && Depth <= S.Parents.Num(); ++Depth)
		{
			if (const auto* H = S.Hinges.Find(*Current))
				X.Motion.Add(FJoint{*H, *Current == TEXT("PopUp")});
			Current = S.Parents.Find(*Current);
		}
		if (Current) UE_LOG(LogTemp, Error, TEXT("SA_CAR 循环安装关系 %s %s"), *S.Id, *B);
		 X.Off = bAnim ? 1.f : 0.f; X.Delay = FMath::Frac(P.Num() * .618f) * .45f;
		auto AttachPartMesh = [&](const FString& MeshName, bool bCarbon)
		{
			if (S.bHasPartMeshes && !S.PartMeshes.Contains(MeshName)) return;
			if (auto* C = Make(MeshName, bCarbon)) X.C.Add(C);
			else if (S.bHasPartMeshes) UE_LOG(LogTemp, Warning, TEXT("SA_CAR 缺网格 %s"), *MeshName);
		};
		AttachPartMesh(TEXT("K_") + S.Id + TEXT("_") + B, bCb);
		AttachPartMesh(TEXT("KG_") + S.Id + TEXT("_") + B, false);
		if (!X.C.Num()) UE_LOG(LogTemp, Warning, TEXT("SA_CAR 缺零件 %s %s"), *S.Id, *B);
		P.Add(MoveTemp(X));
	}
	const FString Rim = Rims[Kit[Slot_Wheel]].Id; const FString Tag = S.Id + Rim; if (!Wh.Num() || !Wh[0] || Wh[0]->ComponentTags.Num() == 0 || Wh[0]->ComponentTags[0] != FName(*Tag))
	{
		for (auto& C : Wh) Kill(C); for (auto& C : Cal) Kill(C); Wh.Reset(); Cal.Reset(); WhOff = bAnim ? 1.f : 0.f;
		for (int32 I = 0; I < 4; ++I)
		{
			const int32 A = I / 2; const TCHAR* T = A ? TEXT("R") : TEXT("F"); auto* C = Make(Rim.IsEmpty() ? TEXT("KW_") + S.Id + TEXT("_") + T : TEXT("KW_") + Rim, false); auto* B = Make(Rim.IsEmpty() ? TEXT("KB_") + S.Id + TEXT("_") + T : FString(TEXT("KB_Custom_")) + T, false); if (!C || !B) { UE_LOG(LogTemp, Warning, TEXT("SA_CAR 缺轮子 %s"), *Tag); return; }
			const FVector WheelScale = Rim.IsEmpty() ? FVector::OneVector : FVector(S.Wr[A] / .32f, S.Ww[A] / .235f, S.Wr[A] / .32f);
			C->SetRelativeScale3D(WheelScale);
			B->SetRelativeScale3D(WheelScale * FVector(1, I % 2 ? -1 : 1, 1));
			C->ComponentTags.Add(FName(*Tag));
			Wh.Add(C);
			Cal.Add(B);
		}
	}
	Params();
}
void USACarBody::Clear() { for (auto& C : Own) if (C) C->DestroyComponent(); Own.Reset(); P.Reset(); Wh.Reset(); Cal.Reset(); Mid.Reset(); bDent = false; }
TArray<FString> USACarBody::LooseParts() const { TArray<FString> L; for (const FPart& X : P) if (X.Loose > 0 && !X.bGone) L.Add(X.Name); return L; }
void USACarBody::Wound(const TSet<FString>& G, const TArray<FString>& L) { FSASlow Sl(TEXT("拆出受伤件")); TArray<UStaticMeshComponent*> M; for (const FString& N : G) Detach(N, M); for (const FString& N : L) Loosen(N); }
FLinearColor USACarBody::PaintOf(int32 I, const TArray<int32>& K) { return K.IsValidIndex(Slot_Paint) && K[Slot_Paint] > 0 && K[Slot_Paint] < UE_ARRAY_COUNT(Paints) ? Paints[K[Slot_Paint]].C : FSACarSpec::All()[I].Color; }
void USACarBody::SetCar(int32 I, const TArray<int32>& K) { Clear(); Car = I; Kit = K; Kit.SetNumZeroed(Slot_Num); for (int32 S = 0; S < Slot_Num; ++S) Kit[S] = FMath::Clamp(Kit[S], 0, NumOpt(S) - 1); Apply(false); }
void USACarBody::SetSlot(int32 S, int32 V) { const int32 N = NumOpt(S); Kit[S] = (V % N + N) % N; Apply(true); }
void USACarBody::SetLights(bool H, bool B) { if (H == bHeadOn && B == bBrakeOn) return; bHeadOn = H; bBrakeOn = B; Params(); }
void USACarBody::Params()
{
	const FLinearColor C = Kit[Slot_Paint] ? Paints[Kit[Slot_Paint]].C : Spec().Color;
	for (auto& [N, M] : Mid) if (M) { M->SetScalarParameterValue(TEXT("HL"), bHeadOn); M->SetScalarParameterValue(TEXT("BR"), bBrakeOn); if (N.ToString().StartsWith(TEXT("M_CarBody"))) { M->SetVectorParameterValue(TEXT("PC"), C); M->SetScalarParameterValue(TEXT("CB"), N.ToString().EndsWith(TEXT("_cb"))); } }
}

void USACarBody::Pose(float Dt, const float* Susp, const float* Steer, const float* Spin)
{
	const FSACarSpec& S = Spec(); Ex = FMath::FInterpConstantTo(Ex, bExplode ? 1.45f : 0.f, Dt, .75f); OpenA = FMath::FInterpConstantTo(OpenA, bOpen && !bExplode ? 1.f : 0.f, Dt, .9f); PopA = FMath::FInterpConstantTo(PopA, bHeadOn ? 1.f : 0.f, Dt, 1.8f); WhOff = FMath::FInterpTo(WhOff, 0.f, Dt, 7.f);
	Shake += Dt; const float OpenWeight = FMath::SmoothStep(0.f, 1.f, OpenA);
	const float LampWeight = FMath::SmoothStep(0.f, 1.f, PopA);
	for (FPart& X : P)
	{
		X.Off = FMath::FInterpTo(X.Off, 0.f, Dt, 7.f);
		FVector L = FVector::ZeroVector;
		FQuat R = FQuat::Identity;
		for (const FJoint& J : X.Motion)
		{
			const float Weight = J.bPop ? LampWeight : FMath::Max(OpenWeight, X.Loose * (.10f + .05f * FMath::Min(SpeedCm / 2500.f, 1.f) * FMath::Sin(Shake * 19.f + X.Delay * 20.f)));
			if (Weight <= 0.f) continue;
			const FQuat Q(J.H.Axis, J.H.Deg * Weight);
			L = J.H.P + Q.RotateVector(L - J.H.P);
			R = Q * R;
		}
		L += X.Dir * (FMath::SmoothStep(0.f, 1.f, Ex - X.Delay) + X.Off * .55f);
		for (auto* C : X.C) C->SetRelativeLocationAndRotation(L, R);
	}
	const float Ew = FMath::SmoothStep(0.f, 1.f, Ex) + WhOff * .6f;
	for (int32 I = 0; I < Wh.Num(); ++I)
	{
		const int32 A = I / 2; const float Sd = I % 2 ? 1.f : -1.f; const FQuat St(FRotator(0, Steer[I], 0)); const FVector C(S.Wx[A] * 100, Sd * S.Wy[A] * 100, S.Wr[A] * 100 + Susp[I] + Drop());
		Wh[I]->SetRelativeLocationAndRotation(C + FVector(0, Sd * 75.f * Ew, 0), St * FQuat(FRotator(Spin[I], 0, 0)) * FQuat(FRotator(0, I % 2 ? 180.f : 0.f, 0))); Cal[I]->SetRelativeLocationAndRotation(C + FVector(0, Sd * 32.f * Ew, 0), St);
	}
}

static FString KitFile() { return FPaths::ProjectSavedDir() / TEXT("garage.txt"); }
void USACarBody::Load(FString& Id, TMap<FString, TArray<int32>>& K)
{
	TArray<FString> L; if (!FFileHelper::LoadFileToStringArray(L, *KitFile())) return;
	for (const FString& X : L) { TArray<FString> W; X.ParseIntoArrayWS(W); if (W.Num() == 1) Id = W[0]; else if (W.Num() > 1) { TArray<int32>& V = K.FindOrAdd(W[0]); V.Reset(); for (int32 I = 1; I < W.Num(); ++I) V.Add(FCString::Atoi(*W[I])); } }
}
void USACarBody::Save(const FString& Id, const TMap<FString, TArray<int32>>& K)
{
	TArray<FString> L{ Id }; for (const auto& [N, V] : K) { FString X = N; for (int32 I : V) X += FString::Printf(TEXT(" %d"), I); L.Add(X); } FFileHelper::SaveStringArrayToFile(L, *KitFile(), FFileHelper::EEncodingOptions::ForceUTF8);
}

TSet<FString> USACarBody::Worn() const { TSet<FString> S; for (const FPart& X : P) if (!X.bGone) S.Add(X.Name.EndsWith(TEXT("#cb")) ? X.Name.LeftChop(3) : X.Name); return S; }
void USACarBody::Loosen(const FString& N) { for (FPart& X : P) if (X.Name == N || X.Name == N + TEXT("#cb")) X.Loose = 1; }
bool USACarBody::Detach(const FString& N, TArray<UStaticMeshComponent*>& Out)
{
	for (FPart& X : P) if (!X.bGone && (X.Name == N || X.Name == N + TEXT("#cb"))) { X.bGone = true; for (auto* C : X.C) { Out.Add(C); C->SetVisibility(false); } return true; } return false;
}
void USACarBody::Restore() { for (FPart& X : P) { X.Loose = 0; if (X.bGone) { X.bGone = false; for (auto* C : X.C) C->SetVisibility(true); } } SetDents({}); }
void USACarBody::SetDents(const TArray<FSADent>& D)
{ FSASlow Sl(TEXT("外观凹陷"));
	const bool bOn = D.Num() > 0; if (!bOn && !bDent) return; for (auto& [N, M] : Mid) if (M) { M->SetScalarParameterValue(TEXT("DT"), bOn); if (bOn) USAChassis::PushDents(M, D); }
	if (bOn != bDent) for (FPart& X : P) for (auto* C : X.C) C->SetEvaluateWorldPositionOffset(bOn); bDent = bOn;
}
