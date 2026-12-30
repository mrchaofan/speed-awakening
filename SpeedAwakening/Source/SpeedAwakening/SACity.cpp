#include "SACity.h"
#include "SACar.h"
#include "EngineUtils.h"
#include "SAChassis.h"
#include "SAGarage.h"
#include "SARace.h"
#include "SAWorldBuilder.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/SkyLight.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "PhysicsEngine/BodySetup.h"
#include "UObject/ConstructorHelpers.h"
#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#include "StaticMeshResources.h"
#include "UObject/SavePackage.h"
#endif

namespace { struct FRd { const uint8* P; template <class T> T Get() { T V; FMemory::Memcpy(&V, P, sizeof(T)); P += sizeof(T); return V; } FString Str() { FString S = UTF8_TO_TCHAR(reinterpret_cast<const char*>(P)); P += 48; return S; } template <class T> const T* Arr(int32 N) { const T* R = reinterpret_cast<const T*>(P); P += sizeof(T) * N; return R; } }; }

#if WITH_EDITOR
/** 计算车模的切线基。UV.x 也用于金属度和灯罩纹路，不能假定所有三角形都有二维参数域。 */
static void BuildCarTangents(FStaticMeshAttributes& Attributes, const TArray<FVertexInstanceID>& Instances,
                             const float* Position, const float* UV, const int32* Triangles, int32 TriangleCount)
{
    auto Normals = Attributes.GetVertexInstanceNormals();
    auto Tangents = Attributes.GetVertexInstanceTangents();
    auto Signs = Attributes.GetVertexInstanceBinormalSigns();
    TArray<FVector3f> AlongU;
    TArray<FVector3f> AlongV;
    AlongU.SetNumZeroed(Instances.Num());
    AlongV.SetNumZeroed(Instances.Num());
    auto Point = [&](int32 I) { return FVector3f(Position[I*3], Position[I*3+1], Position[I*3+2]); };
    auto Param = [&](int32 I) { return FVector2f(UV[I*2], UV[I*2+1]); };
    for (int32 I=0; I<TriangleCount; ++I)
    {
        const int32* Face = Triangles + 3*I;
        const FVector2f A = Param(Face[1])-Param(Face[0]), B = Param(Face[2])-Param(Face[0]);
        const float Det = A.X*B.Y - A.Y*B.X;
        if (FMath::Abs(Det) < 1.e-12f) continue;
        const FVector3f E = Point(Face[1])-Point(Face[0]), F = Point(Face[2])-Point(Face[0]);
        const float Weight = FVector3f::CrossProduct(E,F).Size() * (Det < 0.f ? -1.f : 1.f);
        const FVector3f U = (E*B.Y-F*A.Y).GetSafeNormal(1.e-20f) * Weight;
        const FVector3f V = (F*A.X-E*B.X).GetSafeNormal(1.e-20f) * Weight;
        for (int32 J=0; J<3; ++J)
        {
            AlongU[Face[J]] += U;
            AlongV[Face[J]] += V;
        }
    }
    for (int32 I=0; I<Instances.Num(); ++I)
    {
        const FVertexInstanceID ID = Instances[I];
        const FVector3f Normal = Normals[ID].GetSafeNormal();
        const FVector3f Direction = AlongU[I].GetSafeNormal(1.e-15f);
        FVector3f U = FVector3f::CrossProduct(FVector3f::CrossProduct(Normal,Direction),Normal);
        if (!U.Normalize(1.e-6f))
        {
            // 均匀色、参数化材质没有二维导数时，选不平行于法线的局部参考轴。
            const FVector3f Ref = FMath::Abs(Normal.Z)<.91f ? FVector3f(0,0,1) : FVector3f(0,1,0);
            U = FVector3f::CrossProduct(Ref,Normal).GetSafeNormal();
        }
        Tangents[ID] = U;
        Signs[ID] = FVector3f::DotProduct(FVector3f::CrossProduct(Normal,U),AlongV[I])<0.f ? -1.f : 1.f;
    }
}

/** 审阅模式读回渲染缓冲，包含 Nanite 的后备网格。未变的资产也从磁盘打开并验收。 */
static void CheckCarBuffer(UStaticMesh* SM, const FString& Name, int32 Tris)
{
	if (!SM)
	{
		UE_LOG(LogTemp, Error, TEXT("SA_BUFFER_MISSING %s"), *Name);
		return;
	}
	if (const FStaticMeshRenderData* Data = SM->GetRenderData(); Data && Data->LODResources.Num())
	{
		const auto& Current = SM->GetNaniteSettings();
		if (Name.StartsWith(TEXT("T_car_"))) UE_LOG(LogTemp, Display, TEXT("SA_FALLBACK %s keep=%.3f trim=%.3f target=%d fraction=%.3f error=%.3f"),
			*Name, Current.KeepPercentTriangles, Current.TrimRelativeError, int32(Current.FallbackTarget),
			Current.FallbackPercentTriangles, Current.FallbackRelativeError);
		const FStaticMeshLODResources& LOD = Data->LODResources[0];
		const auto& TangentBuffer = LOD.VertexBuffers.StaticMeshVertexBuffer;
		const auto& PositionBuffer = LOD.VertexBuffers.PositionVertexBuffer;
		int32 Invalid = 0;
		for (uint32 I=0; I<PositionBuffer.GetNumVertices(); ++I)
		{
			const FVector3f X = TangentBuffer.VertexTangentX(I);
			const FVector3f Y = TangentBuffer.VertexTangentY(I);
			const FVector3f Z = TangentBuffer.VertexTangentZ(I);
			if (PositionBuffer.VertexPosition(I).ContainsNaN() || X.ContainsNaN() || Y.ContainsNaN() || Z.ContainsNaN() ||
			    FMath::Abs(X.SizeSquared()-1.f)>.05f || FMath::Abs(Y.SizeSquared()-1.f)>.05f || FMath::Abs(Z.SizeSquared()-1.f)>.05f ||
				FMath::Abs(FVector3f::DotProduct(X,Y))>.03f || FMath::Abs(FVector3f::DotProduct(Y,Z))>.03f ||
			    FMath::Abs(FVector3f::DotProduct(X,Z))>.03f)
			{
				if (Invalid<2) UE_LOG(LogTemp, Display, TEXT("SA_BASIS %s %u %s u %s v %s n %s"), *Name,I,
					*PositionBuffer.VertexPosition(I).ToString(),*X.ToString(),*Y.ToString(),*Z.ToString());
				++Invalid;
			}
		}
		UE_LOG(LogTemp, Display, TEXT("SA_BUFFER %s tris=%d lod0=%u vertices=%u sections=%d invalid=%d nanite=%d boxes=%d"), *Name,
			Tris,LOD.GetNumTriangles(),PositionBuffer.GetNumVertices(),LOD.Sections.Num(),Invalid,Current.bEnabled,SM->GetBodySetup() ? SM->GetBodySetup()->AggGeom.BoxElems.Num() : -1);
	}
	else UE_LOG(LogTemp, Error, TEXT("SA_BUFFER_EMPTY %s"), *Name);
}
#endif

int32 USACityLib::BakeMeshes(const FString& File, const FString& Dir, const FString& MatDir)
{
	int32 Done = 0;
#if WITH_EDITOR
	TArray<uint8> B; if (!FFileHelper::LoadFileToArray(B, *File) || FMemory::Memcmp(B.GetData(), "SAM1", 4)) return -1;
	FRd R{ B.GetData() + 4 }; const int32 NM = R.Get<int32>();
	// 增量烘焙：内容校验值没变且资产文件还在的网格直接跳过（-FullBake 强制全量）
	const FString CrcFile = FPaths::ProjectSavedDir() / TEXT("bake_crc.txt"); TMap<FString, uint32> Crc; TArray<FString> Ln; const bool bFull = FParse::Param(FCommandLine::Get(), TEXT("FullBake"));
	if (!bFull && FFileHelper::LoadFileToStringArray(Ln, *CrcFile)) for (const FString& L : Ln) { FString X, Y; if (L.Split(TEXT(" "), &X, &Y)) Crc.Add(X, uint32(FCString::Strtoui64(*Y, nullptr, 10))); }
	// 仅更新车辆的导入版本。其它城市资产继续使用原有增量校验值。
	const bool bVehicleAsset = Dir.StartsWith(TEXT("/Game/Cars/"));
	const bool bCheckCars = bVehicleAsset && FParse::Param(FCommandLine::Get(), TEXT("SAValidateCars"));
	const uint32 ImportRevision = bVehicleAsset ? 0x53415607u : 0u;
	int32 Skip = 0;
	for (int32 K = 0; K < NM; ++K)
	{
		FRd Q0 = R;
		Q0.P += 56;
		const int32 QS = Q0.Get<int32>();
		int32 SourceTriangles = 0;
		for (int32 S = 0; S < QS; ++S)
		{
			Q0.P += 48;
			const int32 V0 = Q0.Get<int32>(), T0 = Q0.Get<int32>();
			Q0.P += int64(V0) * 36 + int64(T0) * 12;
			SourceTriangles += T0;
		}
		const bool bExact = !bVehicleAsset && *reinterpret_cast<const int32*>(R.P + 48) != 0 && (*reinterpret_cast<const int32*>(R.P + 52) != 0 || FCStringAnsi::Strncmp(reinterpret_cast<const char*>(R.P), "S_", 2) == 0 || FCStringAnsi::Strncmp(reinterpret_cast<const char*>(R.P), "L_", 2) == 0 || (FCStringAnsi::Strncmp(reinterpret_cast<const char*>(R.P), "W_", 2) == 0 && SourceTriangles > 300 && FCStringAnsi::Strcmp(reinterpret_cast<const char*>(R.P), "W_water")));
		const uint32 Sum = FCrc::MemCrc32(R.P, int32(Q0.P - R.P), bExact ? 0x53414303u : ImportRevision);
		FRd N0 = R;
		const FString Nm0 = N0.Str();
		const uint32* Old = Crc.Find(Nm0);
		if (Old && *Old == Sum && FPaths::FileExists(FPackageName::LongPackageNameToFilename(Dir / Nm0, FPackageName::GetAssetPackageExtension())))
		{
			if (bCheckCars) CheckCarBuffer(LoadObject<UStaticMesh>(nullptr, *(Dir / Nm0 + TEXT(".") + Nm0)), Nm0, SourceTriangles);
			R = Q0;
			++Done;
			++Skip;
			continue;
		}
		const FString Name = R.Str(); const int32 ColFlag = R.Get<int32>(); const bool bCol = ColFlag != 0, bNan = R.Get<int32>() != 0; const int32 NS = R.Get<int32>();
		UPackage* Pkg = CreatePackage(*(Dir / Name)); Pkg->FullyLoad();
		UStaticMesh* SM = FindObject<UStaticMesh>(Pkg, *Name); if (!SM) SM = NewObject<UStaticMesh>(Pkg, *Name, RF_Public | RF_Standalone);
		SM->PreEditChange(nullptr); SM->GetStaticMaterials().Reset(); SM->SetNumSourceModels(1);
		FMeshBuildSettings& BS = SM->GetSourceModel(0).BuildSettings; BS.bRecomputeNormals = false; BS.bRecomputeTangents = !bVehicleAsset; BS.bUseMikkTSpace = false; BS.bGenerateLightmapUVs = false; BS.bRemoveDegenerates = true; const bool bK = Name.StartsWith(TEXT("K")) && Dir.Contains(TEXT("/Cars/")), bTr = Name.StartsWith(TEXT("T_car_")); BS.bUseFullPrecisionUVs = bK || bTr; BS.DistanceFieldResolutionScale = Name.StartsWith(TEXT("V_")) || (bK && !Name.EndsWith(TEXT("_Body"))) ? 0.f : 1.f;
		FMeshDescription* MD = SM->CreateMeshDescription(0); FStaticMeshAttributes A(*MD); A.Register();
		auto Pos = A.GetVertexPositions(); auto Nm = A.GetVertexInstanceNormals(); auto Uv = A.GetVertexInstanceUVs(); auto Cl = A.GetVertexInstanceColors(); auto Slot = A.GetPolygonGroupMaterialSlotNames(); Uv.SetNumChannels(1);
		int32 Tris = 0;
		for (int32 S = 0; S < NS; ++S)
		{
			const FString Mat = R.Str(); const int32 NV = R.Get<int32>(), NT = R.Get<int32>();
			const float *V = R.Arr<float>(NV * 3), *N = R.Arr<float>(NV * 3), *U = R.Arr<float>(NV * 2); const uint8* C = R.Arr<uint8>(NV * 4); const int32* T = R.Arr<int32>(NT * 3);
			UMaterialInterface* M = LoadObject<UMaterialInterface>(nullptr, *(MatDir / TEXT("M_") + Mat)); if (!M) UE_LOG(LogTemp, Warning, TEXT("SA_BAKE 缺材质 %s"), *Mat);
			SM->GetStaticMaterials().Add(FStaticMaterial(M, *Mat, *Mat)); const FPolygonGroupID G = MD->CreatePolygonGroup(); Slot[G] = *Mat;
			MD->ReserveNewVertices(NV); MD->ReserveNewVertexInstances(NV); MD->ReserveNewTriangles(NT); TArray<FVertexInstanceID> Id; Id.SetNum(NV);
			for (int32 I = 0; I < NV; ++I)
			{
				const FVertexID X = MD->CreateVertex(); Pos[X] = FVector3f(V[I * 3], V[I * 3 + 1], V[I * 3 + 2]); const FVertexInstanceID W = MD->CreateVertexInstance(X); Id[I] = W;
				Nm[W] = FVector3f(N[I * 3], N[I * 3 + 1], N[I * 3 + 2]); Uv.Set(W, 0, FVector2f(U[I * 2], U[I * 2 + 1])); const FLinearColor LC(FColor(C[I * 4], C[I * 4 + 1], C[I * 4 + 2], C[I * 4 + 3])); Cl[W] = FVector4f(LC.R, LC.G, LC.B, LC.A);   // 引擎构建时会再编码 sRGB，这里先解码抵消
			}
			for (int32 I = 0; I < NT; ++I) { const FVertexInstanceID Q[3] = { Id[T[I * 3]], Id[T[I * 3 + 1]], Id[T[I * 3 + 2]] }; MD->CreateTriangle(G, Q); }
			if (bVehicleAsset) BuildCarTangents(A, Id, V, U, T, NT);
			Tris += NT;
		}
		SM->CommitMeshDescription(0);
		FMeshNaniteSettings NS2 = SM->GetNaniteSettings(); NS2.bEnabled = bNan || Name.StartsWith(TEXT("S_")) || Name.StartsWith(TEXT("L_")) || (!bCol && Tris > 2000 && !Name.StartsWith(TEXT("KG_"))); const bool bSolid = bCol && !bVehicleAsset && Name != TEXT("W_water") && (NS2.bEnabled || (Name.StartsWith(TEXT("W_")) && Tris > 300));   // 碰撞取自回退网格：凡带碰撞的都不许自动减面，否则竖直护栏会变成坡道
		static const bool bNanW = FParse::Param(FCommandLine::Get(), TEXT("NaniteW")); if (bSolid && bNanW && !Name.StartsWith(TEXT("C_"))) NS2.bEnabled = true; if (Name.StartsWith(TEXT("V_"))) NS2.ShapePreservation = ENaniteShapePreservation::PreserveArea;
		// 带碰撞的护栏、地形、挡墙：远处自动减面，回退网格保持全部原面，碰撞与原来一致
		if ((bVehicleAsset || bSolid) && NS2.bEnabled)
		{
			// 5.9 的 Nanite 自动回退会重新用 UV 生成副法线。保持源网格的板缝、灯腔和切线。
			// 车流输入已是简化版，避免第二次自动压缩把动态灯和轮廓一起吞掉。
			NS2.KeepPercentTriangles = 1.0f;
			NS2.TrimRelativeError = 0.0f;
			NS2.FallbackTarget = ENaniteFallbackTarget::RelativeError;
			NS2.FallbackPercentTriangles = 1.0f;
			NS2.FallbackRelativeError = 0.0f;
		}
		SM->SetNaniteSettings(NS2);
		SM->CreateBodySetup(); const bool bPhys = ColFlag == 1; SM->GetBodySetup()->CollisionTraceFlag = bPhys ? CTF_UseComplexAsSimple : CTF_UseSimpleAsComplex; SM->GetBodySetup()->bNeverNeedsCookedCollisionData = !bPhys;   // 2：碰撞在另一份 C_ 网格里，这里只管画面
		// 车流不带碰撞体：接触前由 ASATraffic 换成 hulls.bin 的零件凸包
		SM->GetBodySetup()->AggGeom.EmptyElements();
		SM->SetImportVersion(EImportStaticMeshVersion::LastVersion); SM->PostEditChange(); Pkg->MarkPackageDirty(); FAssetRegistryModule::AssetCreated(SM);
		if (bCheckCars) CheckCarBuffer(SM, Name, Tris);
		FSavePackageArgs SA; SA.TopLevelFlags = RF_Public | RF_Standalone; if (UPackage::SavePackage(Pkg, SM, *FPackageName::LongPackageNameToFilename(Dir / Name, FPackageName::GetAssetPackageExtension()), SA)) { ++Done; Crc.Add(Name, Sum); } else Crc.Remove(Name);
	}
	Ln.Reset(); for (const auto& X : Crc) Ln.Add(FString::Printf(TEXT("%s %u"), *X.Key, X.Value)); FFileHelper::SaveStringArrayToFile(Ln, *CrcFile); UE_LOG(LogTemp, Warning, TEXT("SA_BAKE 跳过未变 %d / %d"), Skip, NM);
#endif
	return Done;
}

ASACity::ASACity()
{
	PrimaryActorTick.bCanEverTick = true; RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root")); RootComponent->SetMobility(EComponentMobility::Static);
	static ConstructorHelpers::FObjectFinderOptional<UMaterialParameterCollection> C(TEXT("/Game/City/Materials/MPC_City.MPC_City")); Params = C.Succeeded() ? C.Get() : nullptr;
}

void ASACity::BeginPlay()
{
	Super::BeginPlay();
	const double T0 = FPlatformTime::Seconds(); const FString Data = FPaths::ProjectContentDir() / TEXT("Data/"); const FString MD = TEXT("/Game/City/Meshes/");
	auto Load = [&](const FString& N) { return LoadObject<UStaticMesh>(nullptr, *(MD + N + TEXT(".") + N)); };
	auto Prep = [&](UStaticMeshComponent* C, const FString& N, bool bCol) { C->SetMobility(EComponentMobility::Static); C->SetupAttachment(RootComponent); C->SetCollisionProfileName(bCol ? TEXT("BlockAll") : TEXT("NoCollision")); C->SetCollisionEnabled(bCol ? ECollisionEnabled::QueryAndPhysics : ECollisionEnabled::NoCollision); };
	// 固定网格：名单由烘焙脚本写入
	TArray<FString> Names; FFileHelper::LoadFileToStringArray(Names, *(Data + TEXT("city_static.txt"))); int32 NStat = 0, NInst = 0; TMap<FString, UStaticMeshComponent*> Gc;
	for (const FString& L : Names)
	{
		FString N, F; if (!L.Split(TEXT(" "), &N, &F)) continue; UStaticMesh* S = Load(N); if (!S) { UE_LOG(LogTemp, Error, TEXT("SA_CITY 缺网格 %s"), *N); continue; }
		UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this); Prep(C, N, F.TrimEnd() == TEXT("1")); C->SetStaticMesh(S);
		if (N.StartsWith(TEXT("C_"))) C->SetHiddenInGame(true); if (N == TEXT("W_water")) C->SetCastShadow(false); C->RegisterComponent(); ++NStat; if (N.Contains(TEXT("guard"))) Gc.Add(N, C);
	}
	TArray<uint8> B;
	if (FFileHelper::LoadFileToArray(B, *(Data + TEXT("city_inst.bin"))) && !FMemory::Memcmp(B.GetData(), "SAI1", 4))
	{
		BuildTiles(B); for (const FPart& P : Parts) NInst += P.T.Num(); IndexProps(); LoadGuards(Data + TEXT("guards.bin"), Gc); for (auto& [K, L] : Grid) L.Shrink(); Grid.Shrink();
	}
	B.Empty();
	if (FFileHelper::LoadFileToArray(B, *(Data + TEXT("city_path.bin"))) && !FMemory::Memcmp(B.GetData(), "SAP1", 4))
	{
		FRd R{ B.GetData() + 4 }; const int32 NL = R.Get<int32>(), NR = R.Get<int32>(); const float* L = R.Arr<float>(NL * 3); const float* Q = R.Arr<float>(NR * 3);
		for (int32 I = 0; I < NL; ++I) Lamps.Add(FVector(L[I * 3], L[I * 3 + 1], L[I * 3 + 2]));
		float S = 0; for (int32 I = 0; I < NR; ++I) { Rail.Add(FVector(Q[I * 3], Q[I * 3 + 1], Q[I * 3 + 2])); if (I) S += FVector::Dist(Rail[I], Rail[I - 1]); RailS.Add(S); }
	}
	if (!FParse::Param(FCommandLine::Get(), TEXT("SANoTraffic"))) LoadMovers(Data + TEXT("city_move.bin"));
	for (int32 I = 0; I < 12; ++I) { UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this); Prep(C, TEXT(""), false); C->SetMobility(EComponentMobility::Movable); C->SetStaticMesh(Load(I % 6 == 0 || I % 6 == 5 ? TEXT("T_head") : TEXT("T_mid"))); C->RegisterComponent(); Cars.Add(C); }
	for (int32 I = 0; I < 14; ++I)
	{
		USpotLightComponent* L = NewObject<USpotLightComponent>(this); L->SetupAttachment(RootComponent); L->SetMobility(EComponentMobility::Movable); L->SetIntensityUnits(ELightUnits::Candelas); L->SetIntensity(420.f); L->SetLightColor(FLinearColor(1.f, .66f, .34f)); L->SetAttenuationRadius(2600.f); L->SetOuterConeAngle(68.f); L->SetInnerConeAngle(30.f);
		L->SetCastShadows(false); L->SetVolumetricScatteringIntensity(1.5f); L->SetVisibility(false); L->RegisterComponent(); L->SetWorldRotation(FRotator(-90, 0, 0)); Pool.Add(L);
	}
	UE_LOG(LogTemp, Display, TEXT("SA_CITY 固定网格 %d 实例 %d 路灯 %d 轨道点 %d 用时 %.1fs"), NStat, NInst, Lamps.Num(), Rail.Num(), FPlatformTime::Seconds() - T0);
	GAreScreenMessagesEnabled = false;   // 引擎调试文字不盖住 HUD
	SetTime(ESATime::Day); FSAStream::Get().Open();
}

UInstancedStaticMeshComponent* ASACity::Spawn(int32 K, const TArray<int32>& Ids)
{
	const FPart& P = Parts[K]; const FString& N = P.Name; UInstancedStaticMeshComponent* C = NewObject<UInstancedStaticMeshComponent>(this);
	C->SetMobility(N.StartsWith(TEXT("T_car_")) ? EComponentMobility::Movable : EComponentMobility::Static); if (N.StartsWith(TEXT("T_car_"))) C->SetEvaluateWorldPositionOffset(false); C->SetupAttachment(RootComponent); C->SetCollisionProfileName(TEXT("NoCollision")); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetStaticMesh(P.Mesh); C->NumCustomDataFloats = 3;
	if (N.StartsWith(TEXT("F_post")) || N.StartsWith(TEXT("P_"))) C->SetCullDistances(12000, 18000); if (N == TEXT("V_bush") || N == TEXT("V_vine")) C->SetCullDistances(30000, 40000);
	if (N.StartsWith(TEXT("H_")) || N == TEXT("F_goods") || N == TEXT("F_manhole") || N == TEXT("F_drain") || N == TEXT("F_bike")) C->SetCullDistances(18000, 22000);
	TArray<FTransform> T; T.Reserve(Ids.Num()); TArray<float> D; D.Reserve(Ids.Num() * 3); for (int32 I : Ids) { T.Add(P.T[I]); D.Append(&P.D[I * 3], 3); }
	const FVector At = T.Num() ? T[0].GetLocation() : FVector::ZeroVector; C->InstancingRandomSeed = FMath::Max(1, int32(FCrc::StrCrc32(*FString::Printf(TEXT("%s %d %d %d"), *N, FMath::RoundToInt32(At.X), FMath::RoundToInt32(At.Y), FMath::RoundToInt32(At.Z))) & 0x7fffffff));   // 引擎默认按组件创建序号取随机数，换块、重烘后店招和窗景会变；按构件名与首个实例位置固定下来
	C->AddInstances(T, false, false, false); for (int32 I = 0; I < Ids.Num(); ++I) C->SetCustomData(I, MakeArrayView(&D[I * 3], 3), false);
	C->RegisterComponent(); Track(K, Ids, C); return C;
}

void ASACity::BuildTiles(const TArray<uint8>& B)
{
	FString Mode = TEXT("race"); FParse::Value(FCommandLine::Get(), TEXT("SAMode="), Mode); bRace = Mode != TEXT("roam"); float Corr = 260.f;   // 赛道沿线常驻全细节：试过全按距离换块，均值只省约 3%，却出现 0.2～5 秒的渲染线程停顿
	FParse::Value(FCommandLine::Get(), TEXT("SACorridor="), Corr);
	const bool bAll = FParse::Param(FCommandLine::Get(), TEXT("SANoTiles")); FSARoute Rt; Rt.Load(FString::Printf(TEXT("route%d.bin"), USARace::BootRoute()));
	constexpr float S = 20000.f; const FString MD = TEXT("/Game/City/Meshes/"); auto Load = [&](const FString& N) { UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, *((N.StartsWith(TEXT("T_car_")) ? TEXT("/Game/Cars/Meshes/") : *MD) + N + TEXT(".") + N)); if (M) Keep.Add(M); return M; };
	auto Key = [](const FVector& P) { return FIntPoint(FMath::FloorToInt(P.X / S) + 50, FMath::FloorToInt(P.Y / S) + 50); };
	// 简化格始终保留的构件：楼体招牌店面、桥墩、路灯、屋顶大件；其余小件只在全细节格出现
	auto Always = [](const FString& N) { for (const TCHAR* K : { TEXT("S_"), TEXT("M_"), TEXT("B_shop"), TEXT("F_lamp"), TEXT("F_guide"), TEXT("J_"), TEXT("F_bus"), TEXT("R_tank"), TEXT("R_hut"), TEXT("T_park"), TEXT("T_car") }) if (N.StartsWith(K)) return true; return false; };
	FRd R{ B.GetData() + 4 }; const int32 NG = R.Get<int32>(); TArray<TArray<int32>> Fixed; TMap<FString, int32> Id;
	for (int32 K = 0; K < NG; ++K)
	{
		const FString N = R.Str(); const int32 Num = R.Get<int32>(); const float* F = R.Arr<float>(Num * 11); UStaticMesh* M = Load(N); if (!M || !Num) continue;
		FPart P; P.Mesh = M; P.Name = N; P.T.Set(F, Num, 11); P.D.SetNumUninitialized(Num * 3); for (int32 I = 0; I < Num; ++I, F += 11) FMemory::Memcpy(&P.D[I * 3], F + 8, 12);
		const int32 Me = Parts.Add(MoveTemp(P)); const bool bAlw = bAll || Always(N); int32 FarI = -1; if (N.StartsWith(TEXT("V_tree"))) if (UStaticMesh* Fm = Load(N + TEXT("f"))) { FPart Q; Q.Mesh = Fm; Q.Name = N + TEXT("f"); Q.T = Parts[Me].T; Q.D = Parts[Me].D; FarI = Parts.Add(MoveTemp(Q)); }
		if (bAlw) { TArray<int32> A; for (int32 I = 0; I < Num; ++I) A.Add(I); auto* C = Spawn(Me, A); if (N.StartsWith(TEXT("T_car_"))) { FParked Q; Q.Part = Me; Q.C = C; Q.Out.SetNumZeroed(Num); Q.Ids = A; Parked.Add(MoveTemp(Q)); } continue; }
		for (int32 I = 0; I < Num; ++I) { FTile& T = Tiles.FindOrAdd(Key(Parts[Me].T[I].GetLocation())); T.Near.FindOrAdd(Me).Add(I); if (FarI >= 0) T.Far.FindOrAdd(FarI).Add(I); }
	}
	TMap<int32, TArray<int32>> Cor; int32 NC = 0, NZ = 0;
	for (auto& [Kk, T] : Tiles)
	{
		if (bRace && Corr > 0) for (int32 I = 0; I < Rt.Num() && !T.bCorridor; I += 3) { const FVector2D C((Kk.X - 49.5f) * S, (Kk.Y - 49.5f) * S); const float Dx = FMath::Max(FMath::Abs(Rt.Pos[I].X - C.X) - S / 2, 0.f), Dy = FMath::Max(FMath::Abs(Rt.Pos[I].Y - C.Y) - S / 2, 0.f); T.bCorridor = Dx * Dx + Dy * Dy < FMath::Square(Corr * 100.f); }
		if (T.bCorridor) { ++NC; for (auto& [P, A] : T.Near) Cor.FindOrAdd(P).Append(A); continue; }
		for (auto& [P, A] : T.Far) T.FarC.Add(Spawn(P, A));
		if (UStaticMesh* Z = Load(FString::Printf(TEXT("Z_%d_%d"), Kk.X, Kk.Y))) { UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this); C->SetMobility(EComponentMobility::Static); C->SetupAttachment(RootComponent); C->SetCollisionEnabled(ECollisionEnabled::NoCollision); C->SetStaticMesh(Z); C->RegisterComponent(); T.FarC.Add(C); ++NZ; }
	}
	for (auto& [P, A] : Cor) CorC.Add(Spawn(P, A));
	for (auto& [Kk, T] : Tiles) { for (auto* M : { &T.Near, &T.Far }) for (auto& [P, A] : *M) A.Shrink(); }   // 走廊格的索引也留着：换路线时要重新分组
	UE_LOG(LogTemp, Display, TEXT("SA_TILE 模式 %s 格 %d 走廊格 %d 简化格 %d"), bRace ? TEXT("比赛") : TEXT("漫游"), Tiles.Num(), NC, NZ);
}

/** 非走廊格随车位置换精度：进 260 m 换全细节，出 380 m 换回；每帧最多注册 2 个组件，全部就绪后才隐藏简化版，避免卡顿和闪空。 */
void ASACity::TickTiles(float Dt)
{
	TArray<FVector, TInlineAllocator<4>> Eye; FSAStream::Get().Eyes(GetWorld(), Eye); if (!Eye.Num()) return;
	if ((TileClock += Dt) > .25f)
	{
		TileClock = 0;
		for (auto& [K, T] : Tiles)
		{
			if (T.bCorridor) continue; float D = 1e9f; for (const FVector& V : Eye) D = FMath::Min(D, TileDist(K, V));
			if (!T.bNear && D < 26000.f) { T.bNear = true; for (auto& [P, A] : T.Near) Queue.Emplace(K, P); Queue.Emplace(K, -1); }
			else if (T.bNear && D > 38000.f) { T.bNear = false; Queue.RemoveAll([&](const TPair<FIntPoint, int32>& Q) { return Q.Key == K; }); for (auto& C : T.FarC) if (C.IsValid()) C->SetVisibility(true); for (auto& C : T.NearC) if (auto* X = Cast<UInstancedStaticMeshComponent>(C.Get())) { X->ClearInstances(); X->DestroyComponent(); } FSAStream::Get().Junk(T.NearC.Num()); T.NearC.Empty(); }   // 实例数据当场释放，剩下的空壳等回收
		}
	}
	const int32 Lim = GetWorld()->GetTimeSeconds() < 3.f ? 200 : bRush || CorBusy ? 40 : 2;
	for (int32 I = 0; I < Lim && Queue.Num(); ++I) { const TPair<FIntPoint, int32> Q = Queue[0]; Queue.RemoveAt(0, EAllowShrinking::No); FTile& T = Tiles[Q.Key]; if (Q.Value < 0) { for (auto& C : T.FarC) if (C.IsValid()) C->SetVisibility(false); } else T.NearC.Add(Spawn(Q.Value, T.Near[Q.Value])); }
}

/** 跳灯车入夜升灯：升灯版只在夜里异步载入，好了再换；天亮换回后放掉。换网格要重建实例缓冲，每帧只换一种车 */
void ASACity::Pops()
{
	if (bPop != bLamps)
	{
		bPop = bLamps; TArray<FSoftObjectPath> P; for (const FString& N : PopN) P.Emplace(N);
		if (bPop && P.Num() && !PopH) PopH = FSAStream::Load(MoveTemp(P), [this, W = TWeakObjectPtr<ASACity>(this)] { if (W.IsValid()) for (int32 I = 0; I < PopN.Num(); ++I) PopM[I * 2 + 1] = Cast<UStaticMesh>(FSoftObjectPath(PopN[I]).ResolveObject()); });
	}
	for (int32 K = 0; K < Fleets.Num(); ++K) if (const int32 I = Fleets[K].PopK; I >= 0) if (UStaticMesh* M = PopM[I + bPop]; M && FleetC[K]->GetStaticMesh() != M) { FleetC[K]->SetStaticMesh(M); return; }
	if (!bPop && !bKeepPop && PopH) { PopH->CancelHandle(); PopH.Reset(); for (int32 I = 1; I < PopM.Num(); I += 2) PopM[I] = nullptr; FSAStream::Get().Junk(PopN.Num()); }
}

/** 夜里离镜头最近的几辆车开近光：8 盏无阴影聚光灯轮流挂到车头。 */
void ASACity::Beams()
{
	if (!bLamps && !BeamL.Num()) return;
	if (!BeamL.Num()) for (int32 I = 0; I < 8; ++I)
	{
		USpotLightComponent* L = NewObject<USpotLightComponent>(this); L->SetupAttachment(RootComponent); L->SetMobility(EComponentMobility::Movable); L->bUseInverseSquaredFalloff = false; L->LightFalloffExponent = 4.f; L->SetIntensity(1.7f * LampF); L->SetLightColor(FLinearColor(1.f, .93f, .82f)); L->SetAttenuationRadius(4200.f); L->SetOuterConeAngle(33.f); L->SetInnerConeAngle(10.f); L->SetCastShadows(false); L->SetVisibility(false); L->RegisterComponent(); BeamL.Add(L); BeamAt.Add(FIntPoint(-1, 0));
	}
	const APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC || !PC->PlayerCameraManager) return;
	if (LampClock == 0 || !bLamps)
	{
		const FVector C = PC->PlayerCameraManager->GetCameraLocation() + PC->PlayerCameraManager->GetCameraRotation().Vector() * 2500.f; TArray<TPair<float, FIntPoint>> Q;
		if (bLamps) for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar) for (int32 I = 0; I < Fleets[K].T.Num(); ++I) { const float D = FVector::DistSquared(Fleets[K].T[I].GetLocation(), C); if (D < FMath::Square(9000.f)) Q.Emplace(D, FIntPoint(K, I)); }
		Q.Sort([](const auto& A, const auto& B) { return A.Key < B.Key; }); for (int32 I = 0; I < BeamL.Num(); ++I) { BeamAt[I] = Q.IsValidIndex(I) ? Q[I].Value : FIntPoint(-1, 0); BeamL[I]->SetVisibility(Q.IsValidIndex(I)); }
	}
	for (int32 I = 0; I < BeamL.Num(); ++I) if (BeamAt[I].X >= 0) { const FTransform& T = Fleets[BeamAt[I].X].T[BeamAt[I].Y]; BeamL[I]->SetWorldLocationAndRotation(T.TransformPosition(FVector(225, 0, 68)), T.Rotator() + FRotator(-3.5f, 1.5f, 0)); }
}

void ASACity::LoadMovers(const FString& File)
{
	TArray<uint8> B; if (!FFileHelper::LoadFileToArray(B, *File) || FMemory::Memcmp(B.GetData(), "SAV1", 4)) return;
	FRd R{ B.GetData() + 4 }; const int32 NL = R.Get<int32>(), NT = R.Get<int32>(); Loops.SetNum(NL); int32 Tot = 0;
	for (FLoop& L : Loops) { const int32 N = R.Get<int32>(); const float* Q = R.Arr<float>(N * 3); float S = 0; for (int32 I = 0; I < N; ++I) { L.P.Add(FVector(Q[I * 3], Q[I * 3 + 1], Q[I * 3 + 2])); if (I) S += FVector::Dist(L.P[I], L.P[I - 1]); L.S.Add(S); } }
	for (int32 K = 0; K < NT; ++K)
	{
		const FString N = R.Str(); const int32 Num = R.Get<int32>(); FFleet& F = Fleets.AddDefaulted_GetRef(); F.bCar = N.StartsWith(TEXT("T_")); UInstancedStaticMeshComponent* C = NewObject<UInstancedStaticMeshComponent>(this); C->SetupAttachment(RootComponent); C->SetMobility(EComponentMobility::Movable);
		auto Ld = [](const FString& X) { return LoadObject<UStaticMesh>(nullptr, *(FString(X.StartsWith(TEXT("T_car_")) ? TEXT("/Game/Cars/Meshes/") : TEXT("/Game/City/Meshes/")) + X + TEXT(".") + X), nullptr, LOAD_NoWarn | LOAD_Quiet); };
		F.bReal = N.StartsWith(TEXT("T_car_")); if (F.bCar && !F.bReal) BusD = Ld(N + TEXT("_d")); const int32 CD = F.bReal ? 4 : 3; UStaticMesh* Day = Ld(N); C->SetStaticMesh(Day); if (const FString Up = TEXT("/Game/Cars/Meshes/") + N + TEXT("_up"); F.bReal && FPackageName::DoesPackageExist(Up)) { F.PopK = PopM.Num(); PopM.Add(Day); PopM.Add(nullptr); PopN.Add(Up + TEXT(".") + N + TEXT("_up")); } C->NumCustomDataFloats = CD; C->SetHasPerInstancePrevTransforms(true); C->SetCollisionProfileName(TEXT("NoCollision")); C->SetEvaluateWorldPositionOffset(!F.bReal); C->SetCullDistances(F.bCar ? 70000 : 22000, F.bCar ? 90000 : 26000);
		TArray<float> Col; for (int32 I = 0; I < Num; ++I) { FMover M; M.Loop = R.Get<int32>(); M.S = R.Get<float>(); M.V = R.Get<float>(); for (int32 J = 0; J < 3; ++J) Col.Add(R.Get<float>()); if (F.bReal) Col.Add(1.f); F.M.Add(M); }
			F.Name = N; F.CD = CD; F.Col = Col;
		F.T.Init(FTransform::Identity, Num); F.Prev = F.T; C->AddInstances(F.T, false, true, false); for (int32 I = 0; I < Num; ++I) C->SetCustomData(I, MakeArrayView(&Col[I * CD], CD), false); C->RegisterComponent(); FleetC.Add(C); Tot += Num;
	}
	// 弯道限速：按曲率取上限，再反向传播刹车距离
	for (FLoop& L : Loops)
	{
		const int32 N = L.P.Num() - 1; L.Vm.Init(2500.f, N + 1); if (N < 6) continue;
		for (int32 I = 0; I < N; ++I) { const FVector P0 = L.P[(I + N - 2) % N], P1 = L.P[I], P2 = L.P[(I + 2) % N]; const float Ar = FVector::CrossProduct(P1 - P0, P2 - P0).Size(), Rd = FVector::Dist(P0, P1) * FVector::Dist(P1, P2) * FVector::Dist(P0, P2) / FMath::Max(2.f * Ar, 1.f); L.Vm[I] = FMath::Clamp(FMath::Sqrt(420.f * Rd), 280.f, 2500.f); }
		for (int32 K = 2 * N - 1; K >= 0; --K) { const int32 I = K % N, J = (I + 1) % N; L.Vm[I] = FMath::Min(L.Vm[I], FMath::Sqrt(L.Vm[J] * L.Vm[J] + 2 * 260.f * (L.S[I + 1] - L.S[I]))); } L.Vm[N] = L.Vm[0];
	}
	// 同一路线上的车按里程排序，每辆记住自己的前车
	TArray<TArray<FIntPoint>> On; On.SetNum(NL); for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar) for (int32 I = 0; I < Fleets[K].M.Num(); ++I) { Fleets[K].M[I].V0 = Fleets[K].M[I].V; On[Fleets[K].M[I].Loop].Add(FIntPoint(K, I)); }
	for (TArray<FIntPoint>& O : On) { O.Sort([&](const FIntPoint& A, const FIntPoint& C) { return Fleets[A.X].M[A.Y].S < Fleets[C.X].M[C.Y].S; }); for (int32 I = 0; O.Num() > 1 && I < O.Num(); ++I) { const FIntPoint L = O[(I + 1) % O.Num()]; FMover& M = Fleets[O[I].X].M[O[I].Y]; M.LeadK = L.X; M.LeadI = L.Y; } }
	UE_LOG(LogTemp, Display, TEXT("SA_CITY 移动路线 %d 移动体 %d"), NL, Tot); Move(0);
}

void ASACity::Train(float Dt)
{
	if (Rail.Num() < 8) return; Clock += Dt; const float Len = RailS.Last(), CarL = 1440.f, Total = CarL * 6;
	for (int32 K = 0; K < 2; ++K)
	{
		// 每 100 秒一班：匀速进站 → 站内停 18 秒 → 离站；两线反向错开
		float StS = 0, Bd = 1e12f; for (int32 I = 0; I < Rail.Num(); ++I) { const float D = Rail[I].SizeSquared2D(); if (D < Bd) { Bd = D; StS = RailS[I]; } }
		const float V = 1500.f, T = FMath::Fmod(Clock + 30.f + K * 47.f, 100.f), Ta = 38.f, Tb = 56.f; float Off = T < Ta ? (T - Ta) * V : T < Tb ? 0 : (T - Tb) * V; if (T < Ta) { const float U = (Ta - T); Off = U < 12.f ? -V * U * U / 24.f : -V * (U - 6.f); } else if (T > Tb) { const float U = T - Tb; Off = U < 12.f ? V * U * U / 24.f : V * (U - 6.f); }
		const float Dir = K ? -1.f : 1.f; const float Mid = StS + Dir * Off;
		for (int32 I = 0; I < 6; ++I)
		{
			const float S = Mid + (I - 2.5f) * CarL; UStaticMeshComponent* C = Cars[K * 6 + I]; const bool bIn = S > 1000 && S < Len - 1000; C->SetVisibility(bIn); if (!bIn) continue;
			auto At = [&](float X) { int32 J = FMath::Clamp(Algo::LowerBound(RailS, X), 1, Rail.Num() - 1); return FMath::Lerp(Rail[J - 1], Rail[J], (X - RailS[J - 1]) / FMath::Max(RailS[J] - RailS[J - 1], 1.f)); };
			const FVector A = At(S - 480), E = At(S + 480); const FVector F = (E - A).GetSafeNormal(); const FVector Rt = FVector::CrossProduct(FVector::UpVector, F).GetSafeNormal(); const FVector X = (I == 0) ? -F : F;
			C->SetWorldLocationAndRotation((A + E) * .5f + Rt * (K ? 195.f : -195.f) + FVector(0, 0, 18), X.Rotation());
		}
	}
}

void ASACity::Tick(float Dt)
{
	Super::Tick(Dt); FSAStream::Get().Tick(GetWorld(), Dt); Pops(); { FSASlow Q(TEXT("走廊")); TickCorridor(); } { FSASlow Q(TEXT("分块")); TickTiles(Dt); } Train(Dt); { FSASlow Q(TEXT("车流")); Move(Dt); Swap(Dt); } { FSASlow Q(TEXT("街具")); Props(Dt); } Beams(); Weather(Dt); Redden(Dt); LampClock += Dt;
	if (LampClock > .2f)
	{
		LampClock = 0; const APlayerController* PC = GetWorld()->GetFirstPlayerController(); if (!PC || !PC->PlayerCameraManager) return;
		const FVector C = PC->PlayerCameraManager->GetCameraLocation() + PC->PlayerCameraManager->GetCameraRotation().Vector() * 3500.f; TArray<int32> Id; for (int32 I = 0; I < Lamps.Num(); ++I) if (!LampOff.Contains(I) && FVector::DistSquared(Lamps[I], C) < FMath::Square(16000.f) && (bLamps || DeepLamp(I))) Id.Add(I);   // 白天只点亮站房背后的深街
		Id.Sort([&](int32 A, int32 B) { return FVector::DistSquared(Lamps[A], C) < FVector::DistSquared(Lamps[B], C); });
		TArray<int32> Pk; for (int32 X : Id) { bool bOk = true; for (int32 Y : Pk) if (FVector::DistSquared(Lamps[X], Lamps[Y]) < FMath::Square(1300.f)) { bOk = false; break; } if (bOk) Pk.Add(X); if (Pk.Num() >= Pool.Num()) break; } Id = MoveTemp(Pk);   // 路口多盏灯挤在一起会过曝
		for (int32 I = 0; I < Pool.Num(); ++I) { Pool[I]->SetVisibility(Id.IsValidIndex(I)); if (Id.IsValidIndex(I)) Pool[I]->SetWorldLocation(Lamps[Id[I]]); } PoolAt = MoveTemp(Id); RedLit = OutLit = 0; if (RedR > 0 || (LampF > 0 && LampF < 1)) for (int32 I = 0; I < Pool.Num(); ++I) LightLamp(I);
	}
}

void ASACity::Hear(const FVector& C, float R, TArray<FHeard>& Out) const
{
	for (int32 K = 0; K < Fleets.Num(); ++K) if (Fleets[K].bCar) for (int32 I = 0; I < Fleets[K].T.Num(); ++I)
	{
		const FMover& M = Fleets[K].M[I]; if (M.bGone || M.bOut) continue; const FTransform& X = Fleets[K].T[I]; if (FVector::DistSquared(X.GetLocation(), C) < R * R) Out.Add({ K * 4096 + I, X.GetLocation(), X.GetUnitAxis(EAxis::X) * M.V, 0, !Fleets[K].bReal });
	}
	for (int32 I = 0; I < Rigs.Num(); ++I) if (const ASATraffic* A = Rigs[I]; A && A->bActive && !A->bPark && FVector::DistSquared(A->GetActorLocation(), C) < R * R)   // 换成刚体的车沿用原编号，声音不断
	{
		float S = 0; for (const sa::Wheel& W : A->Chassis->Sim.w) if (W.contact) S = FMath::Max(S, float(FMath::Sqrt(W.slipX * W.slipX + W.slipY * W.slipY))); Out.Add({ A->Kind >= 0 ? A->Kind * 4096 + A->Index : 900000 + I, A->GetActorLocation(), A->GetVelocity(), FMath::Clamp((S - 1.5f) / 6, 0.f, 1.f), A->Kind >= 0 && !Fleets[A->Kind].bReal });
	}
}
void ASACity::HearNpc(const FVector& C, float R, TArray<FHeard>& Out) const
{
	int32 I = 0; for (TActorIterator<ASACar> X(GetWorld()); X; ++X) if (X->bNpc) { ++I; if (FVector::DistSquared(X->GetActorLocation(), C) >= R * R) continue; float S = 0; for (const sa::Wheel& W : X->Sim().w) if (W.contact) S = FMath::Max(S, float(FMath::Sqrt(W.slipX * W.slipX + W.slipY * W.slipY))); Out.Add({ 950000 + I, X->GetActorLocation(), X->GetVelocity(), FMath::Clamp((S - 1.5f) / 6, 0.f, 1.f), false }); }
}
bool ASACity::HearTrain(const FVector& C, FVector& P, FVector& V) const
{
	double B = FMath::Square(30000.); int32 At = -1; for (int32 I = 0; I < Cars.Num(); ++I) if (Cars[I] && Cars[I]->IsVisible()) if (const double D = FVector::DistSquared(Cars[I]->GetComponentLocation(), C); D < B) { B = D; At = I; }
	if (At < 0) return false; P = Cars[At]->GetComponentLocation(); static FVector Last = FVector::ZeroVector; static int32 Id = -1; static double T = 0; static FVector Lv = FVector::ZeroVector; const double Now = GetWorld()->GetTimeSeconds(); if (Id == At && Now > T + 1e-4) Lv = (P - Last) / (Now - T); if (Id != At || Now > T + 1e-4) { Id = At; Last = P; T = Now; } V = Lv; return true;
}
