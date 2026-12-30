#include "SAChassis.h"
#include "SACity.h"
#include "SAProps.h"
#include "ProceduralMeshComponent.h"
#include "Chaos/ChaosEngineInterface.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "PBDRigidsSolver.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "Chaos/ContactModification.h"
#include "Chaos/SimCallbackObject.h"
#include "Chaos/ParticleHandle.h"
#include "Physics/Experimental/PhysScene_Chaos.h"

/** 路线上的公交车，与普通车同一套刚体与动力学。车长、轴距、轮径取自模型 T_car4，质量 11 t 沿用街具表；转动惯量按均匀长方体；其余为 10 米级后置柴油公交的常见量级，是估计值，没有对应的实测车 */
static const char* const BusSpec = R"(bus mass 11000
bus cg 3.7 2.2 1.2
bus inertia 14000 115000 112000
bus dims 10.84 2.54 3.22
bus mu 0.75 0.75
bus freq 1.4 1.5
bus aero 4.5 0 0
bus gears 5.3 3.0 1.8 1.25 1
bus final 5.9
bus reverse 5
bus red 2600
bus idle 650
bus torque 650 600 1200 900 1700 900 2600 600 5000 600
bus drive 1 0
bus engineI 2
bus steer 45 20 5 0.8 0
bus brake 11000 9500 20000 20000 420
bus wheelF 2.95 1.13 0.48 0.28 0.08
bus wheelR -2.95 1.13 0.48 0.28 0.08
)";

namespace { sa::V3 M3(const FVector& V, double K = .01) { return { V.X * K, V.Y * K, V.Z * K }; } FVector U3(const sa::V3& V, double K = 100) { return FVector(V.x, V.y, V.z) * K; } }

/** 碰撞接触修正。凸包只有外形，没有结构：真车正撞、侧撞的力由纵梁和门槛承担，高度接近重心；外形最先碰到的却是保险杠下沿或斜的车门，
 *  直接照外形求解会把车头往下按、再沿墙面搓上去，或把对方的车门当斜坡开上去（实测 80 km/h 撞墙重心抬升 79 cm）。
 *  所以车身正立时，撞击的反力只沿水平方向，作用点收到重心高度附近，正面撞击不产生向上的摩擦。落地、托底、翻滚的接触保持原样。 */
struct FSAWallNormals : Chaos::TSimCallbackObject<Chaos::FSimCallbackNoInput, Chaos::FSimCallbackNoOutput, Chaos::ESimCallbackOptions::ContactModification>
{
	static constexpr double Arm = .22, Low = 24, Slide = .10, Roof = 95;   // 作用点到重心的高度差保留比例；低于车底原点多少厘米且法线朝上的算托底；正面撞击的摩擦系数
	using FBodyH = Chaos::FPBDRigidParticleHandle;
	virtual void OnPreSimulate_Internal() override {}
	static void Say(int32 K, const FQuat& Q, const FVector& X, const FVector& P, const FVector& N, double S) { const FVector A = Q.UnrotateVector(P - X), B = Q.UnrotateVector(N); UE_LOG(LogTemp, Display, TEXT("SA_CT %d z%.1f 点 %.0f %.0f %.0f 法 %.2f %.2f %.2f 隙 %.1f"), K, X.Z / 100, A.X, A.Y, A.Z, B.X, B.Y, B.Z, S); }
	static void Lift(Chaos::FContactPairModifier& P, int32 I, const FVector& D) { Chaos::FVec3 A, B; P.GetWorldContactLocations(I, A, B); P.ModifyWorldContactLocations(A + D, B + D, I); }
	virtual void OnContactModification_Internal(Chaos::FCollisionContactModifier& Mod) override
	{
		static const bool bDbg = FParse::Param(FCommandLine::Get(), TEXT("SAContact")), bRaw = FParse::Param(FCommandLine::Get(), TEXT("SARawContact")); if (bRaw) return;
		for (Chaos::FContactPairModifier& P : Mod)
		{
			const auto H = P.GetParticlePair(); FBodyH* A = H[0] ? H[0]->CastToRigidParticle() : nullptr; FBodyH* B = H[1] ? H[1]->CastToRigidParticle() : nullptr;
			auto Car = [](FBodyH* X) { return X && X->ObjectState() == Chaos::EObjectStateType::Dynamic && X->M() >= 600 && X->AngularEtherDrag() < .1; };   // 角阻尼 .02 是车，街具为 .25
			const bool bA = Car(A), bB = Car(B); if (!bA && !bB) continue;
			if (bA && bB)   // 两车
			{
				const FQuat Qa = A->GetQ(), Qb = B->GetQ(); const FVector Ua = Qa.GetAxisZ(), Ub = Qb.GetAxisZ(), Ca = A->GetP() + Qa.RotateVector(A->CenterOfMass()), Cb = B->GetP() + Qb.RotateVector(B->CenterOfMass()), U = (Ua + Ub).GetSafeNormal(); if (Ua.Z < .7 || Ub.Z < .7 || (Ua | Ub) < .8) continue; const bool bBig = FMath::Max(A->M(), B->M()) > 5000; if (FMath::Abs((Ca - Cb) | U) > (bBig ? 110 : 55)) continue; const FVector Cz = !bBig ? (Ca + Cb) * .5 : A->M() < B->M() ? Ca : Cb; bool bAny = false;   // 小车撞大车：力收到小车重心高度，不把小车往上掀或往下按
				for (int32 I = 0; I < P.GetNumContacts(); ++I)
				{
					const FVector N = P.GetWorldNormal(I), W = P.GetWorldContactLocation(I); if (bDbg) Say(1, Qa, A->GetP(), W, N, P.GetSeparation(I)); FVector F = N - U * (N | U); if (F.SizeSquared() < .2) { FVector D = Ca - Cb; D -= U * (D | U); if ((D | F) > 0 || F.SizeSquared() < .01) F = D; if (F.SizeSquared() < 1) continue; }
					Lift(P, I, U * (((Cz - W) | U) * (1 - Arm))); P.ModifyWorldNormal(F.GetSafeNormal(), I); bAny = true;
				}
				if (bAny) { P.ModifyDynamicFriction(Slide * 2); P.ModifyStaticFriction(Slide * 2); } continue;
			}
			FBodyH* C = bA ? A : B; const double Sg = bA ? 1 : -1; const FQuat Q = C->GetQ(); const FVector U = Q.GetAxisZ(), X = C->GetP(), Cm = X + Q.RotateVector(C->CenterOfMass()); if (U.Z < .7) continue; FBodyH* O = bA ? B : A; const bool bLoose = O && O->ObjectState() == Chaos::EObjectStateType::Dynamic; double Front = 0;
			for (int32 I = 0; I < P.GetNumContacts(); ++I)
			{
				const FVector N = P.GetWorldNormal(I) * Sg, W = P.GetWorldContactLocation(I); const double Nz = N | U; if (bDbg) Say(bLoose ? 2 : 0, Q, X, W, N, P.GetSeparation(I)); const FVector L = Q.UnrotateVector(W - X); const bool bDown = !bLoose && Nz < -.12 && L.Z < Roof, bSteep = Nz > .12 || bDown; if (bSteep && !bDown && L.Z < Low) continue; if (!bDown && Nz < -.5) continue;   // 车身压进护栏钢管或台阶下沿时，最近的推出方向可能朝下，会把车按进路面卡死；真正的顶板只会碰到车顶
				FVector F = N - U * Nz; if (bSteep) { if (F.SizeSquared() < .06) { const FVector Sd = FMath::Abs(L.Y) > 45 ? Q.GetAxisY() * -FMath::Sign(L.Y) : Q.GetAxisX() * -FMath::Sign(L.X); F = Sd - U * (Sd | U); } } else if (F.SizeSquared() < .2) continue;
				F = F.GetSafeNormal(); Lift(P, I, U * (((Cm - W) | U) * (1 - Arm))); P.ModifyWorldNormal(F * Sg, I); Front = FMath::Max(Front, FMath::Abs(F | Q.GetAxisX()));
			}
			if (Front > .6) { P.ModifyDynamicFriction(Slide); P.ModifyStaticFriction(Slide); }
		}
	}
};
void USAChassis::RegisterWallFix(UWorld* W)
{
	static TWeakObjectPtr<UWorld> Done; if (!W || Done.Get() == W) return; if (FPhysScene* S = W->GetPhysicsScene()) if (auto* Sv = S->GetSolver()) { Sv->CreateAndRegisterSimCallbackObject_External<FSAWallNormals>(); Done = W; Preload(W); }
}

const TArray<FSAHull>& USAChassis::Library(const FString& Id)
{
	static TMap<FString, TArray<FSAHull>> L; static TArray<FSAHull> None;
	if (!L.Num())
	{
		TArray<uint8> B; if (FFileHelper::LoadFileToArray(B, *(FPaths::ProjectContentDir() / TEXT("Data/hulls.bin"))) && !FMemory::Memcmp(B.GetData(), "SAH1", 4))
		{
			const uint8* P = B.GetData() + 4; auto I = [&] { int32 V; FMemory::Memcpy(&V, P, 4); P += 4; return V; }; auto S = [&](int32 N) { const FString X = UTF8_TO_TCHAR(reinterpret_cast<const char*>(P)); P += N; return X; };
			const int32 NC = I(); for (int32 C = 0; C < NC; ++C) { const FString K = S(16); auto& A = L.Add(K); A.SetNum(I()); for (FSAHull& H : A) { H.Part = S(32); H.V.SetNum(I()); for (FVector& V : H.V) { float F[3]; FMemory::Memcpy(F, P, 12); P += 12; V = FVector(F[0], F[1], F[2]); } } }
		}
		if (!L.Num()) UE_LOG(LogTemp, Error, TEXT("SA_CAR hulls.bin 读取失败"));
		if (const FSAPropSpec* S = FSAPropSpec::All().Find(TEXT("T_car4")); S && S->P.Num()) { static const TCHAR* const N[] = { TEXT("BusRear"), TEXT("BusRearMid"), TEXT("BusMid"), TEXT("BusFrontMid"), TEXT("BusFront") }; auto& A = L.Add(TEXT("bus")); for (int32 I = 0; I < S->P[0].H.Num(); ++I) A.Add({ N[FMath::Min(I, 4)], S->P[0].H[I] }); }
	}
	const auto* R = L.Find(Id); return R ? *R : None;
}
const sa::Spec& USAChassis::SpecOf(const FString& Id)
{
	static std::map<std::string, sa::Spec> M; if (M.empty()) { FString S; FFileHelper::LoadFileToString(S, *(FPaths::ProjectContentDir() / TEXT("Data/physics.txt"))); M = sa::Spec::load(TCHAR_TO_UTF8(*S)); if (!M.empty()) M.merge(sa::Spec::load(BusSpec)); if (M.empty()) { UE_LOG(LogTemp, Error, TEXT("SA_CAR physics.txt 读取失败")); M["e46gtr"]; } }
	const auto I = M.find(TCHAR_TO_UTF8(*Id)); return I != M.end() ? I->second : M.begin()->second;
}

USAChassis::USAChassis()
{
	SetCollisionObjectType(ECC_Vehicle); SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); SetCollisionResponseToAllChannels(ECR_Block); SetCollisionResponseToChannel(ECC_Visibility, ECR_Ignore); SetCollisionResponseToChannel(ECC_Camera, ECR_Ignore);
	BodyInstance.bSimulatePhysics = true; BodyInstance.bNotifyRigidBodyCollision = true; BodyInstance.LinearDamping = 0; BodyInstance.AngularDamping = .02f; BodyInstance.bUseCCD = true; BodyInstance.SetOverrideMaxDepenetrationVelocity(true); BodyInstance.SetMaxDepenetrationVelocity(150.f); /* 凹陷后外形重建会留下穿插，慢慢推开，不能一步弹出 */ BodyInstance.SleepFamily = ESleepFamily::Custom; BodyInstance.CustomSleepThresholdMultiplier = 0; bHiddenInGame = true; SetGenerateOverlapEvents(false); Mobility = EComponentMobility::Movable;
}

FVector USAChassis::DentAt(const TArray<FSADent>& D, const FVector& P)
{
	FVector O = FVector::ZeroVector; for (const FSADent& X : D) { const double Q = 1 - FVector::DistSquared(P, X.P) / FMath::Max(X.R * X.R, 1.f); if (Q > 0) O += X.D * Q * Q; } return O.GetClampedToMaxSize(70);
}
void USAChassis::PushDents(UMaterialInstanceDynamic* M, const TArray<FSADent>& D)
{
	M->SetScalarParameterValue(TEXT("DT"), D.Num() > 0); for (int32 I = 0; I < MaxDent; ++I) { const FSADent X = D.IsValidIndex(I) ? D[I] : FSADent(); M->SetVectorParameterValue(*FString::Printf(TEXT("DP%d"), I), FLinearColor(X.P.X, X.P.Y, X.P.Z, FMath::Max(X.R, 1.f))); M->SetVectorParameterValue(*FString::Printf(TEXT("DD%d"), I), FLinearColor(X.D.X, X.D.Y, X.D.Z, 0)); }
}

void USAChassis::Setup(const FString& Id, const TSet<FString>& Wear) { CarId = Id; Worn = Wear; Sim.init(SpecOf(Id)); Drv.reset(); Lost.Reset(); Dents.Reset(); Energy.Reset(); Absorbed = 0; Heal(); Rebuild(); }
void USAChassis::Repair() { Heal(); if (!Dents.Num() && !Lost.Num() && !Energy.Num()) return; Dents.Reset(); Lost.Reset(); Energy.Reset(); Absorbed = 0; Rebuild(); }
void USAChassis::DropPart(const FString& P) { if (!Lost.Contains(P)) { Lost.Add(P); Rebuild(); } }

/** 完好零件的凸包按车型只算一次，全部车共用。撞击和换刚体时只重算真正变形的零件，不再整车重算（原先每次约 12 ms，都在主线程） */
struct FSAHullCache { TArray<FKConvexElem> E; TArray<Chaos::FConvexPtr> M; };
/** 引擎只给“属于游戏世界”的 BodySetup 现场生成凸包；建在临时包里的，编辑器里靠 DDC 有碰撞，独立包里是空的。所以一律在世界里生成，再把结果交给调用方 */
void USAChassis::CookHulls(UWorld* W, const TArray<FKConvexElem>& E, TArray<Chaos::FConvexPtr>& M)
{
	UBodySetup* B = NewObject<UBodySetup>(W ? static_cast<UObject*>(W) : GetTransientPackage()); B->BodySetupGuid = FGuid::NewGuid(); B->bGenerateMirroredCollision = false; B->CollisionTraceFlag = CTF_UseSimpleAsComplex; B->AggGeom.ConvexElems = E; B->bHasCookedCollisionData = true; B->CreatePhysicsMeshes(); M.Reset(); int32 Bad = 0; for (const FKConvexElem& X : B->AggGeom.ConvexElems) { M.Add(X.GetChaosConvexMesh()); Bad += !M.Last(); }
	if (Bad && W && W->IsGameWorld()) UE_LOG(LogTemp, Error, TEXT("SA_HULL 凸包生成失败 %d/%d"), Bad, E.Num());
}
static const FSAHullCache& HullCache(UWorld* W, const FString& Id)
{
	static TMap<FString, TUniquePtr<FSAHullCache>> All; auto& C = All.FindOrAdd(Id);
	if (!C) { C = MakeUnique<FSAHullCache>(); for (const FSAHull& H : USAChassis::Library(Id)) { FKConvexElem& X = C->E.AddDefaulted_GetRef(); X.VertexData = H.V; X.UpdateElemBox(); } }
	if (C->M.Num() != C->E.Num() || C->M.Contains(nullptr)) USAChassis::CookHulls(W, C->E, C->M);
	return *C;
}
void USAChassis::Preload(UWorld* W) { for (const TCHAR* Id : { TEXT("e46gtr"), TEXT("ae86"), TEXT("e30m3"), TEXT("santana"), TEXT("golf2"), TEXT("r34"), TEXT("supra"), TEXT("fd3s"), TEXT("nsx"), TEXT("evo9"), TEXT("p993"), TEXT("r35"), TEXT("f40"), TEXT("p406"), TEXT("v60"), TEXT("bus") }) if (Library(Id).Num()) HullCache(W, Id); }

/** 由零件凸包（叠加凹陷）重建刚体；保留当前速度。 */
void USAChassis::Rebuild()
{ FSASlow Sl(TEXT("凸包重建"));
	const TArray<FSAHull>& L = Library(CarId); const FSAHullCache& C = HullCache(GetWorld(), CarId); Live.Reset(); Box.Init(); const bool bWas = IsRegistered() && BodyInstance.IsValidBodyInstance() && IsSimulatingPhysics(); const FVector V = bWas ? GetPhysicsLinearVelocity() : FVector::ZeroVector, W = bWas ? GetPhysicsAngularVelocityInRadians() : FVector::ZeroVector;
	TArray<FKConvexElem> Ne; TArray<int32> At; TArray<Chaos::FConvexPtr> M;   // 变形的零件单独重算
	UBodySetup* B = NewObject<UBodySetup>(this); B->BodySetupGuid = FGuid::NewGuid(); B->bGenerateMirroredCollision = false; B->CollisionTraceFlag = CTF_UseSimpleAsComplex; auto& Out = B->AggGeom.ConvexElems; Out.Reserve(L.Num());
	for (int32 I = 0; I < L.Num(); ++I)
	{
		const FSAHull& H = L[I]; if (Lost.Contains(H.Part) || (Worn.Num() ? !Worn.Contains(H.Part) && !H.Part.StartsWith(TEXT("Wheel")) : H.Part.Contains(TEXT("_")))) continue;
		FSAHull& Q = Live.Add_GetRef(H); bool bMove = false; if (Dents.Num() && !H.Part.StartsWith(TEXT("Wheel"))) for (FVector& X : Q.V) { const FVector D = DentAt(Dents, X); if (D.SizeSquared() > 1e-4) { X += D; bMove = true; } }
		if (bMove) { FKConvexElem& E = Ne.AddDefaulted_GetRef(); E.VertexData = Q.V; E.UpdateElemBox(); At.Add(Out.AddDefaulted()); M.Add(nullptr); }
		else { Out.Add(C.E[I]); Chaos::FConvexPtr P = C.M[I]; if (P) Out.Last().SetConvexMeshObject(MoveTemp(P), FKConvexElem::EConvexDataUpdateMethod::UpdateConvexDataOnlyIfMissing); }
		for (const FVector& X : Q.V) Box += X;
	}
	if (Ne.Num()) { CookHulls(GetWorld(), Ne, M); for (int32 I = 0; I < At.Num(); ++I) { Out[At[I]] = Ne[I]; if (M[I]) Out[At[I]].SetConvexMeshObject(MoveTemp(M[I]), FKConvexElem::EConvexDataUpdateMethod::UpdateConvexDataOnlyIfMissing); } }
	if (!Phys) { Phys = NewObject<UPhysicalMaterial>(this); Phys->Friction = Phys->StaticFriction = .32f; Phys->Restitution = .06f; Phys->bOverrideFrictionCombineMode = Phys->bOverrideRestitutionCombineMode = true; Phys->FrictionCombineMode = Phys->RestitutionCombineMode = EFrictionCombineMode::Min; }
	B->PhysMaterial = Phys; B->bHasCookedCollisionData = true; B->bCreatedPhysicsMeshes = true; Body = B; BodyInstance.SetPhysMaterialOverride(Phys);
	if (IsRegistered()) { UpdateBounds(); RecreatePhysicsState(); if (bWas) { SetPhysicsLinearVelocity(V); SetPhysicsAngularVelocityInRadians(W); } }
}
void USAChassis::OnCreatePhysicsState() { Super::OnCreatePhysicsState(); ApplyMass(); if (GetWorld() && GetWorld()->IsGameWorld()) RegisterWallFix(GetWorld()); }

/** 质量、重心与转动惯量取自车型档案，不用凸包体积推算。 */
void USAChassis::ApplyMass()
{
	const sa::Spec& S = Sim.s; if (!BodyInstance.IsValidBodyInstance() || S.gears.empty()) return; const FVector C((S.wb() * .5 - S.a) * 100, 0, S.h * 100), I(S.I.x * 1e4, S.I.y * 1e4, S.I.z * 1e4);
	FPhysicsCommand::ExecuteWrite(BodyInstance.GetPhysicsActor(), [&](const FPhysicsActorHandle& H) { FPhysicsInterface::SetMass_AssumesLocked(H, S.mass); FPhysicsInterface::SetMassSpaceInertiaTensor_AssumesLocked(H, I); FPhysicsInterface::SetComLocalPose_AssumesLocked(H, FTransform(C)); FPhysicsInterface::SetSleepEnergyThreshold_AssumesLocked(H, 0); FPhysicsInterface::SetSolverPositionIterationCount_AssumesLocked(H, 10); });
}

void USAChassis::Halt()
{
	SetPhysicsLinearVelocity(FVector::ZeroVector); SetPhysicsAngularVelocityInRadians(FVector::ZeroVector); LastV = PreV = FVector::ZeroVector; for (auto& W : Sim.w) W.omega = 0; if (Sim.gear > 1) Sim.gear = 1; Sim.engine = Sim.s.idle * PI / 30; Sim.clutch = 0;
}

void USAChassis::Teleport(const FTransform& T, float Sp)
{
	SetWorldTransform(T, false, nullptr, ETeleportType::ResetPhysics); const FVector V = T.GetRotation().GetForwardVector() * Sp; SetPhysicsLinearVelocity(V); SetPhysicsAngularVelocityInRadians(FVector::ZeroVector); Sim.reset(); Drv.reset(); Hist.Reset(); LastV = PreV = V;
	const double S = Sp * .01; if (S > 1) { int32 N = 1; const int32 Mx = Sim.s.gears.size(); while (N < Mx && S / Sim.s.ax[1].r * Sim.s.gears[N - 1] * Sim.s.final * 9.549 > Sim.s.red * .6) ++N; Sim.gear = N; for (int32 I = 0; I < 4; ++I) Sim.w[I].omega = S / Sim.s.ax[I / 2].r; Sim.engine = S / Sim.s.ax[1].r * Sim.ratio(); Sim.clutch = 1; }
}

void USAChassis::Step(float Dt)
{
	if (!BodyInstance.IsValidBodyInstance() || Sim.s.gears.empty()) return; FBodyInstanceAsyncPhysicsTickHandle H = GetBodyInstanceAsyncPhysicsTickHandle(); if (!H.IsValid()) return;
	const FQuat Q = H->R(); const FVector X = H->X(), V = H->V(), W = H->W(); sa::Body B; B.p = M3(X + Q.RotateVector(H->CenterOfMass())); B.f = M3(Q.GetAxisX(), 1); B.r = M3(Q.GetAxisY(), 1); B.u = M3(Q.GetAxisZ(), 1); B.v = M3(V); B.w = M3(W, 1); LastV = V; if (Hist.Num() >= 10) Hist.RemoveAt(0, EAllowShrinking::No); Hist.Add(V); PreV = Hist[0];
	sa::Telemetry T = sa::telemetry(Sim); T.mu *= RoadGrip; T.hand = Cmd.bHand;   // 湿路上可用的转向范围按实际抓地缩小，手感与干路一致
	sa::Input In; if (Cmd.bDirect) { In.steer = Cmd.Steer; In.throttle = Cmd.KeyThrottle; In.brake = Cmd.KeyBrake; } else { In.steer = Drv.update(Dt, Cmd.KeySteer, Cmd.KeyThrottle, Cmd.KeyBrake, Cmd.PadSteer, Cmd.PadThrottle, Cmd.PadBrake, T); In.throttle = Drv.throttle; In.brake = Drv.brake; In.clutch = Drv.clutch; In.keepGear = Drv.keepGear; }
	const int64 Sn = ++Tape->Step; if (Tape->bOn) Tape->Q.Enqueue({ Sn, Dt, float(Drv.steer), X, Q });   // 计时与录制用
	In.handbrake = Cmd.bHand || Sn <= Tape->Hold; In.shift = Cmd.Shift; Cmd.Shift = 0;
	FCollisionQueryParams Pm(NAME_None, false, GetOwner()); UWorld* Wd = GetWorld();
	auto Ray = [&](const sa::V3& A, const sa::V3& D, double L) { sa::Ray R; FHitResult Ht; const FVector S = U3(A); if (Wd->LineTraceSingleByChannel(Ht, S, S + U3(D) * L, ECC_Visibility, Pm)) { R.hit = !Ht.bStartPenetrating; R.t = Ht.Distance * .01; R.n = M3(Ht.ImpactNormal, 1); float* G = Grip.Find(Ht.Component); if (!G) { const FString N = Ht.Component.IsValid() && Cast<UStaticMeshComponent>(Ht.Component.Get()) && Cast<UStaticMeshComponent>(Ht.Component.Get())->GetStaticMesh() ? SASurfName(Cast<UStaticMeshComponent>(Ht.Component.Get())->GetStaticMesh()->GetName()) : FString(); G = &Grip.Add(Ht.Component, N.StartsWith(TEXT("W_terrain")) ? .55f : N.StartsWith(TEXT("W_side")) || N.StartsWith(TEXT("W_plaza")) ? .92f : 1.f); } R.mu = *G * RoadGrip.load(std::memory_order_relaxed); } return R; };
	sa::V3 F, Tq; Sim.step(Dt, B, In, Ray, F, Tq); if (!FMath::IsFinite(F.x + F.y + F.z + Tq.x + Tq.y + Tq.z)) { UE_LOG(LogTemp, Error, TEXT("SA_PHYS 数值异常，已复位")); Sim.reset(); return; }
	H->AddForce(U3(F)); H->AddTorque(U3(Tq, 1e4));
}

/** 冲量 → 吸收能量 → CRASH3 刚度换算溃缩 → 凹陷与零件受损。 */
void USAChassis::Hit(const FVector& Impulse, const FHitResult& H, const FVector& OtherV, bool bStat, float OtherMass)
{
	const ASAProp* Pr = Cast<ASAProp>(H.GetActor()); const bool bStatic = bStat && !(Pr && Pr->bDyn); const float OtherM = Pr && Pr->bDyn ? Pr->Mass : OtherMass;   // 能动的街具按真实质量算，不当墙
	const double Now = GetWorld()->GetTimeSeconds(); const float J = Impulse.Size() * .01f; if (J < 40 || Now < CrushUntil) return; FVector N = Impulse.GetSafeNormal(); if (N.IsNearlyZero()) N = H.ImpactNormal; if (FMath::Abs(N.Z) > .75f) return;
	const FTransform T = GetComponentTransform(); if ((H.ImpactPoint - T.TransformPosition(FVector(0, 0, 50))).Dot(N) > 0) N = -N; const float Vn = FMath::Max(-(PreV - OtherV).Dot(N) * .01f, 0.f); const float M = Sim.s.mass, Me = bStatic ? M : M * OtherM / (M + OtherM); float E = FMath::Min(.5f * J * Vn, .5f * Me * Vn * Vn); if (!bStatic) E *= OtherM / (M + OtherM) * 1.f; if (E < 220) return;
	const FVector Pl = T.InverseTransformPosition(H.ImpactPoint), Nl = T.InverseTransformVectorNoScale(N); Absorbed += E; if (Now > Shield && Hp > 0) { HurtAt = Now; Hp = FMath::Max(Hp - E, 0.f); if (Hp <= 0) { DeadAt = Now; UE_LOG(LogTemp, Display, TEXT("SA_HP %s 血量清零"), *CarId); } }
	// 离接触点最近的零件
	FString Part; float Best = 1e9f; for (const FSAHull& Q : Live) { if (Q.Part.StartsWith(TEXT("Wheel"))) continue; FBox Bx(Q.V); const float D = Bx.ComputeSquaredDistanceToPoint(Pl) + Bx.GetExtent().Size() * .5f; if (D < Best) { Best = D; Part = Q.Part; } } LastParts = { Part };
	// 平面撞击会铺满车头：沿横向探两侧是否同样受阻
	TArray<FVector> At{ Pl }; const bool bFront = FMath::Abs(Nl.X) > .75f; if (bStatic && E > 9000) { const FVector Side = bFront ? FVector::YAxisVector : FVector::XAxisVector; for (float O : { -58.f, 58.f }) { FVector C = Pl + Side * O; if (bFront && FMath::Abs(C.Y) > Sim.s.W * 50) continue; const FVector S = T.TransformPosition(C + Nl * 60); FHitResult R; FCollisionQueryParams Pm(NAME_None, false, GetOwner()); if (GetWorld()->LineTraceSingleByChannel(R, S, T.TransformPosition(C - Nl * 25), ECC_Visibility, Pm)) At.Add(C); } }
	const float Wd = .45f + .45f * At.Num(), A = bFront ? 48e3f : 26e3f, Bk = bFront ? 300e3f : 210e3f, G0 = A * A / (2 * Bk), Ew = E / Wd; float C = Ew < 800 ? Ew / A * .5f : (-A + FMath::Sqrt(FMath::Max(A * A - 2 * Bk * (G0 * .0f - Ew), 0.f))) / Bk; C = FMath::Clamp(C * 100, 0.f, 62.f);
	if (C > .6f)
	{
		for (const FVector& P : At)
		{
			FSADent D; D.P = P; D.D = Nl * C; D.R = 26 + C * 1.7f; FSADent* Near = Dents.FindByPredicate([&](const FSADent& X) { return FVector::DistSquared(X.P, P) < 30 * 30; });
			if (Near) { Near->D = (Near->D + D.D * .8f).GetClampedToMaxSize(62); Near->R = FMath::Max(Near->R, D.R); } else if (Dents.Num() < MaxDent) Dents.Add(D); else { int32 K = 0; for (int32 I = 1; I < Dents.Num(); ++I) if (Dents[I].D.SizeSquared() < Dents[K].D.SizeSquared()) K = I; if (Dents[K].D.SizeSquared() < D.D.SizeSquared()) Dents[K] = D; }
		}
		if (C > 2.5f)
		{
			Rebuild(); CrushUntil = Now + (bStatic ? .22 : .06);
			if (bStatic) { const FVector V = GetPhysicsLinearVelocity(); SetPhysicsLinearVelocity(V - N * V.Dot(N) - N * Vn * 100 * .5f); }   // 溃缩需要行程：外形让出空间后，车继续压入，余能由第二次接触吸收
		}
	}
	const auto* Hc = Cast<UStaticMeshComponent>(H.GetComponent()); const FString Who = (bStatic ? GetNameSafe(H.GetActor()) + TEXT("/") + GetNameSafe(H.GetComponent()) + TEXT("/") + (Hc ? GetNameSafe(Hc->GetStaticMesh()) : FString()) + FString::Printf(TEXT(" %d "), H.Item) + H.ImpactPoint.ToCompactString() : FString());
	float& Pe = Energy.FindOrAdd(Part); Pe += E; if (OnPart) OnPart(Part, Pe, H.ImpactPoint, N); UE_LOG(LogTemp, Display, TEXT("SA_HIT %s 零件 %s 法向 %.1f m/s 冲量 %.0f N·s 吸能 %.1f kJ 溃缩 %.1f cm 静物 %d %s"), *CarId, *Part, Vn, J, E / 1000, C, bStatic, *Who);
}

ASADebris::ASADebris() { Root = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Root")); RootComponent = Root; Root->bUseComplexAsSimpleCollision = false; }
void ASADebris::Launch(const FString& Id, const FString& Part, const TArray<UStaticMeshComponent*>& Src, const FTransform& T, const FVector& V, const FVector& W)
{
	const FString Base = Part.EndsWith(TEXT("#cb")) ? Part.LeftChop(3) : Part; FBox B(ForceInit); for (const FSAHull& H : USAChassis::Library(Id)) if (H.Part == Base) for (const FVector& X : H.V) B += X; if (!B.IsValid) { Destroy(); return; } const FVector C = B.GetCenter();
	SetActorTransform(FTransform(T.GetRotation(), T.TransformPosition(C))); for (const FSAHull& H : USAChassis::Library(Id)) if (H.Part == Base) { TArray<FVector> Q = H.V; for (FVector& X : Q) X -= C; Root->AddCollisionConvexMesh(Q); }
	for (UStaticMeshComponent* S : Src) { UStaticMeshComponent* M = NewObject<UStaticMeshComponent>(this); M->SetMobility(EComponentMobility::Movable); M->SetupAttachment(Root); M->SetStaticMesh(S->GetStaticMesh()); for (int32 I = 0; I < S->GetNumMaterials(); ++I) M->SetMaterial(I, S->GetMaterial(I)); M->SetCollisionEnabled(ECollisionEnabled::NoCollision); M->SetRelativeLocation(-C); M->RegisterComponent(); }
	Root->SetCollisionObjectType(ECC_PhysicsBody); Root->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); Root->SetCollisionResponseToAllChannels(ECR_Block); Root->SetCollisionResponseToChannel(ECC_Vehicle, ECR_Ignore); Root->SetCollisionResponseToChannel(ECC_Visibility, ECR_Ignore); Root->SetCollisionResponseToChannel(ECC_Camera, ECR_Ignore); Root->SetSimulatePhysics(true); Root->SetMassOverrideInKg(NAME_None, FMath::Clamp(B.GetVolume() * 6e-5f, 1.f, 28.f)); Root->SetPhysicsLinearVelocity(V); Root->SetPhysicsAngularVelocityInRadians(W); SetLifeSpan(30.f);
}
