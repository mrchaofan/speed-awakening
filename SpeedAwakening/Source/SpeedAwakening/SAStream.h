#pragma once
#include "CoreMinimal.h"
#include "Engine/StreamableManager.h"

/** 城市实例的摆放。大批量的按源数据存（每个 32 字节，引擎的 FTransform 要 96），取用时还原，数值与直接构造完全一致；
    数量少的（停放车等每帧遍历的）仍存成品，不增加计算。 */
struct FSATrs
{
	void Set(const float* F, int32 Num, int32 Stride)   // F：x y z yaw pitch sx sy sz …
	{
		bRaw = Num > 3000; if (bRaw) Raw.SetNumUninitialized(Num); else Full.Reserve(Num);
		for (int32 I = 0; I < Num; ++I, F += Stride) if (bRaw) FMemory::Memcpy(&Raw[I], F, sizeof(FRaw)); else Full.Add(Make(*reinterpret_cast<const FRaw*>(F)));
	}
	FTransform operator[](int32 I) const { return I < Raw.Num() ? Make(Raw[I]) : Full[I - Raw.Num()]; }
	int32 Num() const { return Raw.Num() + Full.Num(); }
	void Add(const FTransform& T) { Full.Add(T); }   // 追加的排在后面
	SIZE_T Bytes() const { return Raw.GetAllocatedSize() + Full.GetAllocatedSize(); }
private:
	struct FRaw { float P[3], Yaw, Pitch, S[3]; }; TArray<FRaw> Raw; TArray<FTransform> Full; bool bRaw = false;
	static FTransform Make(const FRaw& R) { return FTransform(FRotator(R.Pitch, R.Yaw, 0), FVector(R.P[0], R.P[1], R.P[2]), FVector(R.S[0], R.S[1], R.S[2])); }
};

/** 资产流送：关注点、按需的异步网格、回收时机。只在游戏线程用。 */
class FSAStream
{
public:
	static FSAStream& Get();
	/** 额外关注点（片头镜头等）。每帧调用；停止调用 2 秒后失效。镜头跳切前 1 秒左右先报目标点，可提前载好 */
	void Focus(const UWorld* W, const FVector& P);
	/** 当前全部关注点：镜头、玩家车、车前 2 秒、额外关注点 */
	void Eyes(const UWorld* W, TArray<FVector, TInlineAllocator<4>>& Out) const;
	/** 车库：异步预取前后各一款车的零件，离开时放掉。I<0 表示离开 */
	void Garage(int32 I);
	/** 记下刚释放了 N 个对象；攒够后在不影响驾驶的时机回收 */
	void Junk(int32 N) { Waste += N; }
	/** 城市建好后调用：头几十帧（一秒内）先不画场景。动态分辨率刚启动时固定按 100% 分配一整套画面缓冲，十来帧后才降到上限 74% 重新分配；
	    两套同时在，显存堆被撑大后引擎不会归还。等它降下来再开始画，就只分配一套。 */
	void Open();
	bool bHold = false;   // 片头画面亮着：车虽停着，回收也等到切镜的黑场
	void Tick(UWorld* W, float Dt);
	/** 异步载入一组网格，好了回调。句柄放掉即可回收 */
	static TSharedPtr<FStreamableHandle> Load(TArray<FSoftObjectPath>&& P, TFunction<void()>&& Done);
private:
	FVector Extra; double ExtraAt = -100; int32 Waste = 0; float Still = 0; double LastGc = 0; int32 Black = 0, Shown = 0; bool bOpened = false, bAsk = false; TWeakObjectPtr<const UWorld> Of; TArray<TSharedPtr<FStreamableHandle>> Cars; 
};
