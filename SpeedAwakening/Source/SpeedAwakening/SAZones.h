#pragma once
#include "CoreMinimal.h"

/** 重置区。zones.bin 存的是“可以待的地方”（2 m 一格、分层标高与净空），其余都是重置区。由 stage3/scripts/zones.py 生成 */
class FSAZones
{
public:
	static const FSAZones& Get();
	/** P 为车底中心（厘米）。能待返回 nullptr，否则返回中文原因 */
	const TCHAR* Why(const FVector& P) const; bool Out(const FVector& P) const { return W && (P.X < Lo[0] * 100 || P.Y < Lo[1] * 100 || P.X > Hi[0] * 100 || P.Y > Hi[1] * 100); }
private:
	bool Load(); struct FLayer { int32 W = 0, H = 0; const uint8* N = nullptr; const uint8* Z = nullptr; const uint8* V = nullptr; TArray<uint32> At; bool Cell(int32 X, int32 Y, uint32& A, uint32& B) const; };
	TArray<uint8> Raw; FLayer Ok, Bad; int32 W = 0, H = 0; float Ox = 0, Oy = 0, Lo[2] = {}, Hi[2] = {};
};

/** 验收：-SACloseTest=目录 对缺口逐个以 60 / 110 km/h 冲撞；-SAZoneTest=目录 把车放进重置区抽样点。-SAShard=i/n 分片 */
struct FSAZoneTest { static bool Tick(class ASAGameMode* G, float Dt); };
