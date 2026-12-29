using UnrealBuildTool;
public class SpeedAwakening : ModuleRules
{
	public SpeedAwakening(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		bUseUnity = false;   // 各源文件里有同名的文件内变量，不能合并编译；工程放进 git 后引擎默认会合并没改动的文件
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "RenderCore", "RHI", "InputCore", "ApplicationCore", "EnhancedInput", "PhysicsCore", "Chaos", "ProceduralMeshComponent", "Slate", "SlateCore", "Json", "AudioMixer" });
		if (Target.bBuildEditor) PrivateDependencyModuleNames.AddRange(new string[] { "UnrealEd", "MeshDescription", "StaticMeshDescription", "AssetRegistry" });
		// 路网数据随包发布
		foreach (string F in new[] { "city_inst", "city_path", "city_move", "route1", "route3", "route7", "route9", "route10", "hulls", "props", "guards", "roadnet", "map", "zones" }) RuntimeDependencies.Add("$(ProjectDir)/Content/Data/" + F + ".bin", StagedFileType.NonUFS);   // city_mesh.bin 只供烘焙，world.bin 只供灰盒；增减文件后跑 Scripts/check_pack.py --static
		RuntimeDependencies.Add("$(ProjectDir)/Content/Data/cars.json", StagedFileType.NonUFS);
		RuntimeDependencies.Add("$(ProjectDir)/Content/Data/*.txt", StagedFileType.NonUFS);
	}
}
