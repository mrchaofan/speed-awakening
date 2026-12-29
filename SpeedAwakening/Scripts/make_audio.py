"""片头配乐资产：stage3/scripts/make_music.py 生成的 16 bit wav → /Game/Audio，流式、循环、按需载入。可重复运行。
格式必须是 PCM：默认的 Bink 有损编码绕回开头时第一帧缺前文，接缝处信号会掉到 0 几毫秒（实测），PCM 逐采样无损。代价是每首约 39 MB 磁盘，内存仍只占流式缓存。
用法 ue.sh audio [-SAMusicSrc=wav 目录]；默认取工程上一级的 out/引擎"""
import unreal as u, os, re
AT=u.AssetToolsHelpers.get_asset_tools(); EA=u.EditorAssetLibrary; D="/Game/Audio"; log=u.log_warning; bad=0
m=re.search(r'-SAMusicSrc="?([^"\s]+)',u.SystemLibrary.get_command_line()); SRC=m.group(1) if m else os.path.join(os.path.abspath(u.Paths.project_dir()),"..","out","引擎")
for n in("M_Title","M_TitleSlow","M_TitleDrive"):
    f=os.path.join(SRC,n+".wav")
    if not os.path.exists(f): log("SA_AUDIO 缺少 "+f); bad+=1; continue
    t=u.AssetImportTask(); fa=u.SoundFactory(); fa.set_editor_property("auto_create_cue",False)
    for k,v in dict(filename=f,destination_path=D,automated=True,save=False,replace_existing=True,factory=fa).items(): t.set_editor_property(k,v)
    AT.import_asset_tasks([t]); x=u.load_asset(D+"/"+n)
    if not x: log("SA_AUDIO 导入失败 "+n); bad+=1; continue
    for k,v in dict(looping=True,sound_asset_compression_type=u.SoundAssetCompressionType.PCM,loading_behavior=u.SoundWaveLoadingBehavior.LOAD_ON_DEMAND,virtualization_mode=u.VirtualizationMode.PLAY_WHEN_SILENT,priority=90.0).items():
        try: x.set_editor_property(k,v)
        except Exception as e: log("SA_AUDIO 属性 %s：%s"%(k,e)); bad+=1
    EA.save_loaded_asset(x); log("SA_AUDIO %s %.3f s %d 声道 循环 %s 压缩 %s 载入 %s"%(n,x.get_editor_property("duration"),2,x.get_editor_property("looping"),x.get_editor_property("sound_asset_compression_type"),x.get_editor_property("loading_behavior")))
log("SA_AUDIO 完成 失败 %d"%bad)
