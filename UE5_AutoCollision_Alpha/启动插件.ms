/*
    UE5 Auto Collision Generator - launcher
    Run this file from 3ds Max. It loads the actual UI script from the Scripts subfolder.
*/
(
    local launcherPath = getSourceFileName()
    if (launcherPath == undefined) or (launcherPath == "") then
    (
        messageBox "无法读取启动文件路径。请在 3ds Max 中通过“脚本 > 运行脚本”打开本文件。" title:"UE5 智能碰撞生成器"
    )
    else
    (
        local pluginRoot = getFilenamePath launcherPath
        local mainScript = pluginRoot + "Scripts\\UE5_AutoCollision_Alpha.ms"
        if doesFileExist mainScript then
        (
            fileIn mainScript
        )
        else
        (
            messageBox ("找不到主脚本：\n" + mainScript + "\n\n请确认插件文件夹内包含 Scripts 子文件夹。") title:"UE5 智能碰撞生成器"
        )
    )
)
