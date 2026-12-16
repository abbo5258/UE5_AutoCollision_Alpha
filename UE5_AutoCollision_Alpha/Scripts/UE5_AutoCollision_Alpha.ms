/*
    UE5 Auto Collision Generator - V2.0 Alpha
    3ds Max 2024 / MAXScript front end + Python CoACD and voxel UBX workers.

    Features in this build:
      - Batch selected geometry nodes.
      - CoACD: multiple UCX convex hulls.
      - User controls: max vertices per UCX hull and non-manifold preprocessing resolution.
      - Progress/status display. CoACD's native API does not expose an iteration percentage;
        its RUN stage therefore uses an indeterminate progress animation.
      - UBX: voxel surface/interior detection + deterministic greedy cuboid merge, based on
        the MIT/Apache-2.0 rne_collision_bake algorithm. The Max side creates native Box primitives.

    Before production use, validate source/export transforms and FBX import in the user's UE5 project.
*/

global UE5AC_ScriptDir = getFilenamePath (getSourceFileName())
global UE5AC_Root = getFilenamePath (substring UE5AC_ScriptDir 1 (UE5AC_ScriptDir.count - 1))
global UE5AC_Rollout
try(destroyDialog UE5AC_Rollout)catch()

fn UE5AC_Quote s = ("\"" + (s as string) + "\"")
fn UE5AC_SafeName s =
(
    local rx = dotNetClass "System.Text.RegularExpressions.Regex"
    rx.Replace (s as string) "[\\\\/:*?\"<>|]" "_"
)
fn UE5AC_MakeDir p =
(
    if not (doesDirectoryExist p) do makeDir p all:true
    doesDirectoryExist p
)
fn UE5AC_GetNewNodes oldHandles =
(
    for n in objects where (findItem oldHandles n.handle) == 0 collect n
)

-- UBX uses its own minimal OBJ writer instead of the installed OBJ exporter.
-- snapshotAsMesh returns the evaluated world-state mesh. Autodesk documents
-- objectTransform as the complete geometry-to-world matrix (Object Offset *
-- Node Transform, including parent effects). Use its inverse to recover the
-- original geometry/object space. This is essential when the pivot was moved
-- with Affect Pivot Only: node.transform alone does not include Object Offset.
fn UE5AC_NumString v = formattedPrint (v as float) format:"0.17g" userLocale:false

fn UE5AC_WriteLocalOBJ sourceNode filePath originPath debugPath =
(
    local meshValue = undefined
    local fileStream = undefined
    local originStream = undefined
    local debugStream = undefined
    local ok = false

    try
    (
        meshValue = snapshotAsMesh sourceNode
        if meshValue != undefined then
        (
            local sourceObjectTM = sourceNode.objectTransform
            local invSourceObjectTM = inverse sourceObjectTM
            local vertexCount = getNumVerts meshValue
            local faceCount = getNumFaces meshValue
            local localVertices = #()

            if vertexCount >= 3 and faceCount >= 1 then
            (
                local minP = [1e30,1e30,1e30]
                local maxP = [-1e30,-1e30,-1e30]
                local worldMin = [1e30,1e30,1e30]
                local worldMax = [-1e30,-1e30,-1e30]
                for vi = 1 to vertexCount do
                (
                    local worldVertex = in coordsys world (getVert meshValue vi)
                    local localVertex = worldVertex * invSourceObjectTM
                    append localVertices localVertex
                    worldMin = [amin worldMin.x worldVertex.x, amin worldMin.y worldVertex.y, amin worldMin.z worldVertex.z]
                    worldMax = [amax worldMax.x worldVertex.x, amax worldMax.y worldVertex.y, amax worldMax.z worldVertex.z]
                    minP = [amin minP.x localVertex.x, amin minP.y localVertex.y, amin minP.z localVertex.z]
                    maxP = [amax maxP.x localVertex.x, amax maxP.y localVertex.y, amax maxP.z localVertex.z]
                )

                -- Rebase around the evaluated geometry bounds, not the pivot.
                -- Store the offset in OBJECT space; output boxes use objectTransform.
                local originShift = (minP + maxP) * 0.5
                fileStream = createFile filePath
                originStream = createFile originPath
                try(debugStream = createFile debugPath)catch(debugStream = undefined)
                if fileStream != undefined and originStream != undefined then
                (
                    format "# UE5AC rebased source-object geometry\n" to:fileStream
                    format "% % %\n" (UE5AC_NumString originShift.x) (UE5AC_NumString originShift.y) (UE5AC_NumString originShift.z) to:originStream
                    if debugStream != undefined do
                    (
                        format "Source node: %\n" sourceNode.name to:debugStream
                        format "Node transform: %\n" sourceNode.transform to:debugStream
                        format "Object transform: %\n" sourceObjectTM to:debugStream
                        format "Object offset pos=% rot=% scale=%\n" sourceNode.objectOffsetPos sourceNode.objectOffsetRot sourceNode.objectOffsetScale to:debugStream
                        format "Snapshot world bounds: min=% max=%\n" worldMin worldMax to:debugStream
                        format "Recovered object bounds: min=% max=%\n" minP maxP to:debugStream
                        format "Rebase originShift (object space): %\n" originShift to:debugStream
                        format "Vertex count=% Face count=%\n" vertexCount faceCount to:debugStream
                    )

                    for vi = 1 to vertexCount do
                    (
                        local rebasedVertex = localVertices[vi] - originShift
                        format "v % % %\n" (UE5AC_NumString rebasedVertex.x) (UE5AC_NumString rebasedVertex.y) (UE5AC_NumString rebasedVertex.z) to:fileStream
                    )

                    for fi = 1 to faceCount do
                    (
                        local faceIndices = getFace meshValue fi
                        format "f % % %\n" (faceIndices.x as integer) (faceIndices.y as integer) (faceIndices.z as integer) to:fileStream
                    )

                    close fileStream
                    fileStream = undefined
                    close originStream
                    originStream = undefined
                    if debugStream != undefined do (close debugStream; debugStream = undefined)
                    ok = doesFileExist filePath and doesFileExist originPath
                )
            )
        )
    )
    catch
    (
        ok = false
        try(if fileStream != undefined do close fileStream)catch()
        try(if originStream != undefined do close originStream)catch()
        try(if debugStream != undefined do close debugStream)catch()
    )

    ok
)

fn UE5AC_ReadOriginOffset filePath =
(
    local result = [0,0,0]
    if doesFileExist filePath do
    (
        local f = undefined
        try(f = openFile filePath mode:"r")catch(f = undefined)
        if f != undefined do
        (
            local line = ""
            try(line = readLine f)catch(line = "")
            try(close f)catch()
            local vals = filterString line " "
            if vals.count >= 3 do
            (
                try(result = [vals[1] as float, vals[2] as float, vals[3] as float])catch(result = [0,0,0])
            )
        )
    )
    result
)

-- A standard UBX must remain a true rectangular box. If the source node
-- transform contains shear (commonly caused by a rotated child under a
-- non-uniformly-scaled parent), assigning that matrix to a Max Box PRS node
-- can change its width/axes. In that case skip UBX rather than silently drift.
fn UE5AC_TransformHasShear tm tolerance:0.001 =
(
    local ax = tm.row1
    local ay = tm.row2
    local az = tm.row3
    local lx = length ax
    local ly = length ay
    local lz = length az
    if (lx < 1e-8 or ly < 1e-8 or lz < 1e-8) then return true
    ax = ax / lx
    ay = ay / ly
    az = az / lz
    (abs (dot ax ay) > tolerance) or (abs (dot ax az) > tolerance) or (abs (dot ay az) > tolerance)
)

rollout UE5AC_Rollout "UE5 智能碰撞生成器 V2.0 Alpha" width:410 height:620
(
    label lblIntro "UE5 自定义碰撞 · UCX 凸分解 + UBX 自动盒体" pos:[12,10] width:386 height:18

    groupBox grpEngine "后台引擎" pos:[10,34] width:390 height:74
    editText edtPython "Python：" pos:[20,56] width:315 height:18 text:(UE5AC_Root + ".venv\\Scripts\\python.exe")
    button btnBrowsePython "..." pos:[342,55] width:48 height:20
    button btnCheck "检查环境" pos:[20,82] width:100 height:20
    label lblStatus "状态：未检查" pos:[132,85] width:250 height:16

    groupBox grpUCX "UCX 凸分解参数" pos:[10,116] width:390 height:148
    spinner spMaxHulls "每个模型最大凸包数：" pos:[22,139] width:350 height:18 range:[1,256,100] type:#integer
    spinner spThreshold "分解阈值（小=更精细）：" pos:[22,169] width:350 height:18 range:[0.01,1.0,0.01] type:#float scale:0.01
    spinner spMaxChVertex "每个凸包最大顶点数：" pos:[22,199] width:350 height:18 range:[4,64,16] type:#integer
    spinner spPrepResolution "非流形预处理分辨率：" pos:[22,229] width:350 height:18 range:[20,100,100] type:#integer
    label lblUCXHint "顶点数限制单个 UCX；预处理分辨率影响非流形预处理精度与耗时。" pos:[22,249] width:360 height:14

    groupBox grpUBX "UBX 自动盒体参数" pos:[10,272] width:390 height:88
    spinner spUBXResolution "体素分辨率（长边格数）：" pos:[22,296] width:350 height:18 range:[8,96,32] type:#integer
    spinner spMaxBoxes "目标 UBX 数量（不强制拉长盒体）：" pos:[22,326] width:350 height:18 range:[1,512,64] type:#integer

    groupBox grpActions "生成" pos:[10,368] width:390 height:104
    button btnGenerateUCX "为所选模型生成 UCX" pos:[20,391] width:370 height:30
    button btnGenerateUBX "为所选模型生成 UBX" pos:[20,427] width:370 height:30

    groupBox grpProgress "处理进度" pos:[10,480] width:390 height:66
    label lblProgress "等待操作" pos:[20,500] width:370 height:18
    dotNetControl pbProgress "System.Windows.Forms.ProgressBar" pos:[20,522] width:370 height:16

    button btnOpenTemp "打开临时目录" pos:[20,557] width:175 height:24
    button btnAbout "参数说明 / 关于" pos:[205,557] width:185 height:24
    label lblFoot "UBX 使用完整 Object Transform；达到数量上限时不强制降分辨率扩大碰撞。" pos:[15,590] width:380 height:18

    fn getPythonPath = edtPython.text

    fn setProgressUI pct stage mode jobIndex jobTotal =
    (
        local msg = case stage of
        (
            "START": "准备启动后台任务..."
            "LOAD": "正在读取模型网格..."
            "CHECK": "正在检查网格拓扑..."
            "PREP": "正在准备 CoACD 输入..."
            "RUN": "CoACD 正在分解（引擎不提供实时百分比）..."
            "OUTPUT": "后台计算完成，正在写出结果..."
            "IMPORT": "后台计算完成，正在将碰撞体导入 3ds Max..."
            "VOXEL": "UBX：正在执行三角形-体素相交检测..."
            "MERGE": "UBX：正在把体素合并成长方体..."
            "DONE": "当前模型处理完成。"
            "ERROR": "后台任务发生错误，请检查日志。"
            default: "后台处理中..."
        )
        if jobTotal > 1 do msg = ((jobIndex as string) + "/" + (jobTotal as string) + "  " + msg)
        lblProgress.text = msg
        try
        (
            local pStyle = dotNetClass "System.Windows.Forms.ProgressBarStyle"
            if mode == "marquee" then
            (
                if pbProgress.Style != pStyle.Marquee do pbProgress.Style = pStyle.Marquee
                pbProgress.MarqueeAnimationSpeed = 24
            )
            else
            (
                if pbProgress.Style != pStyle.Continuous do pbProgress.Style = pStyle.Continuous
                local overallPct = ((jobIndex - 1) * 100.0 + pct) / (amax 1 jobTotal)
                pbProgress.Value = (amax 0 (amin 100 (overallPct as integer)))
            )
        ) catch()
        try(windows.processPostedMessages())catch()
        try(windows.updateScreen())catch()
    )

    fn readProgressFile progressPath =
    (
        local result = #(0, "START", "normal")
        if doesFileExist progressPath do
        (
            local f = undefined
            try(f = openFile progressPath mode:"r")catch(f = undefined)
            if f != undefined do
            (
                local line = ""
                try(line = readLine f)catch(line = "")
                try(close f)catch()
                local fields = filterString line "|"
                if fields.count >= 3 do
                (
                    local p = 0
                    try(p = fields[1] as integer)catch(p = 0)
                    result = #(p, fields[2], fields[3])
                )
            )
        )
        result
    )

    fn runWorker pythonExe workerPath arguments progressPath jobIndex jobTotal =
    (
        local psi = dotNetObject "System.Diagnostics.ProcessStartInfo"
        psi.FileName = pythonExe
        psi.Arguments = (UE5AC_Quote workerPath) + " " + arguments
        psi.WorkingDirectory = UE5AC_Root
        psi.UseShellExecute = false
        psi.CreateNoWindow = true
        psi.WindowStyle = (dotNetClass "System.Diagnostics.ProcessWindowStyle").Hidden
        local proc = dotNetObject "System.Diagnostics.Process"
        proc.StartInfo = psi
        local started = false
        try(started = proc.Start())catch(started = false)
        if not started then
        (
            proc.Dispose()
            return -997
        )
        while not proc.HasExited do
        (
            local pr = readProgressFile progressPath
            setProgressUI pr[1] pr[2] pr[3] jobIndex jobTotal
            sleep 0.15
            try(windows.processPostedMessages())catch()
        )
        proc.WaitForExit()
        local ec = proc.ExitCode
        proc.Dispose()
        local finalPr = readProgressFile progressPath
        if ec == 0 then
            setProgressUI 88 "IMPORT" "normal" jobIndex jobTotal
        else
            setProgressUI finalPr[1] "ERROR" "normal" jobIndex jobTotal
        ec
    )

    fn processSelection mode =
    (
        if selection.count < 1 then
        (
            messageBox "请先选择一个或多个需要生成碰撞体的模型。" title:"提示"
            return false
        )
        local pythonExe = getPythonPath()
        local workerPath = if mode == "ucx" then (UE5AC_Root + "Scripts\\coacd_worker.py") else (UE5AC_Root + "Scripts\\ubx_worker.py")
        if not (doesFileExist pythonExe) then
        (
            messageBox ("找不到 Python：\n" + pythonExe + "\n\n请先运行 Install_CoACD_Environment.bat。") title:"缺少 Python"
            return false
        )
        if not (doesFileExist workerPath) then
        (
            messageBox ("找不到后台脚本：\n" + workerPath) title:"缺少文件"
            return false
        )

        local sourceNodes = selection as array
        local oldSelection = selection as array
        local completed = 0
        local totalParts = 0
        local failed = #()
        local rootTemp = (getDir #temp) + "\\UE5_AutoCollision"
        UE5AC_MakeDir rootTemp
        btnGenerateUCX.enabled = false
        btnGenerateUBX.enabled = false
        btnCheck.enabled = false
        pbProgress.Visible = true
        setProgressUI 0 "START" "normal" 1 sourceNodes.count

        with undo label:(if mode == "ucx" then "UE5 Generate UCX" else "UE5 Generate UBX") on
        (
            local jobIndex = 0
            for sourceNode in sourceNodes do
            (
                jobIndex += 1
                if (isValidNode sourceNode) and (superClassOf sourceNode == GeometryClass) then
                (
                    local jobName = UE5AC_SafeName sourceNode.name
                    local jobDir = rootTemp + "\\" + jobName + "_" + ((random 100000 999999) as string)
                    local outputDir = jobDir + "\\parts"
                    UE5AC_MakeDir jobDir
                    UE5AC_MakeDir outputDir
                    local inputObj = jobDir + "\\input.obj"
                    local originPath = jobDir + "\\origin_offset.txt"
                    local coordDebugPath = jobDir + "\\ubx_coordinate_debug.txt"
                    local progressPath = jobDir + "\\progress.txt"
                    local logPath = jobDir + "\\" + (if mode == "ucx" then "coacd_log.txt" else "ubx_log.txt")

                    setProgressUI 5 "START" "normal" jobIndex sourceNodes.count
                    local exportOK = false
                    local shearDetected = false
                    if mode == "ubx" then
                    (
                        -- Work in the original object coordinate frame and use the full
                        -- geometry-to-world transform. This handles a moved pivot/Object Offset.
                        -- Reject shear in the full matrix: a standard UE UBX cannot represent shear.
                        shearDetected = UE5AC_TransformHasShear sourceNode.objectTransform
                        if shearDetected then
                        (
                            append failed (sourceNode.name + "（检测到父级非均匀缩放/剪切变换；为避免 UBX 宽度失真，请先 Reset XForm 或整理父级变换）")
                        )
                        else
                        (
                            exportOK = UE5AC_WriteLocalOBJ sourceNode inputObj originPath coordDebugPath
                        )
                    )
                    else
                    (
                        try
                        (
                            select sourceNode
                            exportFile inputObj #noPrompt selectedOnly:true
                            exportOK = doesFileExist inputObj
                        ) catch(exportOK = false)
                    )

                    if exportOK then
                    (
                        local workerArgs = ""
                        if mode == "ucx" then
                        (
                            workerArgs = "--input " + (UE5AC_Quote inputObj) +
                                " --output-dir " + (UE5AC_Quote outputDir) +
                                " --max-hulls " + (spMaxHulls.value as string) +
                                " --threshold " + (spThreshold.value as string) +
                                " --max-ch-vertex " + (spMaxChVertex.value as string) +
                                " --prep-resolution " + (spPrepResolution.value as string) +
                                " --progress-file " + (UE5AC_Quote progressPath) +
                                " --log " + (UE5AC_Quote logPath)
                        )
                        else
                        (
                            workerArgs = "--input " + (UE5AC_Quote inputObj) +
                                " --output-dir " + (UE5AC_Quote outputDir) +
                                " --resolution " + (spUBXResolution.value as string) +
                                " --max-boxes " + (spMaxBoxes.value as string) +
                                " --progress-file " + (UE5AC_Quote progressPath) +
                                " --log " + (UE5AC_Quote logPath)
                        )

                        local exitCode = -999
                        try(exitCode = runWorker pythonExe workerPath workerArgs progressPath jobIndex sourceNodes.count)catch(exitCode = -998)
                        if exitCode == 0 then
                        (
                            if mode == "ucx" then
                            (
                                local partFiles = getFiles (outputDir + "\\part_*.obj")
                                sort partFiles
                                if partFiles.count > 0 then
                                (
                                    local partIndex = 0
                                    for partPath in partFiles do
                                    (
                                        local oldHandles = for n in objects collect n.handle
                                        try(importFile partPath #noPrompt)catch()
                                        local newNodes = UE5AC_GetNewNodes oldHandles
                                        for newNode in newNodes do
                                        (
                                            newNode.name = uniqueName ("UCX_" + sourceNode.name + "_" + (formattedPrint partIndex format:"02d"))
                                            newNode.wireColor = color 255 0 255
                                            try(newNode.xray = true)catch()
                                            setUserProp newNode "UE5AC_SourceObject" sourceNode.name
                                            setUserProp newNode "UE5AC_Generator" "CoACD"
                                            partIndex += 1
                                        )
                                    )
                                    if partIndex > 0 then (completed += 1; totalParts += partIndex)
                                    else append failed (sourceNode.name + "（OBJ 导入失败）")
                                )
                                else append failed (sourceNode.name + "（没有生成凸包；日志：" + logPath + "）")
                            )
                            else
                            (
                                local boxCsv = outputDir + "\\boxes.csv"
                                if doesFileExist boxCsv then
                                (
                                    local f = openFile boxCsv mode:"r"
                                    local coordDebugStream = undefined
                                    try(coordDebugStream = openFile coordDebugPath mode:"a")catch(coordDebugStream = undefined)
                                    local boxIndex = 0
                                    while not eof f do
                                    (
                                        local line = readLine f
                                        local vals = filterString line ","
                                        if vals.count >= 6 do
                                        (
                                            local cx = vals[1] as float
                                            local cy = vals[2] as float
                                            local cz = vals[3] as float
                                            local sx = vals[4] as float
                                            local sy = vals[5] as float
                                            local sz = vals[6] as float
                                            if sx > 0.0001 and sy > 0.0001 and sz > 0.0001 do
                                            (
                                                -- CSV values are in source OBJECT space. Pair the inverse
                                                -- sourceNode.objectTransform used at export with this exact
                                                -- forward matrix on import. That preserves moved-pivot offsets.
                                                local localCenter = (point3 cx cy cz) + (UE5AC_ReadOriginOffset originPath)

                                                -- IMPORTANT: Matrix3 node properties use the active MAXScript working
                                                -- coordinate system unless explicitly scoped. The old script mixed
                                                -- WORLD-space matrix data with the user's current Local/Parent/View
                                                -- coordinate context. Force WORLD for all transform reads/creation.
                                                local sourceObjectTM = in coordsys world (sourceNode.objectTransform)
                                                local expectedWorldCenter = in coordsys world (localCenter * sourceObjectTM)
                                                -- IMPORTANT: A standard 3ds Max Box primitive is based at the
                                                -- CENTER OF ITS BASE, not at the geometric center of its volume.
                                                -- The CSV stores the geometric center. Therefore the node/pivot
                                                -- translation must be shifted DOWN by half the local height along
                                                -- the source object's transformed local +Z axis.
                                                -- Without this correction, a 100-unit-high box is displaced +50.
                                                local boxTM = copy sourceObjectTM
                                                local localZWorld = sourceObjectTM.row3
                                                boxTM.row4 = expectedWorldCenter - (localZWorld * (sz * 0.5))

                                                local boxNode = undefined
                                                in coordsys world
                                                (
                                                    boxNode = Box width:sx length:sy height:sz pos:[0,0,0]
                                                    boxNode.transform = boxTM
                                                )

                                                -- A Box node's transform.translationpart is its base-center
                                                -- pivot. Measure the actual GEOMETRIC center from its world AABB.
                                                local basePivotWorld = in coordsys world (boxNode.transform.translationpart)
                                                local actualBoxBounds = nodeGetBoundingBox boxNode (matrix3 1)
                                                local actualWorldCenter = (actualBoxBounds[1] + actualBoxBounds[2]) * 0.5
                                                local centerDelta = actualWorldCenter - expectedWorldCenter

                                                -- Compare the actual generated box's world AABB against the
                                                -- theoretical world AABB from its 8 centered local corners.
                                                -- This catches scale/axis/transform decomposition differences,
                                                -- not merely a matching node pivot position.
                                                local halfSize = [sx * 0.5, sy * 0.5, sz * 0.5]
                                                local localCorners = #(
                                                    localCenter + [-halfSize.x,-halfSize.y,-halfSize.z],
                                                    localCenter + [ halfSize.x,-halfSize.y,-halfSize.z],
                                                    localCenter + [-halfSize.x, halfSize.y,-halfSize.z],
                                                    localCenter + [ halfSize.x, halfSize.y,-halfSize.z],
                                                    localCenter + [-halfSize.x,-halfSize.y, halfSize.z],
                                                    localCenter + [ halfSize.x,-halfSize.y, halfSize.z],
                                                    localCenter + [-halfSize.x, halfSize.y, halfSize.z],
                                                    localCenter + [ halfSize.x, halfSize.y, halfSize.z]
                                                )
                                                local expectedMin = [1e30,1e30,1e30]
                                                local expectedMax = [-1e30,-1e30,-1e30]
                                                for corner in localCorners do
                                                (
                                                    local worldCorner = in coordsys world (corner * sourceObjectTM)
                                                    expectedMin = [amin expectedMin.x worldCorner.x, amin expectedMin.y worldCorner.y, amin expectedMin.z worldCorner.z]
                                                    expectedMax = [amax expectedMax.x worldCorner.x, amax expectedMax.y worldCorner.y, amax expectedMax.z worldCorner.z]
                                                )
                                                local minBoundsDelta = actualBoxBounds[1] - expectedMin
                                                local maxBoundsDelta = actualBoxBounds[2] - expectedMax
                                                if coordDebugStream != undefined do
                                                (
                                                    format "\n[WORLD-SPACE BOX CHECK] Box %\n" boxIndex to:coordDebugStream
                                                    format "Active coordinate system forced to WORLD for Box create/transform assignment.\n" to:coordDebugStream
                                                    format "3ds Max Box primitive uses center-of-base pivot; transform translation is corrected by -localZ*(height/2).\n" to:coordDebugStream
                                                    format "Source objectTransform=%\n" sourceObjectTM to:coordDebugStream
                                                    format "localCenter=% size=%\n" localCenter [sx,sy,sz] to:coordDebugStream
                                                    format "Expected geometric world center=%; actual geometric world center=%; center delta=%\n" expectedWorldCenter actualWorldCenter centerDelta to:coordDebugStream
                                                    format "Actual Box base-center pivot=%; expected base-center pivot=%\n" basePivotWorld (expectedWorldCenter - (sourceObjectTM.row3 * (sz * 0.5))) to:coordDebugStream
                                                    format "Expected world AABB min=% max=%\n" expectedMin expectedMax to:coordDebugStream
                                                    format "Actual world AABB min=% max=%\n" actualBoxBounds[1] actualBoxBounds[2] to:coordDebugStream
                                                    format "AABB min delta=% max delta=%\n" minBoundsDelta maxBoundsDelta to:coordDebugStream
                                                )
                                                boxNode.name = uniqueName ("UBX_" + sourceNode.name + "_" + (formattedPrint boxIndex format:"02d"))
                                                boxNode.wireColor = color 0 220 255
                                                try(boxNode.xray = true)catch()
                                                setUserProp boxNode "UE5AC_SourceObject" sourceNode.name
                                                setUserProp boxNode "UE5AC_Generator" "RNE voxel/greedy merge"
                                                boxIndex += 1
                                            )
                                        )
                                    )
                                    close f
                                    if coordDebugStream != undefined do close coordDebugStream
                                    if boxIndex > 0 then (completed += 1; totalParts += boxIndex)
                                    else append failed (sourceNode.name + "（boxes.csv 为空）")
                                )
                                else append failed (sourceNode.name + "（未找到 boxes.csv；日志：" + logPath + "）")
                            )
                        )
                        else append failed (sourceNode.name + "（后台处理失败，退出码 " + (exitCode as string) + "；日志：" + logPath + "）")
                    )
                    else
                    (
                        if not shearDetected do append failed (sourceNode.name + "（OBJ 导出失败，无法读取评估后的网格）")
                    )
                )
                else append failed (sourceNode.name + "（不是 Geometry 对象）")
                setProgressUI 100 "DONE" "normal" jobIndex sourceNodes.count
            )
        )

        try(select oldSelection)catch()
        btnGenerateUCX.enabled = true
        btnGenerateUBX.enabled = true
        btnCheck.enabled = true
        try(pbProgress.Style = (dotNetClass "System.Windows.Forms.ProgressBarStyle").Continuous)catch()
        try(pbProgress.Value = 100)catch()
        lblProgress.text = "处理完成：成功 " + (completed as string) + " 个模型；生成碰撞体 " + (totalParts as string) + " 个。"

        local report = "处理完成。\n成功模型数：" + (completed as string) + "\n失败模型数：" + (failed.count as string) + "\n生成碰撞体数量：" + (totalParts as string) + "\n\n临时文件位置：\n" + rootTemp
        if failed.count > 0 do
        (
            report += "\n\n失败详情：\n"
            for item in failed do report += (item + "\n")
        )
        messageBox report title:"UE5 碰撞生成结果"
        true
    )

    on btnBrowsePython pressed do
    (
        local chosen = getOpenFileName caption:"选择 Python 解释器" types:"Python 程序 (python.exe)|python.exe|所有文件 (*.*)|*.*|"
        if chosen != undefined do edtPython.text = chosen
    )

    on btnCheck pressed do
    (
        local py = getPythonPath()
        local ucxWorker = UE5AC_Root + "Scripts\\coacd_worker.py"
        local ubxWorker = UE5AC_Root + "Scripts\\ubx_worker.py"
        if (doesFileExist py) and (doesFileExist ucxWorker) and (doesFileExist ubxWorker) then
        (
            lblStatus.text = "状态：解释器与 UCX/UBX 脚本已找到"
            messageBox ("已找到 Python 与后台脚本。\n\n如需确认依赖，请运行 Repair_Dependencies.bat 或 Install_CoACD_Environment.bat。") title:"环境检查"
        )
        else
        (
            lblStatus.text = "状态：路径缺失"
            messageBox ("未找到以下必要文件：\n" + py + "\n" + ucxWorker + "\n" + ubxWorker) title:"环境检查"
        )
    )

    on btnGenerateUCX pressed do processSelection "ucx"
    on btnGenerateUBX pressed do processSelection "ubx"

    on btnOpenTemp pressed do
    (
        local rootTemp = (getDir #temp) + "\\UE5_AutoCollision"
        UE5AC_MakeDir rootTemp
        ShellLaunch rootTemp ""
    )

    on btnAbout pressed do
    (
        messageBox "UE5 智能碰撞生成器 V2.0 Alpha\n\nUCX 参数：\n1. 每个凸包最大顶点数：控制每个凸包的几何复杂度。值低更轻但更粗；值高更贴合但面数/计算量增加。\n2. 非流形预处理分辨率：仅对 CoACD 自动预处理阶段有影响。值高保留更多几何细节，但更慢、占用更多内存。建议范围 20-100。\n\n进度条：显示导出、读取、分解、写出和导入等阶段。CoACD 原生调用没有百分比回调，因此核心计算期间显示动态滚动条，而不是伪造数字百分比。\n\nUBX：使用完整 objectTransform（包含 Object Offset、Node Transform 和父级变换）进行输入/输出坐标转换；Box 创建和 Transform 赋值强制使用 World 坐标系。重要：3ds Max Box primitive 的位置原点是底面中心，而后台 CSV 给出几何体积中心，因此创建时会沿源对象变换后的局部 Z 轴向下补偿半个高度。诊断日志比较实际几何 AABB 中心与理论中心，并单独记录 Box 底面中心 Pivot。后台按网格连通组件独立体素化。数量上限是目标预算：若必须跨越空隙或明显扩大盒体才能达标，则保留更多盒体并在日志警告，不再自动降低体素分辨率制造过长 UBX。检测到剪切时跳过 UBX。诊断信息保存在每个任务目录的 ubx_coordinate_debug.txt。\n\n注意：首次测试请用复制的模型；检查碰撞位置、尺寸和 UE5 导入结果。" title:"参数说明 / 关于"
    )

    on UE5AC_Rollout open do
    (
        try
        (
            dotNet.loadAssembly "System.Windows.Forms"
            pbProgress.Minimum = 0
            pbProgress.Maximum = 100
            pbProgress.Value = 0
            pbProgress.Style = (dotNetClass "System.Windows.Forms.ProgressBarStyle").Continuous
        ) catch()
    )
)

createDialog UE5AC_Rollout style:#(#style_titlebar, #style_sysmenu, #style_minimizebox)
