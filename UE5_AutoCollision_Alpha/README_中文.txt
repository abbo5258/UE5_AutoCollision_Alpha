UE5 智能碰撞生成器 Alpha（3ds Max 2024）— 修正版 2
====================================================

先看这里：你不需要把 .ms 文件放在插件文件夹最外层。
主面板脚本位于 Scripts 子文件夹；也可以直接运行插件根目录的“启动插件.ms”。

当前版本实现
------------
1. 在 3ds Max 内运行 MAXScript 面板。
2. 支持一次选择一个或多个 Geometry 对象。
3. 每个源对象单独导出临时 OBJ，不拆分原模型、不主动修改原始对象。
4. 后台调用 CoACD Python API 自动分解成多个凸包。
5. 每个凸包分别导入 3ds Max，按 UCX_源模型名_01、02……命名。
6. 生成的碰撞体使用洋红色线框，并写入简单 User Property 标记。

当前版本尚未实现
----------------
- UBX 体素切片与矩形合并。
- 自动判断 UBX / UCX 的混合模式。
- 视口交互式编辑、自动贴合/外扩。
- 正式资产级别的 FBX 往返验证。

安装步骤
--------
1. 将整个 UE5_AutoCollision_Alpha 文件夹放到有写入权限的位置。
   例如：D:\3DMAX\3ds Max 2024\scripts\UE5_AutoCollision_Alpha
2. 安装器会优先检测 PATH 中可运行的 64 位 Python 3.9+（你的 Python 3.14 符合要求）；
   若找不到，再尝试 Windows Python Launcher。安装过程统一创建插件目录内的 .venv。
3. 双击插件根目录里的 Install_CoACD_Environment.bat。新版 BAT 使用 ASCII 编码和 CRLF 换行，避免 UTF-8 BOM 被 CMD 误读。
   它会在插件根目录创建 .venv，并把 coacd、trimesh、numpy 安装到该环境。
4. 安装结束后，打开 3ds Max 2024，选择 Scripting（脚本）> Run Script（运行脚本）。
5. 直接选择插件根目录的“启动插件.ms”。启动器已修复顶层 local 变量导致的 MAXScript 编译错误。
6. 面板中点击“检查环境”，再选测试模型，点击“为所选模型生成 UCX”。

重要路径
--------
插件根目录：<插件目录>\
Python 环境：<插件目录>\.venv\Scripts\python.exe
主面板脚本：<插件目录>\Scripts\UE5_AutoCollision_Alpha.ms
启动文件：<插件目录>\启动插件.ms
后台程序：<插件目录>\Scripts\coacd_worker.py

注意
----
- 上一版安装器可能把包安装到了系统 Python 3.14，而不是插件 .venv；这版安装器会修正该问题。
- 如果根目录已经存在旧的 .venv，但无法通过依赖验证，可先关闭 Max，删除插件根目录的 .venv 文件夹，再重新运行安装器。
- 首次先用简单封闭模型测试，再用 Building_Warehouse02 测试。
- 第一次测试请另存测试场景，不要直接在正式场景里操作。
- 生成结果会放在系统临时目录的 UE5_AutoCollision 文件夹中。
- 失败时查看每个任务目录中的 coacd_log.txt。
- OBJ 导入/导出坐标、旋转和缩放尚未在你的 Max 2024 环境中实测；请先检查结果与源模型是否重合，再用于正式资产。

本次修复 2
--------
- 启动插件.ms：将 local 变量放入括号作用域，修复“在顶层级没有局部声明”错误。
- Install_CoACD_Environment.bat：移除 UTF-8 BOM，改用 ASCII + CRLF；自动检测 Python 3.9+ x64。
- coacd_worker.py：直接调用 CoACD 1.0.14 文档化的 run_coacd 参数，使最大凸包数和阈值真正传入引擎。

官方 CoACD 项目
---------------
https://github.com/SarahWeiii/CoACD

许可
----
CoACD 项目采用 MIT License。重新分发 CoACD 二进制或修改版时，请遵守上游许可证及依赖条款。
