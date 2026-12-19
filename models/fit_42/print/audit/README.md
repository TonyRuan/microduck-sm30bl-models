# 复核工具说明

order.json、routes.json 是上一轮搜索的输入。只读直线搜索结果会漏掉带转角、换序和预置托架的步骤。当前工序由 [新版装配脚本](../../checks/joined.py) 和 [路径导出](../../checks/export_plan.py) 生成。请以 [路径复核表](../合拢检查.csv)、[新版装配次序](../接口装配次序.csv) 和 [双髋步骤](../../assembly/hips.md) 为准。

本目录 collect.py、reslice.py、verify.py、thin.py、section.py 负责打印件复核。其余早期加工、方向搜索和合拢脚本用于定位历史问题。调试加工脚本须保留中间件并使用工程副本。
