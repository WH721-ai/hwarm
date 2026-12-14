"""调试工具在当前仓库中使用的工作区和描述包。"""
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[2] / "hw_arm_ws"
DESCRIPTION = WORKSPACE / "src" / "hw_arm_description"
