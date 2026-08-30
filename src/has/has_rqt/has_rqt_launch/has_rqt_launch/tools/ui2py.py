#!/usr/bin/env python3
import os
import sys
import subprocess
import glob

# ==================== 配置路径 ====================
# 此脚本文件的路径
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
# UI 文件输入目录（相对于脚本）
DEFAULT_UI_DIR = os.path.join(SCRIPT_DIR, "../../resource")
# 生成的 Python 文件输出目录（相对于脚本）
DEFAULT_OUTPUT_DIR = os.path.join(SCRIPT_DIR, "../ui")
# ================================================

def generate_py_from_ui(ui_path, output_dir):
    """
    根据 .ui 文件生成对应的 Python 文件，命名为 <basename>_ui.py
    """
    if not os.path.isfile(ui_path):
        print(f"Error: UI file '{ui_path}' does not exist.")
        return False

    # 提取文件名
    base_name = os.path.splitext(os.path.basename(ui_path))[0]
    py_file_name = f"{base_name}_ui.py"

    py_file_path = os.path.join(output_dir, py_file_name)

    # 调用 pyuic5
    cmd = ["pyuic5", "-o", py_file_path, ui_path]
    try:
        subprocess.run(cmd, check=True)
        print(f"Generated {py_file_path}")
        return True
    except subprocess.CalledProcessError as e:
        print(f"Failed to generate Python file from {ui_path}: {e}")
        return False

def main():
    ui_dir = os.path.abspath(DEFAULT_UI_DIR)
    output_dir = os.path.abspath(DEFAULT_OUTPUT_DIR)

    # 检查输入目录是否存在
    if not os.path.isdir(ui_dir):
        print(f"Error: UI directory '{ui_dir}' does not exist.")
        sys.exit(1)

    # 创建输出目录
    os.makedirs(output_dir, exist_ok=True)

    # 查找所有 .ui 文件
    ui_files = glob.glob(os.path.join(ui_dir, "*.ui"))

    if not ui_files:
        print(f"No .ui files found in {ui_dir}")
        return

    print(f"Found {len(ui_files)} .ui file(s) in {ui_dir}")
    print(f"Output directory: {output_dir}\n")

    # 清理输出目录中没有对应.ui文件的Python文件
    existing_ui_basenames = {os.path.splitext(os.path.basename(ui))[0] for ui in ui_files}
    output_py_files = glob.glob(os.path.join(output_dir, "*_ui.py"))
    
    removed_count = 0
    for py_file in output_py_files:
        py_basename = os.path.basename(py_file)
        # 跳过 __init__.py
        if py_basename == "__init__.py":
            continue
        
        # 从 xxx_ui.py 提取出 xxx
        if py_basename.endswith("_ui.py"):
            base_name = py_basename[:-6]  # 移除 "_ui.py"
            if base_name not in existing_ui_basenames:
                os.remove(py_file)
                print(f"Removed obsolete file: {py_basename}")
                removed_count += 1
    
    if removed_count > 0:
        print(f"\n✓ Removed {removed_count} obsolete file(s)\n")

    # 处理每个 .ui 文件
    success_count = 0
    for ui_file in ui_files:
        if generate_py_from_ui(ui_file, output_dir):
            success_count += 1

    print(f"\n✓ Successfully generated {success_count}/{len(ui_files)} files")

    # 任一文件生成失败即返回非零，保证 has build 能据此中止（避免带陈旧产物继续构建）。
    if success_count != len(ui_files):
        sys.exit(1)

if __name__ == "__main__":
    main()
