import os
import subprocess
import sys

def get_files(dir_path):
    result = []

    for root, dirs, files in os.walk(dir_path):
        for file in files:
            result.append(os.path.join(root, file))

    return result

def run_script(path):
    try:
        result = subprocess.run(
            [sys.executable, path],
            capture_output=True,
            text=True
        )
        print("Output:", result.stdout)
        print("Errors:", result.stderr)
    except Exception as e:
        print("Execution failed:", e)

def get_kinematic_files(dir_path):
    result = []
    suffixes = [".so"]
    for root, dirs, files in os.walk(dir_path):
        for file in files:
            if file.startswith("kin_"):
                for suffix in suffixes:
                    if file.endswith(suffix):
                        result.append(os.path.join(root, file))

    return result